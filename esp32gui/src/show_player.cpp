#include "show_player.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <cstdio>
#include <cstring>

#include "app_log.h"
#include "animation_store.h"
#include "can_transport.h"
#include "commission.h"
#include "config_store.h"
#include "playlist.h"
#include "show_core/show_core.h"
#include "span_store.h"

/* Bench console only. playopen sets this so a show can start without a
 * stored span and without a homed axis. It does not write the span store.
 * Default off: an ordinary play still refuses both. */
static volatile bool s_bench_open = false;

namespace {

enum : uint8_t {
  kCmdStart = 1,
  kCmdPause,
  kCmdResume,
  kCmdStop,
  kCmdCycle,
  kCmdMiss,
  kCmdPlaylistAdd,
  kCmdPlaylistRemove,
  kCmdStartPlaylist,
  kCmdStartBuffer,
};

struct ShowCommand {
  uint8_t cmd;
  bool cycle;
  int16_t anim;                  /* playlist item (add/remove) */
  char path[160];
  char name[40];
  uint16_t miss_mask[MC_AXES_PER_NODE];
  uint8_t miss_group;
  int8_t miss_board;
  const uint8_t *buf;
  size_t size;
  uint32_t take_max_um;
};

constexpr int kQueueDepth = 32;
constexpr size_t kMaxFileBytes = 4u * 1024u * 1024u;

QueueHandle_t s_queue = nullptr;
TaskHandle_t s_task = nullptr;
portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

ss_show_status_t s_status;
bool s_cycle = false;

/* The ordered animation queue (todo/20 D3).  Owned by the show task: add and
 * remove arrive as commands, the queue advances in finish_show.  The snapshot
 * reads it under s_lock. */
playlist_t s_playlist;

uint8_t *s_buf = nullptr;
size_t s_buf_size = 0;
show_hbp_t s_hbp;
bool s_hbp_valid = false;

/* Motion frames for window W are sent at T_W - kLookaheadUs; its sync at
 * T_W - SHOW_SYNC_LEAD_US.  The node buffers by the rolling tag.
 *
 * The feed depth is the node's setpoint horizon (todo/20 D3): an adjustment
 * is solved against the buffered animation D ≈ 4 s ahead, so the panel must
 * stream at least that far ahead.  5 s at the 30 ms house window is ≈ 167
 * windows — under the Fly's 256-entry pending ring and under the send-ahead
 * cap below. */
constexpr int64_t kLookaheadUs = 5000000;
constexpr int kMaxAheadWindows = 192;

int s_next_window = 0;     /* next window whose sync to send (on time) */
int s_next_frames = 0;     /* next window whose frames to send (ahead) */
/* Absolute stream end of the currently authorised (possibly repeated)
 * take.  A repeating take extends this one window_count at a time before
 * the lookahead runs out, so the stream crosses the loop boundary without
 * STOP or a refill gap. */
int s_stream_limit = 0;
int64_t s_finish_at_us = 0;    /* after the last window has played */
int64_t s_pause_at_us = 0;     /* end of the last sent window */
bool s_pause_pending = false;
int64_t s_epoch_us = 0;       /* local time of master T = 0 */
int64_t s_window_us = 0;

/* Positions that are both assigned in the config and owned by a known,
 * board-ID-assigned node.  This gates the start homing check, seeding and
 * resend only: the motion feed streams every planned position (all 120
 * balls), so the bench carries the full 120-motor CAN load.  Nodes ignore
 * motion fields they do not own (fly_node::classify). */
bool s_pos_active[SS_MAX_POSITIONS];

void refresh_active_positions(void) {
  std::memset(s_pos_active, 0, sizeof(s_pos_active));
  const ss_config_t *cfg = config_store_get();
  if (cfg == nullptr) return;
  const int cap = config_store_capacity();
  int active = 0;
  for (int p = 0; p < cap && p < SS_MAX_POSITIONS; ++p) {
    if (!cfg->positions[p].assigned) continue;
    const int idx = commission_find_node(cfg->positions[p].uuid);
    if (idx < 0) continue;
    ss_node_t node;
    if (!commission_get_node(idx, &node) || node.board_id < 0) continue;
    s_pos_active[p] = true;
    ++active;
  }
  SS_LOGI("show", "%d of %d positions active", active, cap);
}

bool ball_active(int ball) {
  return ball >= 0 && ball < SS_MAX_POSITIONS && s_pos_active[ball];
}

void set_state(ss_show_state_t state) {
  portENTER_CRITICAL(&s_lock);
  s_status.state = state;
  portEXIT_CRITICAL(&s_lock);
}

ss_show_state_t get_state(void) {
  portENTER_CRITICAL(&s_lock);
  const ss_show_state_t state = s_status.state;
  portEXIT_CRITICAL(&s_lock);
  return state;
}

void set_error(const char *text) {
  portENTER_CRITICAL(&s_lock);
  s_status.state = SS_SHOW_FAULT;
  std::snprintf(s_status.error, sizeof(s_status.error), "%s",
                text ? text : "show fault");
  portEXIT_CRITICAL(&s_lock);
  SS_LOGE("show", "%s", text ? text : "show fault");
}

void release_buffer(void) {
  if (s_buf != nullptr) {
    heap_caps_free(s_buf);
    s_buf = nullptr;
  }
  s_buf_size = 0;
  s_hbp_valid = false;
  std::memset(&s_hbp, 0, sizeof(s_hbp));
}

void send_stop(void) {
  if (can_transport_running()) commission_stop_all();
}

/* Operational stop: drop any stale queued motion, broadcast STOP, then wait
 * briefly for the nodes' status frames to report idle.  The hardwired E-stop
 * remains the precaution function. */
bool stop_and_confirm(void) {
  /* Without this, a full TX queue from the previous take can swallow the
   * STOP.  The node then keeps its old sync epoch, rejects the new show's
   * sequence and fills its 256-window ring (UNDERRUN). */
  can_transport_flush_tx();
  send_stop();
  for (int i = 0; i < 100; ++i) {
    if (commission_all_stopped()) return true;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  SS_LOGW("show", "STOP not confirmed by every node");
  return false;
}

static bool accept_buffer(const uint8_t *buf, size_t size, const char *name,
                          bool have_take_override, uint32_t take_override_um,
                          bool from_file, char *error, size_t error_cap);

bool load_file(const char *path, const char *name, char *error,
               size_t error_cap) {
  FILE *f = std::fopen(path, "rb");
  if (f == nullptr) {
    std::snprintf(error, error_cap, "cannot open %s", path);
    return false;
  }
  if (std::fseek(f, 0, SEEK_END) != 0) {
    std::fclose(f);
    std::snprintf(error, error_cap, "cannot seek %s", path);
    return false;
  }
  const long size = std::ftell(f);
  if (size <= 0 || (size_t)size > kMaxFileBytes) {
    std::fclose(f);
    std::snprintf(error, error_cap, "file size %ld rejected", size);
    return false;
  }
  std::rewind(f);
  uint8_t *buf = (uint8_t *)heap_caps_malloc((size_t)size,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (buf == nullptr) buf = (uint8_t *)std::malloc((size_t)size);
  if (buf == nullptr) {
    std::fclose(f);
    std::snprintf(error, error_cap, "no memory for %ld bytes", size);
    return false;
  }
  const size_t got = std::fread(buf, 1, (size_t)size, f);
  std::fclose(f);
  if (got != (size_t)size) {
    heap_caps_free(buf);
    std::snprintf(error, error_cap, "short read");
    return false;
  }

  if (!accept_buffer(buf, (size_t)size, name, false, 0, true, error,
                     error_cap)) {
    heap_caps_free(buf);
    return false;
  }
  return true;
}

static bool accept_buffer(const uint8_t *buf, size_t size, const char *name,
                          bool have_take_override, uint32_t take_override_um,
                          bool from_file, char *error, size_t error_cap) {
  show_hbp_t hbp;
  char parse_error[64];
  if (show_hbp_open(buf, size, &hbp, parse_error, sizeof(parse_error)) != 0) {
    std::snprintf(error, error_cap, "%s", parse_error);
    return false;
  }
  const ss_config_t *cfg = config_store_get();
  if (cfg != nullptr &&
      (hbp.cols != cfg->grid_cols || hbp.rows != cfg->grid_rows)) {
    std::snprintf(error, error_cap, "grid %dx%d, config is %dx%d", hbp.cols,
                  hbp.rows, cfg->grid_cols, cfg->grid_rows);
    return false;
  }
  for (int n = 0; n < commission_node_count(); ++n) {
    ss_node_t node;
    if (!commission_get_node(n, &node)) continue;
    if (node.board_id < 0 || node.assigned_positions <= 0) continue;
    uint8_t pos[4];
    if (!commission_positions_for_board(node.board_id, pos)) continue;
    uint16_t spans[4];
    for (int a = 0; a < 4; ++a)
      spans[a] = span_store_get(node.board_id, (uint8_t)a);
    if (!s_bench_open && !pc_play_spans_complete(pos, spans)) {
      std::snprintf(error, error_cap,
                    "board %d: assigned axis without stored span; "
                    "run HOME x2 (double-home) before play", node.board_id);
      return false;
    }
  }
  if (have_take_override && take_override_um > 0) {
    commission_send_take_extent_all(take_override_um);
  } else {
    int32_t lo_um = 0, hi_um = 0;
    if (show_hbp_position_range(&hbp, &lo_um, &hi_um) == 0 && hi_um > 0) {
      commission_send_take_extent_all((uint32_t)hi_um);
    }
  }
  (void)from_file;
  release_buffer();
  s_buf = const_cast<uint8_t *>(buf);
  s_buf_size = size;
  s_hbp = hbp;
  s_hbp_valid = true;
  s_window_us = (int64_t)hbp.window_ms * 1000;
  portENTER_CRITICAL(&s_lock);
  std::snprintf(s_status.name, sizeof(s_status.name), "%s", name);
  s_status.error[0] = '\0';
  s_status.duration_ms = hbp.duration_ms;
  s_status.window_count = hbp.window_count;
  s_status.window = 0;
  s_status.elapsed_ms = 0;
  portEXIT_CRITICAL(&s_lock);
  SS_LOGI("show", "loaded %s: %d balls, %d windows, %ums", name, hbp.balls,
          hbp.window_count, (unsigned)hbp.duration_ms);
  return true;
}


/* START confirms the grid is homed and begins streaming.  The Fly seeds each
 * homed axis from its step counter at the first sync; the first gapped
 * window then converges with the general rule from wherever the axis is.
 * There is no MOVE_TO pre-position and no blind wait — the adjustment is
 * part of the show, not a preamble to it.  The homing gate stays: an
 * unhomed or unhealthy node refuses the start, because the Fly will not
 * seed it.  The bench flag skips only the homed bit.  An unseen node
 * still refuses. */
bool start_transitions(void) {
  const ss_config_t *cfg = config_store_get();
  if (cfg == nullptr) return false;
  int homed = 0;
  for (int p = 0; p < SS_MAX_POSITIONS; ++p) {
    if (!s_pos_active[p]) continue;
    const int node_idx = commission_find_node(cfg->positions[p].uuid);
    ss_node_t node;
    if (node_idx < 0 || !commission_get_node(node_idx, &node)) return false;
    const bool axis_homed =
        (node.homed_mask & (uint8_t)(1u << cfg->positions[p].axis)) != 0;
    if (!node.health_seen || (!s_bench_open && !axis_homed)) {
      SS_LOGW("show", "position %d not homed; start refused", p);
      return false;
    }
    ++homed;
  }
  SS_LOGI("show", "start: %d axes homed; seeding from step counters", homed);
  return homed > 0;
}

/* Load one animation and begin streaming it.  Shared by the single start,
 * the playlist start and the playlist advance.  The node is expected to be
 * clean (STOP acknowledged or just broadcast); the 5 s lookahead settles it
 * before the first sync, so a just-broadcast STOP needs no extra wait. */
static bool begin_take_common(bool loaded, const char *name, bool cycle,
                              int64_t gap_us, const char *error) {
  if (!loaded) {
    release_buffer();
    set_error(error);
    return false;
  }
  s_cycle = cycle;
  refresh_active_positions();
  if (!start_transitions()) {
    release_buffer();
    set_error("start transition refused");
    return false;
  }
  s_next_window = 0;
  s_next_frames = 0;
  s_stream_limit = s_hbp.window_count;
  s_finish_at_us = 0;
  s_pause_pending = false;
  s_epoch_us = esp_timer_get_time() + gap_us + kLookaheadUs;
  portENTER_CRITICAL(&s_lock);
  s_status.cycle = s_cycle;
  portEXIT_CRITICAL(&s_lock);
  set_state(SS_SHOW_PLAYING);
  SS_LOGI("show", "play %s", name);
  return true;
}

bool begin_take(const char *path, const char *name, bool cycle,
                int64_t gap_us) {
  char error[64];
  const bool loaded = load_file(path, name, error, sizeof(error));
  return begin_take_common(loaded, name, cycle, gap_us, error);
}

bool begin_take_buffer(const ShowCommand &cmd) {
  char error[64];
  const bool loaded = accept_buffer(cmd.buf, cmd.size, cmd.name, true,
                                    cmd.take_max_um, false, error,
                                    sizeof(error));
  if (!loaded) heap_caps_free(const_cast<uint8_t *>(cmd.buf));
  return begin_take_common(loaded, cmd.name, cmd.cycle, 0, error);
}

void start_show(const ShowCommand &cmd) {
  /* A node that did not acknowledge STOP is still on an old sync epoch.  Do
   * not start a new take underneath it. */
  if (!stop_and_confirm()) {
    if (cmd.cmd == kCmdStartBuffer && cmd.buf != nullptr)
      heap_caps_free(const_cast<uint8_t *>(cmd.buf));
    set_error("STOP not confirmed");
    return;
  }
  set_state(SS_SHOW_LOADING);
  if (cmd.cmd == kCmdStartBuffer)
    begin_take_buffer(cmd);
  else
    begin_take(cmd.path, cmd.name, cmd.cycle, 0);
}

/* Start the playlist from the head (todo/20 D3). */
void start_show_playlist(void) {
  if (!stop_and_confirm()) {
    set_error("STOP not confirmed");
    return;
  }
  set_state(SS_SHOW_LOADING);
  int anim;
  portENTER_CRITICAL(&s_lock);
  const bool ok = playlist_start(&s_playlist);
  anim = ok ? playlist_current(&s_playlist) : -1;
  portEXIT_CRITICAL(&s_lock);
  if (anim < 0) {
    set_error("playlist empty");
    return;
  }
  char name[40];
  char path[160];
  if (!animation_store_get_name(anim, name, sizeof(name))) {
    set_error("playlist item not on SD");
    return;
  }
  std::snprintf(path, sizeof(path), "/sdcard/animations/%s", name);
  begin_take(path, name, s_cycle, 0);
}

/* Advance to the next playlist item between takes.  STOP gives the node a
 * clean state; the next take's 5 s lookahead settles it before the first
 * sync.  The Fly re-seeds each axis from the step counter (todo/20 D5) and
 * the first gapped window converges from wherever the axis came to rest. */
bool start_next_item(int anim) {
  char name[40];
  if (!animation_store_get_name(anim, name, sizeof(name))) {
    SS_LOGW("show", "playlist item %d not on SD", anim);
    set_error("playlist item not on SD");
    return false;
  }
  char path[160];
  std::snprintf(path, sizeof(path), "/sdcard/animations/%s", name);
  send_stop();
  return begin_take(path, name, s_cycle, 500000);
}

void end_show(void) {
  send_stop();
  release_buffer();
  portENTER_CRITICAL(&s_lock);
  s_status.state = SS_SHOW_IDLE;
  s_status.window = s_status.window_count;
  s_status.elapsed_ms = s_status.duration_ms;
  portEXIT_CRITICAL(&s_lock);
  SS_LOGI("show", "finished");
}

void finish_show(int64_t now_us) {
  s_finish_at_us = 0;
  s_pause_pending = false;
  /* D3/D4: the stream is complete (this call).  The queue advances here.  Any
   * residual convergence of the last window is absorbed by the next item's
   * first adjustment (todo/20's general rule), so no node-completion wait is
   * needed — the panel has no usable natural-end signal: playback::active()
   * stays set until a STOP or a reset, so the nodes never report "finished"
   * on their own. */
  int anim;
  portENTER_CRITICAL(&s_lock);
  const bool queued = !playlist_empty(&s_playlist);
  anim = queued ? playlist_advance(&s_playlist, s_cycle) : -1;
  portEXIT_CRITICAL(&s_lock);
  if (queued && anim >= 0) {
    if (start_next_item(anim)) return;  /* continue with the next item */
    end_show();                          /* the item would not load */
    return;
  }
  end_show();
}


/* A single take repeating continuously: either the standalone show or a
 * one-item playlist with CYCLE on.  The loaded PSRAM buffer is reused for
 * every repetition, so the stream can wrap with absolute window indices and
 * no STOP/refill pause.  Multi-item playlists keep the per-item boundary. */
bool repeat_same_take(void) {
  if (!s_cycle || !s_hbp_valid || s_hbp.window_count <= 0) return false;
  portENTER_CRITICAL(&s_lock);
  const int count = playlist_count(&s_playlist);
  portEXIT_CRITICAL(&s_lock);
  return count == 0 || count == 1;
}

int file_window_for(int abs_window) {
  return abs_window % s_hbp.window_count;
}

void play_step(void) {
  if (!s_hbp_valid) return;
  const int64_t now = esp_timer_get_time();
  if (s_pause_pending) {
    /* Stop at the boundary of the last window whose sync was sent.  Frames
     * already sent ahead are discarded by this STOP and re-sent on resume. */
    if (now < s_pause_at_us) return;
    s_pause_pending = false;
    stop_and_confirm();
    portENTER_CRITICAL(&s_lock);
    s_status.state = SS_SHOW_PAUSED;
    s_status.elapsed_ms = (uint32_t)((int64_t)s_next_window * s_window_us / 1000);
    portEXIT_CRITICAL(&s_lock);
    SS_LOGI("show", "paused at window %d", s_next_window);
    return;
  }
  ss_can_stats_t can;
  can_transport_get_stats(&can);
  if (!can.running || can.bus_off) {
    set_error(can.bus_off ? "CAN bus-off" : "CAN stopped");
    return;
  }
  if (commission_any_fault()) {
    send_stop();
    set_error("node fault during show");
    return;
  }

  /* A repeating take extends before the lookahead runs out, so the next
   * loop's frames are already at the node when the last window finishes. */
  if (repeat_same_take() && s_next_frames >= s_stream_limit) {
    s_stream_limit += s_hbp.window_count;
    s_finish_at_us = 0;
  }

  /* 1. Send motion frames ahead of their sync (tag = absolute window & 7). */
  while (s_next_frames < s_stream_limit &&
         s_next_frames - s_next_window < kMaxAheadWindows) {
    const int64_t due_frames =
        s_epoch_us + (int64_t)s_next_frames * s_window_us - kLookaheadUs;
    if (now < due_frames) break;
    show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
    const int count = show_plan_window(
        &s_hbp, file_window_for(s_next_frames),
        (int64_t)s_next_frames * s_window_us,
        (uint8_t)(s_next_frames & 0xFF), plan, SHOW_MAX_WINDOW_FRAMES);
    if (count <= 0) {
      set_error("window plan failed");
      return;
    }
    for (int i = 1; i < count; ++i) {   /* frames, not the sync; all balls */
      ss_can_frame_t f;
      std::memset(&f, 0, sizeof(f));
      f.id = (uint16_t)((plan[i].id & ~MC_WINDOW_MAX) |
                        (uint16_t)(s_next_frames & MC_WINDOW_MAX));
      f.len = 8;
      std::memcpy(f.data, plan[i].data, 8);
      if (!can_transport_send_timeout(&f, 5)) {
        send_stop();
        set_error("CAN TX queue stalled");
        return;
      }
    }
    ++s_next_frames;
  }

  /* 2. Send the sync on time (20 ms before T), after this window's frames. */
  if (s_next_window < s_stream_limit) {
    const int64_t t_start = (int64_t)s_next_window * s_window_us;
    const int64_t due = s_epoch_us + t_start - SHOW_SYNC_LEAD_US;
    if (now >= due && s_next_frames > s_next_window) {
      show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
      const int count = show_plan_window(
          &s_hbp, file_window_for(s_next_window), t_start,
          (uint8_t)(s_next_window & 0xFF), plan, SHOW_MAX_WINDOW_FRAMES);
      if (count <= 0) {
        set_error("window plan failed");
        return;
      }
      ss_can_frame_t f;
      std::memset(&f, 0, sizeof(f));
      f.id = plan[0].id;
      f.len = 8;
      std::memcpy(f.data, plan[0].data, 8);
      if (!can_transport_send_timeout(&f, 5)) {
        send_stop();
        set_error("CAN TX queue stalled");
        return;
      }
      const int fw = file_window_for(s_next_window);
      portENTER_CRITICAL(&s_lock);
      s_status.window = fw;
      s_status.elapsed_ms = (uint32_t)((int64_t)fw * s_window_us / 1000);
      portEXIT_CRITICAL(&s_lock);
      ++s_next_window;
      if (s_next_window >= s_stream_limit)
        s_finish_at_us =
            s_epoch_us + (int64_t)s_stream_limit * s_window_us + 50000;
    }
  }

  if (s_next_window >= s_stream_limit &&
      s_next_frames >= s_stream_limit && s_finish_at_us != 0 &&
      now >= s_finish_at_us)
    finish_show(now);
}

/* Re-send the frames a node reported missing, but only for windows whose
 * frames already went out and whose sync has not. */
void resend_miss(uint8_t group, const uint16_t mask[MC_AXES_PER_NODE],
                 int board) {
  if (!s_hbp_valid) return;
  uint8_t position[MC_AXES_PER_NODE];
  if (!commission_positions_for_board(board, position)) return;
  /* The node's group id is 8 bits and wraps after 2048 windows; pick the
   * matching group near the current absolute stream position. */
  const int span = (int)SHOW_MISS_TAGS * 256;
  int first = (int)group * SHOW_MISS_TAGS;
  const int ref = s_next_frames > 0 ? s_next_frames - 1 : 0;
  while (first + span <= ref) first += span;
  if (first > ref && first >= span) first -= span;
  for (int tag = 0; tag < SHOW_MISS_TAGS; ++tag) {
    const int window = first + tag;
    if (window < s_next_window || window >= s_next_frames) continue;
    const int fw = file_window_for(window);
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis) {
      if (position[axis] == MC_POS_UNASSIGNED) continue;
      if (!ball_active(position[axis])) continue;
      if (mask[axis] & (uint16_t)(1u << tag)) continue;   /* received */
      mc_segment_t seg;
      if (show_hbp_segment(&s_hbp, fw, position[axis], &seg) != 0) continue;
      uint8_t data[8];
      if (mc_pack_frame(0, &seg, data) != 0) continue;
      ss_can_frame_t f;
      std::memset(&f, 0, sizeof(f));
      f.id = (uint32_t)mc_id_motion(mc_position_field(position[axis]),
                                    (uint8_t)(window & MC_WINDOW_MAX));
      f.len = 8;
      std::memcpy(f.data, data, 8);
      if (!can_transport_send_timeout(&f, 5)) return;
    }
  }
  SS_LOGW("show", "resend group %u board %d", (unsigned)group, board);
}

void handle_command(const ShowCommand &cmd) {
  switch (cmd.cmd) {
    case kCmdStart:
    case kCmdStartBuffer:
      start_show(cmd);
      break;
    case kCmdStartPlaylist:
      start_show_playlist();
      break;
    case kCmdPause:
      if (s_status.state == SS_SHOW_PLAYING) {
        s_pause_pending = true;
        s_pause_at_us = s_epoch_us + (int64_t)s_next_window * s_window_us;
        SS_LOGI("show", "pause requested; stopping after window %d",
                s_next_window - 1);
      }
      break;
    case kCmdResume:
      if (s_status.state == SS_SHOW_PAUSED && s_hbp_valid) {
        if (s_next_window >= s_stream_limit) {
          finish_show(esp_timer_get_time());
          break;
        }
        s_epoch_us = esp_timer_get_time() + kLookaheadUs -
                     (int64_t)s_next_window * s_window_us;
        s_next_frames = s_next_window;
        refresh_active_positions();
        s_finish_at_us = 0;
        s_pause_pending = false;
        set_state(SS_SHOW_PLAYING);
        SS_LOGI("show", "resume at window %d", s_next_window);
      }
      break;
    case kCmdStop:
      stop_and_confirm();
      release_buffer();
      s_finish_at_us = 0;
      s_pause_pending = false;
      portENTER_CRITICAL(&s_lock);
      s_status.state = SS_SHOW_IDLE;
      s_status.elapsed_ms = 0;
      s_status.window = 0;
      portEXIT_CRITICAL(&s_lock);
      SS_LOGI("show", "stopped");
      break;
    case kCmdCycle:
      s_cycle = cmd.cycle;
      portENTER_CRITICAL(&s_lock);
      s_status.cycle = cmd.cycle;
      portEXIT_CRITICAL(&s_lock);
      break;
    case kCmdMiss:
      if (s_status.state == SS_SHOW_PLAYING && s_hbp_valid)
        resend_miss(cmd.miss_group, cmd.miss_mask, cmd.miss_board);
      break;
    case kCmdPlaylistAdd:
      portENTER_CRITICAL(&s_lock);
      playlist_add(&s_playlist, cmd.anim);
      portEXIT_CRITICAL(&s_lock);
      break;
    case kCmdPlaylistRemove:
      portENTER_CRITICAL(&s_lock);
      playlist_remove(&s_playlist, cmd.anim);
      portEXIT_CRITICAL(&s_lock);
      break;
    default:
      break;
  }
}

void show_task(void *) {
  for (;;) {
    ShowCommand cmd;
    while (xQueueReceive(s_queue, &cmd, 0) == pdTRUE) handle_command(cmd);
    if (s_status.state == SS_SHOW_PLAYING) {
      play_step();
    } else {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

bool queue_command(uint8_t cmd, const char *path, const char *name,
                   bool cycle) {
  if (s_queue == nullptr) return false;
  ShowCommand c;
  std::memset(&c, 0, sizeof(c));
  c.cmd = cmd;
  c.cycle = cycle;
  if (path != nullptr) std::snprintf(c.path, sizeof(c.path), "%s", path);
  if (name != nullptr) std::snprintf(c.name, sizeof(c.name), "%s", name);
  return xQueueSend(s_queue, &c, 0) == pdTRUE;
}

bool queue_playlist_command(uint8_t cmd, int anim) {
  if (s_queue == nullptr) return false;
  ShowCommand c;
  std::memset(&c, 0, sizeof(c));
  c.cmd = cmd;
  c.anim = (int16_t)anim;
  return xQueueSend(s_queue, &c, 0) == pdTRUE;
}

}  // namespace

extern "C" void show_player_bench_open(bool on) { s_bench_open = on; }

void show_player_init(void) {
  std::memset(&s_status, 0, sizeof(s_status));
  s_status.state = SS_SHOW_IDLE;
  playlist_init(&s_playlist);
  s_queue = xQueueCreate(kQueueDepth, sizeof(ShowCommand));
  if (s_queue == nullptr) {
    SS_LOGE("show", "queue alloc failed");
    return;
  }
  xTaskCreatePinnedToCore(show_task, "show", 8192, nullptr, 5, &s_task, 0);
}

bool show_player_start(const char *path, const char *name, bool cycle) {
  if (!can_transport_running()) {
    SS_LOGW("show", "start refused: CAN is not running");
    return false;
  }
  /* The task sets LOADING when it receives the command.  Setting it here
   * would race the task's own transition to PLAYING on the other core. */
  return queue_command(kCmdStart, path, name, cycle);
}

bool show_player_start_buffer(const uint8_t *data, size_t size,
                              const char *name, bool cycle,
                              uint32_t take_max_um) {
  if (!can_transport_running()) {
    SS_LOGW("show", "start refused: CAN is not running");
    return false;
  }
  if (s_queue == nullptr || data == nullptr || size == 0) return false;
  ShowCommand c;
  std::memset(&c, 0, sizeof(c));
  c.cmd = kCmdStartBuffer;
  c.cycle = cycle;
  c.buf = data;
  c.size = size;
  c.take_max_um = take_max_um;
  if (name != nullptr) std::snprintf(c.name, sizeof(c.name), "%s", name);
  if (xQueueSend(s_queue, &c, 0) != pdTRUE) return false;
  return true;
}

bool show_player_playlist_add(int anim) {
  return queue_playlist_command(kCmdPlaylistAdd, anim);
}

bool show_player_playlist_remove(int anim) {
  return queue_playlist_command(kCmdPlaylistRemove, anim);
}

bool show_player_start_playlist(void) {
  if (!can_transport_running()) {
    SS_LOGW("show", "start refused: CAN is not running");
    return false;
  }
  return queue_command(kCmdStartPlaylist, nullptr, nullptr, false);
}

bool show_player_playlist_empty(void) {
  portENTER_CRITICAL(&s_lock);
  const bool empty = playlist_empty(&s_playlist);
  portEXIT_CRITICAL(&s_lock);
  return empty;
}

int show_player_playlist_items(int *out, int cap) {
  if (out == nullptr) return 0;
  portENTER_CRITICAL(&s_lock);
  const int n = s_playlist.count < cap ? s_playlist.count : cap;
  for (int i = 0; i < n; ++i) out[i] = s_playlist.items[i];
  const int total = s_playlist.count;
  portEXIT_CRITICAL(&s_lock);
  return total;
}

void show_player_pause(void) { queue_command(kCmdPause, nullptr, nullptr, false); }

bool show_player_resume(void) {
  return queue_command(kCmdResume, nullptr, nullptr, false);
}

void show_player_stop(void) { queue_command(kCmdStop, nullptr, nullptr, false); }

void show_player_set_cycle(bool on) {
  queue_command(kCmdCycle, nullptr, nullptr, on);
}

bool show_player_running(void) {
  const ss_show_state_t state = get_state();
  return state == SS_SHOW_LOADING || state == SS_SHOW_PLAYING ||
         state == SS_SHOW_PAUSED;
}

bool show_player_playing(void) { return get_state() == SS_SHOW_PLAYING; }

void show_player_miss_report(int board_id, uint8_t group,
                             const uint16_t mask[4]) {
  if (s_queue == nullptr) return;
  ShowCommand c;
  std::memset(&c, 0, sizeof(c));
  c.cmd = kCmdMiss;
  c.miss_group = group;
  c.miss_board = (int8_t)board_id;
  for (int i = 0; i < MC_AXES_PER_NODE; ++i) c.miss_mask[i] = mask[i];
  xQueueSend(s_queue, &c, 0);
}

void show_player_snapshot(ss_show_status_t *out) {
  if (out == nullptr) return;
  portENTER_CRITICAL(&s_lock);
  *out = s_status;
  out->playlist_count = s_playlist.count;
  out->playlist_pos = (s_playlist.cursor >= 0 && s_playlist.cursor < s_playlist.count)
                          ? (s_playlist.cursor + 1)
                          : 0;
  portEXIT_CRITICAL(&s_lock);
}
