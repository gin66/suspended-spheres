#include "commission.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>

#include <cstdio>
#include <cstring>

#include "app_log.h"
#include "motion_core.h"
#include "show_core/show_core.h"
#include "show_player.h"
#include "span_store.h"

namespace {

enum : int {
  kTypeMotion = 0,
  kTypeSync = 2,
  kTypeStatus = 3,
  kTypeCommand = 4,
  kTypeHome = 5,
  kTypeParam = 6,
  kTypeFault = 7,
  kTypeDisc = 8,
  kTypeMiss = MC_TYPE_MISS,
  kTypeAssign = 10,
  kTypeAsk = 11,
  kTypeVersionReq = MC_TYPE_VERSION_REQ,
  kTypeVersionRsp = MC_TYPE_VERSION_RSP,
  kTypeHealth = MC_TYPE_HEALTH,
  kTypeSpanReport = MC_TYPE_SPAN_REPORT,
};

constexpr uint32_t kAskPeriodMs = 5000u;
constexpr uint32_t kOnlineWindowMs = 10000u;

portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
ss_node_t s_nodes[SS_MAX_BOARDS];
int s_count = 0;
ss_board_map_t s_known[SS_MAX_BOARDS];
bool s_persist_dirty = false;
uint32_t s_last_ask_ms = 0;
uint8_t s_cmd_seq = 0;
int s_selected = 0;
ss_commission_stats_t s_stats;
bool s_span_pending = false;
int s_span_pending_board = -1;
uint8_t s_span_pending_axis = 0;
uint8_t s_span_pending_status = 0;
uint16_t s_span_pending_turns = 0;
pc_vquery_t s_vquery;
bool s_vquery_active = false;

bool s_test_active = false;
int s_test_order[SS_MAX_POSITIONS];
int s_test_count = 0;
int s_test_index = 0;
uint32_t s_test_next_ms = 0;

/* Panel-orchestrated HOME ALL. One axis at a time, every online board in
 * parallel; the node only ever receives a single-axis HOME. This is pure
 * axis homing: a grid position is not required, because an operator homes a
 * freshly built board before assigning it. */
bool s_ha_active = false;
uint8_t s_ha_mode = 0;       /* 0 normal, 1 double-home span */
uint8_t s_ha_axis = 0;
bool s_ha_sent = false;
bool s_ha_wait[SS_MAX_BOARDS] = {};
bool s_ha_seen_homing[SS_MAX_BOARDS] = {};
uint32_t s_ha_axis_ms = 0;
uint32_t s_ha_deadline_ms = 0;
volatile bool s_reidentify_pending = false;
volatile int s_reidentify_board = -1;  /* -1 = broadcast */
volatile uint32_t s_last_reidentify_ms = 0;
constexpr uint32_t kReidentifyRetryMs = 1000u;
/* Ignore orphan status frames for this long after a re-identify. Frames that
 * were already in flight before the board cleared its ID would otherwise
 * schedule another re-identify in a loop. */
constexpr uint32_t kReidentifyHoldoffMs = 2000u;

int find_node_locked(const uint8_t uuid[SS_UUID_LEN]) {
  for (int i = 0; i < s_count; ++i) {
    if (s_nodes[i].used &&
        std::memcmp(s_nodes[i].uuid, uuid, SS_UUID_LEN) == 0) {
      return i;
    }
  }
  return -1;
}

int find_board_locked(int board_id) {
  for (int i = 0; i < s_count; ++i) {
    if (s_nodes[i].used && s_nodes[i].board_id == board_id) return i;
  }
  return -1;
}

int known_lookup_locked(const uint8_t uuid[SS_UUID_LEN]) {
  for (const auto &k : s_known) {
    if (k.board_id >= 0 &&
        std::memcmp(k.uuid, uuid, SS_UUID_LEN) == 0) {
      return k.board_id;
    }
  }
  return -1;
}

int free_board_id_locked(void) {
  bool taken[SS_MAX_BOARDS] = {};
  for (const auto &k : s_known) {
    if (k.board_id >= 0 && k.board_id < SS_MAX_BOARDS) {
      taken[k.board_id] = true;
    }
  }
  for (int i = 0; i < s_count; ++i) {
    const int id = s_nodes[i].board_id;
    if (s_nodes[i].used && id >= 0 && id < SS_MAX_BOARDS) taken[id] = true;
  }
  return pc_config_v2_next_free_board_id(config_store_get(), taken);
}

void known_add_locked(const uint8_t uuid[SS_UUID_LEN], int board_id) {
  for (auto &k : s_known) {
    if (k.board_id >= 0 &&
        std::memcmp(k.uuid, uuid, SS_UUID_LEN) == 0) {
      k.board_id = (int8_t)board_id;
      return;
    }
  }
  for (auto &k : s_known) {
    if (k.board_id < 0) {
      std::memcpy(k.uuid, uuid, SS_UUID_LEN);
      k.board_id = (int8_t)board_id;
      return;
    }
  }
}

void send_ask(void) {
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)mc_id_make(0, kTypeAsk);
  f.len = 8;
  mc_pack_ask(f.data);
  if (can_transport_send(&f)) {
    s_stats.ask_count++;
  } else {
    s_stats.tx_errors++;
  }
}

/* A rebooted master starts with an empty node table, but assigned boards
 * keep their RAM board ID and stay silent on ASK. This clears that ID on one
 * board (board_id >= 0) or on every board (-1) so the ASK that follows
 * re-discovers them. */
bool send_reidentify(int board_id) {
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  const int field = board_id < 0 ? MC_BOARD_ALL : board_id;
  f.id = (uint32_t)mc_id_make(field, kTypeCommand);
  f.len = 8;
  mc_command_t cmd = {};
  cmd.action = MC_CMD_REIDENTIFY;
  cmd.axis_mask = 0;
  if (mc_pack_command(&cmd, f.data) != 0) return false;
  const bool ok = can_transport_send(&f);
  if (ok) {
    if (board_id < 0) {
      SS_LOGI("commission", "re-identify broadcast sent");
    } else {
      SS_LOGI("commission", "re-identify sent to board %d", board_id);
    }
  } else {
    s_stats.tx_errors++;
  }
  return ok;
}

void send_version_req_to(int board_id) {
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  const int field = (board_id < 0) ? MC_BOARD_ALL : board_id;
  f.id = (uint32_t)mc_id_make(field, kTypeVersionReq);
  f.len = 8;
  mc_pack_version_req(f.data);
  if (!can_transport_send(&f)) s_stats.tx_errors++;
}

void send_version_req(void) {
  send_version_req_to(-1);
}

/* Operational stop for one board, used to clear a FAULT after a failed
 * per-axis home so the next axis can start. */
void send_stop_board(int board_id) {
  if (board_id < 0 || board_id >= MC_BOARD_COUNT) return;
  mc_command_t cmd = {};
  cmd.action = MC_CMD_STOP;
  uint8_t payload[8];
  if (mc_pack_command(&cmd, payload) != 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)mc_id_make(board_id, kTypeCommand);
  f.len = 8;
  std::memcpy(f.data, payload, 8);
  if (!can_transport_send(&f)) s_stats.tx_errors++;
}

void send_assign(int board_id, const uint8_t uuid[SS_UUID_LEN]) {
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)mc_id_make(board_id, kTypeAssign);
  f.len = 8;
  mc_pack_uuid(uuid, f.data);
  if (can_transport_send(&f)) {
    s_stats.assign_count++;
    SS_LOGI("commission", "ASSIGN board %d uuid %02x%02x%02x%02x%02x%02x",
            board_id, uuid[0], uuid[1], uuid[2], uuid[3],
            uuid[4], uuid[5]);
  } else {
    s_stats.tx_errors++;
    SS_LOGW("commission", "ASSIGN board %d send failed", board_id);
  }
}

/* Motor 0..3 -> grid position for one board, from the persisted map.  The
 * board never derives this itself; the panel is the only writer. */
void build_posmap(const uint8_t uuid[SS_UUID_LEN],
                  uint8_t position[MC_AXES_PER_NODE]) {
  for (int i = 0; i < MC_AXES_PER_NODE; ++i)
    position[i] = MC_POS_UNASSIGNED;
  const ss_config_t *cfg = config_store_get();
  if (cfg == nullptr) return;
  const int cap = config_store_capacity();
  for (int p = 0; p < cap && p < SS_MAX_POSITIONS; ++p) {
    const ss_position_map_t *m = &cfg->positions[p];
    if (!m->assigned || m->axis >= MC_AXES_PER_NODE) continue;
    if (std::memcmp(m->uuid, uuid, SS_UUID_LEN) != 0) continue;
    position[m->axis] = (uint8_t)p;
  }
}

void send_posmap(int board_id, const uint8_t uuid[SS_UUID_LEN]) {
  mc_posmap_t map;
  build_posmap(uuid, map.position);
  map.seq = s_cmd_seq++;

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_posmap(&map, f.data) != 0) return;
  if (!can_transport_send_timeout(&f, 5)) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "POSMAP board %d send failed", board_id);
    return;
  }
  SS_LOGI("commission",
          "POSMAP board %d: %d %d %d %d", board_id,
          (int)map.position[0], (int)map.position[1],
          (int)map.position[2], (int)map.position[3]);
}

/* Per-axis drum circumference (0.1 mm) from the position map, in one
 * PARAM/DRUM frame.  0 means the firmware default. */
void send_drum(int board_id, const uint8_t uuid[SS_UUID_LEN]) {
  uint8_t position[MC_AXES_PER_NODE];
  build_posmap(uuid, position);
  uint16_t circ[MC_AXES_PER_NODE];
  for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
    circ[i] = position[i] == MC_POS_UNASSIGNED
                  ? 0
                  : config_store_drum_circumference(position[i]);
  }

  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_drum(circ, f.data) != 0) return;
  if (!can_transport_send_timeout(&f, 5)) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "DRUM board %d send failed", board_id);
    return;
  }
  SS_LOGI("commission", "DRUM board %d: %u %u %u %u", board_id, circ[0],
          circ[1], circ[2], circ[3]);
}

void send_motion_cfg(int board_id) {
  const ss_config_t *cfg = config_store_get();
  mc_motion_param_t m;
  m.a_max_0p01m_s2 = cfg->a_max_0p01m_s2;
  m.v_max_mm_s = cfg->v_max_mm_s;
  m.max_steps_s = cfg->max_steps_s;
  m.seq = s_cmd_seq++;
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_motion(&m, f.data) != 0) return;
  if (!can_transport_send_timeout(&f, 5)) s_stats.tx_errors++;
}

void send_home_cfg(int board_id) {
  const ss_config_t *cfg = config_store_get();
  mc_home_a_t a;
  a.pre_down_mm = cfg->home_pre_down_mm;
  a.crawl_mm = cfg->home_crawl_mm;
  a.crawl_speed_0p1mm_s = cfg->home_crawl_speed_0p1mm_s;
  a.seq = s_cmd_seq++;
  mc_home_b_t b;
  b.post_down_mm = cfg->home_post_down_mm;
  b.pos0_mm = cfg->home_pos0_mm;
  b.seq = s_cmd_seq++;
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_home_a(&a, f.data) == 0 &&
      !can_transport_send_timeout(&f, 5)) s_stats.tx_errors++;
  if (mc_pack_param_home_b(&b, f.data) == 0 &&
      !can_transport_send_timeout(&f, 5)) s_stats.tx_errors++;
}

void send_jog_cfg(int board_id) {
  const ss_config_t *cfg = config_store_get();
  mc_jog_param_t j;
  j.jog_margin_mm = cfg->jog_margin_mm;
  j.jog_distance_mm = cfg->jog_distance_mm;
  j.jog_speed_mm_s = cfg->jog_speed_mm_s;
  j.move_to_duration_ms = cfg->move_to_duration_ms;
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_jog(&j, f.data) != 0) return;
  if (!can_transport_send_timeout(&f, 5)) s_stats.tx_errors++;
}

/* Per-axis DIR-pin polarity (0 = normal, 1 = inverted) in one PARAM/DIRPOL
 * frame.  The polarity is a per-axis wiring fact stored by the panel.  The
 * node applies it at the stepper boundary.  Software positions increase
 * downward on every axis.  Pushed on assign/reconnect and before play,
 * like POSMAP and DRUM. */
void send_dirpol(int board_id) {
  mc_dirpol_t d;
  for (int i = 0; i < MC_AXES_PER_NODE; ++i)
    d.inverted[i] = config_store_axis_inverted((uint8_t)i) ? MC_DIR_INVERTED
                                                           : MC_DIR_NORMAL;
  d.seq = s_cmd_seq++;

  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)id;
  f.len = 8;
  if (mc_pack_param_dirpol(&d, f.data) != 0) return;
  if (!can_transport_send_timeout(&f, 5)) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "DIRPOL board %d send failed", board_id);
    return;
  }
  SS_LOGI("commission", "DIRPOL board %d: %u %u %u %u", board_id,
          d.inverted[0], d.inverted[1], d.inverted[2], d.inverted[3]);
}

void handle_disc(const ss_can_frame_t *frame) {
  uint8_t uuid[SS_UUID_LEN];
  if (mc_unpack_uuid(frame->data, uuid) != 0) return;

  int assign_board = -1;
  portENTER_CRITICAL(&s_lock);
  int idx = find_node_locked(uuid);
  if (idx < 0 && s_count < SS_MAX_BOARDS) {
    idx = s_count++;
    std::memset(&s_nodes[idx], 0, sizeof(s_nodes[idx]));
    s_nodes[idx].used = true;
    s_nodes[idx].board_id = -1;
    s_nodes[idx].axis_active = 0xFF;
    std::memcpy(s_nodes[idx].uuid, uuid, SS_UUID_LEN);
  }
  if (idx < 0) {
    portEXIT_CRITICAL(&s_lock);
    SS_LOGW("commission", "node table full; DISC ignored");
    return;
  }

  ss_node_t *node = &s_nodes[idx];
  node->last_seen_ms = frame->timestamp_ms;
  node->advertised = true;
  s_stats.disc_count++;

  /* A board that answers DISC has no live board ID, so always (re)assign.
   * A known UUID keeps the ID it had in the host map. */
  int board_id = known_lookup_locked(uuid);
  if (board_id < 0) board_id = free_board_id_locked();
  if (board_id >= 0) {
    node->board_id = board_id;
    known_add_locked(uuid, board_id);
    s_persist_dirty = true;
    assign_board = board_id;
  }
  portEXIT_CRITICAL(&s_lock);

  if (assign_board >= 0) {
    send_assign(assign_board, uuid);
    send_posmap(assign_board, uuid);
    send_drum(assign_board, uuid);
    send_motion_cfg(assign_board);
    send_home_cfg(assign_board);
    send_jog_cfg(assign_board);
    send_dirpol(assign_board);
    commission_send_geometry(assign_board);
  } else {
    SS_LOGE("commission", "no free board ID for a discovered node");
  }
}

void handle_status(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS) return;

  mc_status_t st;
  if (mc_unpack_status(frame->data, &st) != 0) return;

  const uint32_t now = millis();
  bool orphan = false;
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    node->last_seen_ms = frame->timestamp_ms;
    node->last_status_ms = frame->timestamp_ms;
    node->status_seen = true;
    node->state = st.state;
    node->fault_flags = st.fault_flags;
    std::memcpy(node->following_error, st.following_error,
                sizeof(node->following_error));
    node->buffer_depth = st.buffer_depth;
    node->last_seq = st.last_seq;
  } else if (!s_reidentify_pending &&
             (uint32_t)(now - s_last_reidentify_ms) >= kReidentifyHoldoffMs) {
    s_reidentify_pending = true;
    s_reidentify_board = board_id;
    orphan = true;
  }
  portEXIT_CRITICAL(&s_lock);

  if (orphan) {
    SS_LOGW("commission",
            "board %d is active but has no node here; re-identify scheduled",
            board_id);
  }
}

void handle_miss(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS || frame->len != 8) return;

  uint16_t mask[MC_AXES_PER_NODE];
  uint8_t group = 0, counter = 0, flags = 0;
  if (show_miss_unpack(frame->data, mask, &group, &counter, &flags) != 0)
    return;

  portENTER_CRITICAL(&s_lock);
  s_stats.miss_reports++;
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) node->miss_mask[i] = mask[i];
    node->miss_group = group;
    node->miss_counter = counter;
    node->miss_reports++;
  }
  portEXIT_CRITICAL(&s_lock);

  /* Queue a resend only when a position this board actually owns is missing.
   * A node with fewer than four motors reports its unused axes as missing;
   * there is nothing to resend for those. */
  if (flags & 0x01u) {
    uint8_t position[MC_AXES_PER_NODE];
    if (!commission_positions_for_board(board_id, position)) return;
    bool relevant = false;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
      if (position[i] == MC_POS_UNASSIGNED) continue;
      if ((mask[i] & 0xFFu) != 0xFFu) {
        relevant = true;
        break;
      }
    }
    if (!relevant) return;
    SS_LOGW("commission",
            "MISS board %d group=%u ctr=%u %02x %02x %02x %02x", board_id,
            (unsigned)group, (unsigned)counter, (unsigned)(mask[0] & 0xFF),
            (unsigned)(mask[1] & 0xFF), (unsigned)(mask[2] & 0xFF),
            (unsigned)(mask[3] & 0xFF));
    show_player_miss_report(board_id, group, mask);
  }
}

void handle_span_report(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS || frame->len != 8) return;

  mc_span_report_t report;
  if (mc_unpack_span_report(frame->data, &report) != 0) return;

  const uint32_t now = millis();
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    node->span_seen = true;
    node->span_axis = report.axis;
    node->span_status = report.status;
    node->span_turns_x100 = report.turns_x100;
    node->span_accept_steps = report.accept_steps;
    node->last_span_ms = now;
    node->axis_failed = pc_axis_failed_from_span(
        node->axis_failed, report.axis, report.status);
  }
  s_span_pending = true;
  s_span_pending_board = board_id;
  s_span_pending_axis = report.axis;
  s_span_pending_status = report.status;
  s_span_pending_turns = report.turns_x100;
  portEXIT_CRITICAL(&s_lock);

  SS_LOGI("commission", "SPAN board %d axis %u turns %u.%02u status %u",
          board_id, (unsigned)report.axis,
          (unsigned)(report.turns_x100 / 100u),
          (unsigned)(report.turns_x100 % 100u), (unsigned)report.status);
}

void handle_health(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS || frame->len != 8) return;

  mc_health_t h;
  if (mc_unpack_health(frame->data, &h) != 0) return;

  const uint32_t now = millis();
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    const uint8_t old_otpw = node->otpw_mask;
    const uint8_t old_ot = node->ot_mask;

    node->health_seen = true;
    node->last_health_ms = frame->timestamp_ms;
    node->mcu_temp_c = h.mcu_temp_c;
    node->otpw_mask = h.otpw_mask;
    node->ot_mask = h.ot_mask;
    node->diag_mask = h.diag_mask;
    node->diag_suspect_mask = h.diag_suspect_mask;
    node->ntc_t0_c = h.ntc_t0_c;
    node->ntc_bed_c = h.ntc_bed_c;
    node->health_valid = h.valid_mask;
    node->health_seq = h.seq;
    node->homed_mask = h.homed_mask;
    node->axis_failed =
        pc_axis_failed_from_homed(node->axis_failed, h.homed_mask);
    portEXIT_CRITICAL(&s_lock);

    if (h.otpw_mask != old_otpw) {
      SS_LOGW("health", "board %d OTPW mask 0x%02x -> 0x%02x", board_id,
              (unsigned)old_otpw, (unsigned)h.otpw_mask);
    }
    if (h.ot_mask != old_ot) {
      SS_LOGE("health", "board %d OT mask 0x%02x -> 0x%02x", board_id,
              (unsigned)old_ot, (unsigned)h.ot_mask);
    }
  } else {
    if (!s_reidentify_pending &&
        (uint32_t)(now - s_last_reidentify_ms) >= kReidentifyHoldoffMs) {
      s_reidentify_pending = true;
      s_reidentify_board = board_id;
    }
    portEXIT_CRITICAL(&s_lock);
  }
}

void handle_version(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS) return;

  mc_version_t v;
  if (mc_unpack_version_rsp(frame->data, &v) != 0) return;

  const uint32_t now = millis();
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    node->version_seen = true;
    node->last_version_ms = frame->timestamp_ms;
    node->version_flags = v.flags;
    node->current_build = v.build;
    if ((v.flags & MC_VERSION_FLAG_DIRTY) != 0) {
      std::snprintf(node->sw_version, sizeof(node->sw_version),
                    "%u.%u.%u-dirty", (unsigned)v.major, (unsigned)v.minor,
                    (unsigned)v.patch);
    } else {
      std::snprintf(node->sw_version, sizeof(node->sw_version), "%u.%u.%u",
                    (unsigned)v.major, (unsigned)v.minor, (unsigned)v.patch);
    }
    if (s_vquery_active) pc_vquery_response(&s_vquery, board_id);
    s_persist_dirty = true;
  } else if (!s_reidentify_pending &&
             (uint32_t)(now - s_last_reidentify_ms) >= kReidentifyHoldoffMs) {
    s_reidentify_pending = true;
    s_reidentify_board = board_id;
  }
  portEXIT_CRITICAL(&s_lock);
}

void recompute_stats(void) {
  portENTER_CRITICAL(&s_lock);
  const uint32_t now = millis();
  uint32_t discovered = 0;
  uint32_t assigned_boards = 0;
  uint32_t online = 0;
  for (int i = 0; i < s_count; ++i) {
    if (!s_nodes[i].used) continue;
    discovered++;
    if (s_nodes[i].board_id >= 0) assigned_boards++;
    if ((uint32_t)(now - s_nodes[i].last_seen_ms) <= kOnlineWindowMs) online++;
  }
  s_stats.discovered_boards = discovered;
  s_stats.assigned_boards = assigned_boards;
  s_stats.discovered_steppers = discovered * SS_AXES_PER_BOARD;
  s_stats.online_boards = online;
  portEXIT_CRITICAL(&s_lock);

  s_stats.assigned_positions = (uint32_t)config_store_assigned_count();
  s_stats.capacity = (uint32_t)config_store_capacity();
  s_stats.unassigned_positions =
      s_stats.capacity > s_stats.assigned_positions
          ? s_stats.capacity - s_stats.assigned_positions
          : 0;
  s_stats.unassigned_steppers =
      s_stats.discovered_steppers > s_stats.assigned_positions
          ? s_stats.discovered_steppers - s_stats.assigned_positions
          : 0;
}

}  // namespace

bool commission_send_posmap(int board_id) {
  uint8_t uuid[SS_UUID_LEN];
  bool found = false;
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    std::memcpy(uuid, s_nodes[idx].uuid, SS_UUID_LEN);
    found = true;
  }
  portEXIT_CRITICAL(&s_lock);
  if (!found) return false;
  send_posmap(board_id, uuid);
  send_drum(board_id, uuid);
  send_motion_cfg(board_id);
  send_home_cfg(board_id);
  send_jog_cfg(board_id);
  send_dirpol(board_id);
  commission_send_geometry(board_id);
  return true;
}

bool commission_positions_for_board(int board_id, uint8_t position[4]) {
  uint8_t uuid[SS_UUID_LEN];
  bool found = false;
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    std::memcpy(uuid, s_nodes[idx].uuid, SS_UUID_LEN);
    found = true;
  }
  portEXIT_CRITICAL(&s_lock);
  if (!found) return false;
  build_posmap(uuid, position);
  return true;
}

bool commission_any_fault(void) {
  int faulted[SS_MAX_BOARDS];
  int count = 0;
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count; ++i) {
    if (!s_nodes[i].used || !s_nodes[i].status_seen) continue;
    if (s_nodes[i].board_id < 0) continue;
    if (s_nodes[i].state == MC_STATUS_FAULT ||
        s_nodes[i].state == MC_STATUS_WAIT_DRIVER ||
        s_nodes[i].fault_flags != 0) {
      faulted[count++] = i;
    }
  }
  portEXIT_CRITICAL(&s_lock);

  for (int k = 0; k < count; ++k) {
    ss_node_t node;
    if (!commission_get_node(faulted[k], &node)) continue;
    /* A known board with no assigned position cannot affect the show; its
     * stale fault bits must not stop every other ball. */
    if (node.assigned_positions == 0) continue;
    SS_LOGW("commission", "fault board %d state %u flags 0x%02x",
            node.board_id, (unsigned)node.state, (unsigned)node.fault_flags);
    return true;
  }
  return false;
}

bool commission_all_stopped(void) {
  bool stopped = true;
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count; ++i) {
    if (!s_nodes[i].used || !s_nodes[i].status_seen) continue;
    if (s_nodes[i].state != MC_STATUS_IDLE &&
        s_nodes[i].state != MC_STATUS_WAIT_DRIVER) {
      stopped = false;
      break;
    }
  }
  portEXIT_CRITICAL(&s_lock);
  return stopped;
}

void commission_sync_posmaps(void) {
  int ids[SS_MAX_BOARDS];
  uint8_t uuids[SS_MAX_BOARDS][SS_UUID_LEN];
  int count = 0;
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count && count < SS_MAX_BOARDS; ++i) {
    if (!s_nodes[i].used || s_nodes[i].board_id < 0) continue;
    ids[count] = s_nodes[i].board_id;
    std::memcpy(uuids[count], s_nodes[i].uuid, SS_UUID_LEN);
    ++count;
  }
  portEXIT_CRITICAL(&s_lock);
  for (int i = 0; i < count; ++i) {
    send_posmap(ids[i], uuids[i]);
    send_drum(ids[i], uuids[i]);
    send_motion_cfg(ids[i]);
    send_home_cfg(ids[i]);
    send_jog_cfg(ids[i]);
    send_dirpol(ids[i]);
    commission_send_geometry(ids[i]);
  }
}

void commission_init(void) {
  portENTER_CRITICAL(&s_lock);
  std::memset(s_nodes, 0, sizeof(s_nodes));
  s_count = 0;
  for (int i = 0; i < SS_MAX_BOARDS; ++i) s_nodes[i].axis_active = 0xFF;
  for (auto &k : s_known) k.board_id = -1;
  portEXIT_CRITICAL(&s_lock);

  commission_reload_config();
  s_last_ask_ms = millis() - kAskPeriodMs;  /* first ASK immediately */
  s_reidentify_pending = true;
  s_reidentify_board = -1;
  s_selected = 0;
  s_test_active = false;
  s_test_count = 0;
  s_test_index = 0;
  SS_LOGI("commission", "ready; ASK every %u ms", (unsigned)kAskPeriodMs);
}

void commission_reload_config(void) {
  const ss_config_t *cfg = config_store_get();
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < SS_MAX_BOARDS; ++i) s_known[i] = cfg->boards[i];
  portEXIT_CRITICAL(&s_lock);
}

void handle_position(const ss_can_frame_t *frame) {
  const int board_id = mc_id_field((int)frame->id);
  if (board_id < 0 || board_id >= SS_MAX_BOARDS || frame->len != 8) return;
  mc_position_bits_t b;
  if (mc_unpack_position_bits(frame->data, &b) != 0) return;
  if (b.sub != MC_PARAM_POSITION) return;
  const uint32_t now = millis();
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) {
    ss_node_t *node = &s_nodes[idx];
    node->position_folded_0p1mm[0] = (uint16_t)b.axis0;
    node->position_folded_0p1mm[1] = (uint16_t)b.axis1;
    node->position_folded_0p1mm[2] = (uint16_t)b.axis2;
    node->position_folded_0p1mm[3] = (uint16_t)b.axis3;
    node->position_seen = true;
    node->last_position_ms = now;
  }
  portEXIT_CRITICAL(&s_lock);
}

int32_t commission_effective_l_min_0p1mm(bool *cap_clamped) {
  const ss_config_t *cfg = config_store_get();
  const int cap_n = config_store_capacity();
  int32_t usable[PC_MAX_POSITIONS];
  int n = 0;
  const uint16_t top = (uint16_t)(span_store_margin_mm() * 10u);
  const uint16_t bottom = (uint16_t)(span_store_bottom_margin_mm() * 10u);
  for (int p = 0; p < cap_n && p < PC_MAX_POSITIONS; ++p) {
    const pc_position_t *pm = &cfg->positions[p];
    if (!pm->assigned) continue;
    const int idx = commission_find_node(pm->uuid);
    ss_node_t node;
    if (idx < 0 || !commission_get_node(idx, &node) || node.board_id < 0)
      continue;
    const uint16_t turns = span_store_get(node.board_id, pm->axis);
    if (turns == 0) continue;   /* not measured: no range fact */
    uint16_t circ = config_store_drum_circumference((uint8_t)p);
    if (circ < 200 || circ > 4000) circ = 1257;
    usable[n++] = pc_axis_range_0p1mm(turns, circ, top, bottom);
  }
  return pc_effective_l_min_0p1mm(span_store_span_mm(), usable, n,
                                  cap_clamped);
}

bool commission_send_geometry(int board_id) {
  if (board_id < 0 || board_id >= SS_MAX_BOARDS) return false;
  mc_geometry_t g = {};
  g.top_margin_0p1mm = (uint16_t)(span_store_margin_mm() * 10u);
  const int32_t l_min = commission_effective_l_min_0p1mm(nullptr);
  g.l_min_0p1mm = l_min > 0 ? (uint16_t)l_min : 0;
  g.bottom_margin_0p1mm = (uint16_t)(span_store_bottom_margin_mm() * 10u);
  uint8_t pos[4] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                    MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
  commission_positions_for_board(board_id, pos);
  for (int a = 0; a < 4; ++a) {
    uint16_t circ = 0;
    if (pos[a] != MC_POS_UNASSIGNED) {
      circ = config_store_drum_circumference((uint8_t)pos[a]);
    }
    if (circ < 200 || circ > 4000) circ = 1257;
    /* No stored span (or a span too short for the margins) pushes 0 = "no
     * range": the node refuses the multi-motor run until a new double home
     * (FR-MOT-017).  The global span is the authoring scale and is never a
     * stroke — substituting it here would turn a thread-exchange clear into
     * a 2000 mm stroke. */
    const int32_t l = pc_axis_range_0p1mm(
        span_store_get(board_id, (uint8_t)a), circ,
        g.top_margin_0p1mm, g.bottom_margin_0p1mm);
    g.l_axis_0p1mm[a] = (uint16_t)l;
  }
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return false;
  uint8_t data[8];
  bool ok = true;
  if (mc_pack_geometry(&g, data) == 0) {
    ss_can_frame_t f;
    std::memset(&f, 0, sizeof(f));
    f.len = 8;
    f.id = (uint32_t)id;
    std::memcpy(f.data, data, 8);
    ok = can_transport_send(&f) && ok;
  } else {
    ok = false;
  }
  mc_position_bits_t lb = {};
  lb.sub = MC_PARAM_GEOMETRY_L;
  lb.axis0 = g.l_axis_0p1mm[0];
  lb.axis1 = g.l_axis_0p1mm[1];
  lb.axis2 = g.l_axis_0p1mm[2];
  lb.axis3 = g.l_axis_0p1mm[3];
  if (mc_pack_position_bits(&lb, data) == 0) {
    ss_can_frame_t f;
    std::memset(&f, 0, sizeof(f));
    f.len = 8;
    f.id = (uint32_t)id;
    std::memcpy(f.data, data, 8);
    ok = can_transport_send(&f) && ok;
  } else {
    ok = false;
  }
  return ok;
}

void commission_send_geometry_all(void) {
  for (int i = 0; i < SS_MAX_BOARDS; ++i) {
    int bid;
    portENTER_CRITICAL(&s_lock);
    bid = s_nodes[i].used ? s_nodes[i].board_id : -1;
    portEXIT_CRITICAL(&s_lock);
    if (bid >= 0) commission_send_geometry(bid);
  }
}

/* Retire one axis's RAM span count on the node (PARAM/SPAN_CLEAR): the
 * thread exchange deleted the stored measurement, so the node must stop
 * capping a home at the retired count.  The caller pushes the no-range
 * geometry behind this frame; the node holds the axis at no range until a
 * new double home (FR-MOT-017, NFR-MAINT-002). */
bool commission_clear_span(int board_id, uint8_t axis) {
  if (board_id < 0 || board_id >= SS_MAX_BOARDS || axis >= 4) return false;
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return false;
  uint8_t data[8];
  if (mc_pack_span_clear(axis, data) != 0) return false;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  f.id = (uint32_t)id;
  std::memcpy(f.data, data, 8);
  if (!can_transport_send(&f)) {
    SS_LOGW("commission", "SPAN_CLEAR board %d axis %u send failed",
            board_id, axis);
    return false;
  }
  SS_LOGI("commission", "SPAN_CLEAR board %d axis %u", board_id, axis);
  return true;
}

/* PARAM/TAKE (MC_PARAM_TAKE) sequence: one increment per send, so a node
 * can tell a resend of the same extent from a new one. */
static uint8_t s_take_seq = 0;

bool commission_send_take_extent(int board_id, uint32_t take_max_um) {
  if (board_id < 0 || board_id >= SS_MAX_BOARDS) return false;
  const int id = mc_id_make(board_id, kTypeParam);
  if (id < 0) return false;
  uint8_t data[8];
  if (mc_pack_param_take(take_max_um, s_take_seq, data) != 0) return false;
  ++s_take_seq;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  f.id = (uint32_t)id;
  std::memcpy(f.data, data, 8);
  return can_transport_send(&f);
}

void commission_send_take_extent_all(uint32_t take_max_um) {
  for (int i = 0; i < SS_MAX_BOARDS; ++i) {
    int bid;
    portENTER_CRITICAL(&s_lock);
    bid = s_nodes[i].used ? s_nodes[i].board_id : -1;
    portEXIT_CRITICAL(&s_lock);
    if (bid >= 0) commission_send_take_extent(bid, take_max_um);
  }
}

void commission_on_frame(const ss_can_frame_t *frame, void *ctx) {
  (void)ctx;
  if (frame == nullptr) return;
  if (!mc_id_valid((int)frame->id)) return;

  switch (mc_id_type((int)frame->id)) {
    case kTypeDisc:      handle_disc(frame);
      break;
    case kTypeStatus:
      handle_status(frame);
      break;
    case kTypeVersionRsp:
      handle_version(frame);
      break;
    case kTypeHealth:
      handle_health(frame);
      break;
    case kTypeParam:
      handle_position(frame);
      break;
    case kTypeMiss:
      handle_miss(frame);
      break;
    case kTypeSpanReport:
      handle_span_report(frame);
      break;
    case kTypeFault:
      SS_LOGW("commission", "fault frame id=0x%03lx board=%d",
              (unsigned long)frame->id, mc_id_field((int)frame->id));
      break;
    default:
      break;
  }
}

void commission_poll(void) {
  const uint32_t now = millis();

  const bool ask_due = (uint32_t)(now - s_last_ask_ms) >= kAskPeriodMs;
  bool sent_reidentify = false;
  if (can_transport_running()) {
    /* A status/health/version frame from an unknown board ID means the board
     * kept its RAM ID while this table lost it. Recover that board at once,
     * not only on the boot broadcast; the retry limit keeps the 10 Hz status
     * stream from turning into a TX storm. */
    const bool retry_ok =
        (uint32_t)(now - s_last_reidentify_ms) >= kReidentifyRetryMs;
    if (s_reidentify_pending && (ask_due || retry_ok)) {
      if (send_reidentify(s_reidentify_board)) {
        s_reidentify_pending = false;
        s_last_reidentify_ms = now;
        sent_reidentify = true;
      }
    }
    if (ask_due || sent_reidentify) {
      s_last_ask_ms = now;
      send_ask();
    }
  }

  if (s_vquery_active) {
    const int r = pc_vquery_poll(&s_vquery, now);
    if (r == 1) {
      for (int i = 0; i < s_vquery.missing_count; ++i) {
        send_version_req_to(s_vquery.missing[i]);
      }
      SS_LOGI("commission", "VERSION retry %d to %d boards",
              s_vquery.attempt, s_vquery.missing_count);
    } else if (r < 0) {
      s_vquery_active = false;
      if (s_vquery.missing_count > 0) {
        SS_LOGW("commission", "%d boards did not answer VERSION_REQ",
                s_vquery.missing_count);
      }
    }
  }

  /* Board IDs are assigned in the CAN callback but persisted here, on the
   * main loop, so the config store is only mutated from one task. */
  if (s_persist_dirty) {
    bool still_dirty = false;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < s_count; ++i) {
      if (!s_nodes[i].used || s_nodes[i].board_id < 0) continue;
      if (config_store_get_board_id(s_nodes[i].uuid) !=
          s_nodes[i].board_id) {
        if (!config_store_set_board_id(s_nodes[i].uuid,
                                       s_nodes[i].board_id)) {
          still_dirty = true;
          continue;
        }
      }
      if (s_nodes[i].version_seen) {
        const ss_board_map_t *old =
            config_store_get_board(s_nodes[i].uuid);
        if (old == nullptr || old->last_build != s_nodes[i].current_build ||
            old->version_flags != s_nodes[i].version_flags) {
          char result[24];
          std::snprintf(result, sizeof(result), "build %lu",
                        (unsigned long)s_nodes[i].current_build);
          if (!config_store_set_board_version(
                  s_nodes[i].uuid, s_nodes[i].board_id,
                  s_nodes[i].current_build, s_nodes[i].version_flags,
                  result)) {
            still_dirty = true;
          }
        }
      }
    }
    portEXIT_CRITICAL(&s_lock);
    s_persist_dirty = still_dirty;
  }

  commission_test_run_poll();
  commission_home_all_poll();
  recompute_stats();
}

int commission_node_count(void) {
  portENTER_CRITICAL(&s_lock);
  const int n = s_count;
  portEXIT_CRITICAL(&s_lock);
  return n;
}

bool commission_get_node(int index, ss_node_t *out) {
  if (out == nullptr) return false;
  bool ok = false;
  portENTER_CRITICAL(&s_lock);
  if (index >= 0 && index < s_count && s_nodes[index].used) {
    *out = s_nodes[index];
    ok = true;
  }
  portEXIT_CRITICAL(&s_lock);
  if (ok) {
    out->assigned_positions = 0;
    const ss_config_t *cfg = config_store_get();
    for (int i = 0; i < config_store_capacity(); ++i) {
      const ss_position_map_t *p = &cfg->positions[i];
      if (p->assigned &&
          std::memcmp(p->uuid, out->uuid, SS_UUID_LEN) == 0) {
        out->assigned_positions++;
      }
    }
  }
  return ok;
}

const ss_commission_stats_t *commission_stats(void) {
  recompute_stats();
  return &s_stats;
}

int commission_find_node(const uint8_t uuid[8]) {
  if (uuid == nullptr) return -1;
  portENTER_CRITICAL(&s_lock);
  const int idx = find_node_locked(uuid);
  portEXIT_CRITICAL(&s_lock);
  return idx;
}

bool commission_query_version(int board_id) {
  if (!can_transport_running()) return false;
  if (board_id < 0 || board_id >= MC_BOARD_COUNT) return false;
  portENTER_CRITICAL(&s_lock);
  const int idx = find_board_locked(board_id);
  if (idx >= 0) s_nodes[idx].version_seen = false;
  portEXIT_CRITICAL(&s_lock);
  send_version_req_to(board_id);
  return true;
}

bool commission_query_versions(void) {
  if (!can_transport_running()) return false;
  int ids[SS_MAX_BOARDS];
  int count = 0;
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count; ++i) {
    if (!s_nodes[i].used || s_nodes[i].board_id < 0) continue;
    /* QUERY ALL clears version_valid before it asks. */
    s_nodes[i].version_seen = false;
    ids[count++] = s_nodes[i].board_id;
  }
  portEXIT_CRITICAL(&s_lock);
  send_version_req();
  pc_vquery_start(&s_vquery, ids, count, millis());
  s_vquery_active = true;
  SS_LOGI("commission", "VERSION query sent to %d boards", count);
  return true;
}

int commission_selected_index(void) { return s_selected; }

void commission_select(int index) {
  const int n = commission_node_count();
  if (n <= 0) {
    s_selected = 0;
    return;
  }
  if (index < 0) index = 0;
  if (index >= n) index = n - 1;
  s_selected = index;
}

/* Clear the panel's disengaged record for axes the node re-energises: a
 * HOME, HOME x2, jog or move-to brings the driver back, so the MOTOR screen
 * must stop showing the axis as free to turn by hand. */
static void commission_clear_disengaged(int node_index, uint8_t axis_mask) {
  if (node_index < 0) return;
  portENTER_CRITICAL(&s_lock);
  if (node_index < s_count) {
    s_nodes[node_index].disengaged_mask &= (uint8_t)~axis_mask;
  }
  portEXIT_CRITICAL(&s_lock);
}

bool commission_test_motor(const uint8_t uuid[8], uint8_t axis,
                           ss_motor_action_t action, uint16_t distance_mm,
                           uint16_t speed_mm_s) {
  if (uuid == nullptr || axis >= SS_AXES_PER_BOARD) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;

  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;

  if (action == SS_MOTOR_HOME) {
    return commission_home(uuid, axis, 0, 0);
  }

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  {
    mc_command_t cmd = {};
    cmd.action = (action == SS_MOTOR_STOP) ? MC_CMD_STOP
                 : (action == SS_MOTOR_UP) ? MC_CMD_UP
                                           : MC_CMD_DOWN;
    cmd.axis_mask = (uint8_t)(1u << axis);
    cmd.distance_mm = distance_mm;
    cmd.speed_mm_s = speed_mm_s;
    cmd.seq = s_cmd_seq++;
    f.id = (uint32_t)mc_id_make(node.board_id, kTypeCommand);
    mc_pack_command(&cmd, f.data);
  }

  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "motor %s board %d axis %u send failed",
            action == SS_MOTOR_HOME ? "HOME"
            : action == SS_MOTOR_UP ? "UP"
            : action == SS_MOTOR_DOWN ? "DOWN"
                                      : "STOP",
            node.board_id, (unsigned)axis);
  } else if (action == SS_MOTOR_UP || action == SS_MOTOR_DOWN) {
    /* The jog auto-enables the driver: the axis is energised again. */
    commission_clear_disengaged(idx, (uint8_t)(1u << axis));
  }
  return ok;
}

static uint8_t all_jog_used_mask(int board_id) {
  uint8_t pos[4];
  uint8_t mask = 0;
  if (!commission_positions_for_board(board_id, pos)) return 0;
  for (int a = 0; a < SS_AXES_PER_BOARD; ++a) {
    if (pos[a] != 0xFF) mask |= (uint8_t)(1u << a);
  }
  return mask;
}

bool commission_test_motor_all(const uint8_t uuid[8], bool up,
                               uint16_t distance_mm, uint16_t speed_mm_s) {
  if (uuid == nullptr) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;
  if ((uint32_t)(millis() - node.last_seen_ms) > kOnlineWindowMs) return false;
  const uint8_t used = all_jog_used_mask(node.board_id);
  pc_all_jog_facts_t facts = {};
  facts.used_mask = used;
  facts.homed_mask = node.homed_mask;
  facts.state = node.state;
  for (int a = 0; a < SS_AXES_PER_BOARD; ++a) {
    if (span_store_get(node.board_id, (uint8_t)a) > 0)
      facts.span_ok_mask |= (uint8_t)(1u << a);
  }
  const uint8_t mask = pc_all_jog_mask(&facts);
  if (mask == 0) {
    SS_LOGW("motor", "all-motors jog refused board %d (used=0x%02x homed=0x%02x "
            "span=0x%02x state=%u)",
            node.board_id, (unsigned)used, (unsigned)node.homed_mask,
            (unsigned)facts.span_ok_mask, (unsigned)node.state);
    return false;
  }

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  mc_command_t cmd = {};
  cmd.action = up ? MC_CMD_UP : MC_CMD_DOWN;
  cmd.axis_mask = mask;
  cmd.distance_mm = distance_mm;
  cmd.speed_mm_s = speed_mm_s;
  cmd.seq = s_cmd_seq++;
  f.id = (uint32_t)mc_id_make(node.board_id, kTypeCommand);
  mc_pack_command(&cmd, f.data);
  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "motor ALL %s board %d mask 0x%02x send failed",
            up ? "UP" : "DOWN", node.board_id, (unsigned)mask);
  } else {
    commission_clear_disengaged(idx, mask);
  }
  return ok;
}

bool commission_test_motor_all_stop(const uint8_t uuid[8]) {
  if (uuid == nullptr) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;
  uint8_t mask = all_jog_used_mask(node.board_id);
  if (mask == 0) mask = MC_AXIS_MASK_ALL;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  mc_command_t cmd = {};
  cmd.action = MC_CMD_STOP;
  cmd.axis_mask = mask;
  cmd.seq = s_cmd_seq++;
  f.id = (uint32_t)mc_id_make(node.board_id, kTypeCommand);
  mc_pack_command(&cmd, f.data);
  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "motor ALL STOP board %d send failed",
            node.board_id);
  }
  return ok;
}

bool commission_home(const uint8_t uuid[8], uint8_t axis,
                     uint16_t max_turns, uint16_t backoff_mm) {
  if (uuid == nullptr || axis >= SS_AXES_PER_BOARD) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;

  mc_home_t home = {};
  home.axis_mask = (uint8_t)(1u << axis);
  home.mode = MC_HOME_MODE_NORMAL;
  home.max_turns = max_turns;
  home.backoff_mm = backoff_mm;
  home.flags = MC_HOME_FLAG_MONITOR_SG;

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  f.id = (uint32_t)mc_id_make(node.board_id, kTypeHome);
  if (mc_pack_home_ex(&home, f.data) != 0) return false;
  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "HOME board %d axis %u send failed", node.board_id,
            (unsigned)axis);
  } else {
    if (max_turns == 0) {
      SS_LOGW("commission",
              "HOME board %d axis %u: no stored span, default search cap",
              node.board_id, (unsigned)axis);
    }
    SS_LOGI("commission", "HOME board %d axis %u turns %u backoff %u mm",
            node.board_id, (unsigned)axis, (unsigned)max_turns,
            (unsigned)backoff_mm);
    /* HOME re-energises the driver and re-references the axis. */
    commission_clear_disengaged(idx, (uint8_t)(1u << axis));
  }
  return ok;
}

bool commission_move_to(const uint8_t uuid[8], uint8_t axis,
                        uint16_t target_mm) {
  if (uuid == nullptr || axis >= SS_AXES_PER_BOARD || target_mm == 0)
    return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;
  if ((node.homed_mask & (uint8_t)(1u << axis)) == 0) {
    SS_LOGW("commission", "MOVE_TO board %d axis %u not homed", node.board_id,
            (unsigned)axis);
    return false;
  }

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  f.id = (uint32_t)mc_id_make(node.board_id, kTypeCommand);
  mc_command_t cmd = {};
  cmd.action = MC_CMD_MOVE_TO;
  cmd.axis_mask = (uint8_t)(1u << axis);
  cmd.distance_mm = target_mm;
  cmd.seq = s_cmd_seq++;
  mc_pack_command(&cmd, f.data);
  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "MOVE_TO board %d axis %u target %u send failed",
            node.board_id, (unsigned)axis, (unsigned)target_mm);
  } else {
    SS_LOGI("commission", "MOVE_TO board %d axis %u target %u mm",
            node.board_id, (unsigned)axis, (unsigned)target_mm);
    commission_clear_disengaged(idx, (uint8_t)(1u << axis));
  }
  return ok;
}

bool commission_measure_span(const uint8_t uuid[8], uint8_t axis,
                             uint16_t max_turns) {
  if (uuid == nullptr || axis >= SS_AXES_PER_BOARD) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;

  mc_home_t home = {};
  home.axis_mask = (uint8_t)(1u << axis);
  home.mode = MC_HOME_MODE_SPAN;
  home.flags = MC_HOME_FLAG_MONITOR_SG;
  home.max_turns = max_turns == 0 ? 200 : max_turns;

  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.len = 8;
  f.id = (uint32_t)mc_id_make(node.board_id, kTypeHome);
  if (mc_pack_home_ex(&home, f.data) != 0) return false;
  const bool ok = can_transport_send(&f);
  if (!ok) {
    s_stats.tx_errors++;
    SS_LOGW("commission", "SPAN board %d axis %u send failed", node.board_id,
            (unsigned)axis);
  } else {
    SS_LOGI("commission", "SPAN board %d axis %u cap %u", node.board_id,
            (unsigned)axis, (unsigned)home.max_turns);
    /* HOME x2 re-energises the driver and re-measures the axis. */
    commission_clear_disengaged(idx, (uint8_t)(1u << axis));
  }
  return ok;
}

bool commission_take_span_report(int *board_id, uint8_t *axis,
                                 uint8_t *status, uint16_t *turns_x100) {
  bool any = false;
  portENTER_CRITICAL(&s_lock);
  if (s_span_pending) {
    any = true;
    if (board_id != nullptr) *board_id = s_span_pending_board;
    if (axis != nullptr) *axis = s_span_pending_axis;
    if (status != nullptr) *status = s_span_pending_status;
    if (turns_x100 != nullptr) *turns_x100 = s_span_pending_turns;
    s_span_pending = false;
  }
  portEXIT_CRITICAL(&s_lock);
  return any;
}

/* MOTORS ON/OFF for one axis mask of one board field.  board_id < 0
 * broadcasts to every board (MC_BOARD_ALL). */
static bool commission_motor_power_mask(bool enable, int board_id,
                                        uint8_t axis_mask) {
  const int field = board_id < 0 ? MC_BOARD_ALL : board_id;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)mc_id_make(field, kTypeCommand);
  f.len = 8;
  mc_command_t cmd = {};
  cmd.action = enable ? MC_CMD_MOTOR_ENABLE : MC_CMD_MOTOR_DISABLE;
  cmd.axis_mask = axis_mask;
  cmd.seq = s_cmd_seq++;
  if (mc_pack_command(&cmd, f.data) != 0) return false;
  const bool ok = can_transport_send(&f);
  if (ok) {
    SS_LOGI("commission", "MOTORS %s field %d mask 0x%02X",
            enable ? "ON" : "OFF", field, (unsigned)axis_mask);
  } else {
    s_stats.tx_errors++;
  }
  return ok;
}

bool commission_motor_power(bool enable, int board_id) {
  const bool ok =
      commission_motor_power_mask(enable, board_id, MC_AXIS_MASK_ALL);
  if (ok && enable) {
    /* Re-energising re-tightens every axis of the board(s): drop their
     * disengaged records so the MOTOR screen stops showing OFF. */
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < s_count; ++i) {
      if (!s_nodes[i].used) continue;
      if (board_id < 0 || s_nodes[i].board_id == board_id) {
        s_nodes[i].disengaged_mask = 0;
      }
    }
    portEXIT_CRITICAL(&s_lock);
  }
  return ok;
}

bool commission_disengage_axis(const uint8_t uuid[SS_UUID_LEN], uint8_t axis) {
  if (uuid == nullptr || axis >= SS_AXES_PER_BOARD) return false;
  const int idx = commission_find_node(uuid);
  if (idx < 0) return false;
  ss_node_t node;
  if (!commission_get_node(idx, &node) || node.board_id < 0) return false;

  /* Single-axis MOTOR_DISABLE: the node cancels homing, span, playback and
   * sine and de-energises exactly the masked axis; the board's other axes
   * stay energised. */
  const bool ok = commission_motor_power_mask(false, node.board_id,
                                              (uint8_t)(1u << axis));
  if (!ok) {
    SS_LOGW("commission", "DISENGAGE board %d axis %u send failed",
            node.board_id, (unsigned)axis);
    return false;
  }
  portENTER_CRITICAL(&s_lock);
  if (idx < s_count) {
    s_nodes[idx].disengaged_mask |= (uint8_t)(1u << axis);
  }
  portEXIT_CRITICAL(&s_lock);
  SS_LOGI("commission", "DISENGAGE board %d axis %u", node.board_id,
          (unsigned)axis);
  return true;
}

bool commission_stop_all(void) {
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = (uint32_t)mc_id_make(MC_BOARD_ALL, kTypeCommand);
  f.len = 8;
  mc_command_t cmd = {};
  cmd.action = MC_CMD_STOP;
  cmd.axis_mask = MC_AXIS_MASK_ALL;
  mc_pack_command(&cmd, f.data);
  const bool ok = can_transport_send(&f);
  if (!ok) s_stats.tx_errors++;
  return ok;
}

bool commission_test_run_start(void) {
  const ss_config_t *cfg = config_store_get();
  const int capacity = config_store_capacity();
  if (config_store_assigned_count() != capacity) {
    SS_LOGW("testrun", "refused: %d of %d positions assigned",
            config_store_assigned_count(), capacity);
    return false;
  }

  /* Every assigned position must have a live node with a board ID before a
   * cascade starts; otherwise a sphere silently never moves. */
  for (int i = 0; i < capacity; ++i) {
    const ss_position_map_t *p = &cfg->positions[i];
    if (!p->assigned) continue;
    const int idx = commission_find_node(p->uuid);
    ss_node_t node;
    if (idx < 0 || !commission_get_node(idx, &node) || node.board_id < 0 ||
        (uint32_t)(millis() - node.last_seen_ms) > kOnlineWindowMs) {
      SS_LOGW("testrun", "refused: position %d has no live board", i);
      return false;
    }
  }

  s_test_count = 0;
  for (int row = 0; row < cfg->grid_rows; ++row) {
    const bool reverse = cfg->test_serpentine && (row % 2 == 1);
    for (int k = 0; k < cfg->grid_cols; ++k) {
      const int col = reverse ? (cfg->grid_cols - 1 - k) : k;
      const int pos = row * cfg->grid_cols + col;
      if (pos < SS_MAX_POSITIONS && cfg->positions[pos].assigned) {
        s_test_order[s_test_count++] = pos;
      }
    }
  }

  s_test_index = 0;
  s_test_next_ms = millis();
  s_test_active = true;
  SS_LOGI("testrun", "start: %d spheres, %umm down at %umm/s, gap %ums",
          s_test_count, (unsigned)cfg->test_drop_mm,
          (unsigned)cfg->test_speed_mm_s,
          (unsigned)cfg->test_step_delay_ms);
  return true;
}

void commission_test_run_stop(void) {
  if (s_test_active) SS_LOGW("testrun", "stopped by operator");
  s_test_active = false;
  commission_stop_all();
}

void commission_test_run_poll(void) {
  if (!s_test_active) return;
  const uint32_t now = millis();
  if ((int32_t)(now - s_test_next_ms) < 0) return;

  if (s_test_index >= s_test_count) {
    s_test_active = false;
    SS_LOGI("testrun", "complete");
    return;
  }

  const ss_config_t *cfg = config_store_get();
  const int pos = s_test_order[s_test_index++];
  const ss_position_map_t *p = &cfg->positions[pos];
  const int idx = commission_find_node(p->uuid);
  ss_node_t node;
  if (idx < 0 || !commission_get_node(idx, &node) || node.board_id < 0 ||
      (uint32_t)(millis() - node.last_seen_ms) > kOnlineWindowMs) {
    SS_LOGE("testrun", "position %d board vanished; stopping", pos);
    s_test_active = false;
    commission_stop_all();
    return;
  }

  if (!commission_test_motor(p->uuid, p->axis, SS_MOTOR_DOWN,
                             cfg->test_drop_mm, cfg->test_speed_mm_s)) {
    SS_LOGE("testrun", "position %d command failed; stopping", pos);
    s_test_active = false;
    commission_stop_all();
    return;
  }

  const uint32_t move_ms =
      (uint32_t)cfg->test_drop_mm * 1000u / (uint32_t)cfg->test_speed_mm_s;
  s_test_next_ms = now + move_ms + cfg->test_step_delay_ms;

  if (s_test_index >= s_test_count) {
    s_test_active = false;
    SS_LOGI("testrun", "last sphere commanded; cascade done");
  }
}

bool commission_test_run_active(void) { return s_test_active; }

int commission_test_run_remaining(void) {
  if (!s_test_active) return 0;
  const int left = s_test_count - s_test_index;
  return left > 0 ? left : 0;
}

/* --- Panel-orchestrated HOME ALL ----------------------------------------
 * The node never homes a mask. For each axis 0..3 the panel sends one
 * single-axis HOME to every online board, waits for each board to leave
 * HOMING (done or fault), then moves to the next axis. Mode 1 uses the
 * double-home span request (mode 1) and its SPAN_REPORT. A grid position is
 * not required: this homes the axes of a board that is not yet assigned. */
bool commission_home_all_start(uint8_t mode) {
  if (s_ha_active) return false;
  if (!can_transport_running()) return false;
  if (show_player_running() || commission_test_run_active()) return false;

  s_ha_mode = mode ? 1 : 0;
  s_ha_axis = 0;
  s_ha_sent = false;
  for (int i = 0; i < SS_MAX_BOARDS; ++i) {
    s_ha_wait[i] = false;
    s_ha_seen_homing[i] = false;
  }
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count; ++i) {
    s_nodes[i].axis_failed = 0;
    s_nodes[i].axis_active = 0xFF;
  }
  portEXIT_CRITICAL(&s_lock);
  s_ha_active = true;
  SS_LOGI("home", "ALL start mode %u", (unsigned)s_ha_mode);
  return true;
}

void commission_home_all_stop(void) {
  if (!s_ha_active) return;
  for (int i = 0; i < s_count; ++i) {
    if (!s_ha_wait[i]) continue;
    ss_node_t n;
    if (commission_get_node(i, &n) && n.board_id >= 0) send_stop_board(n.board_id);
    s_ha_wait[i] = false;
  }
  portENTER_CRITICAL(&s_lock);
  for (int i = 0; i < s_count; ++i) s_nodes[i].axis_active = 0xFF;
  portEXIT_CRITICAL(&s_lock);
  s_ha_active = false;
  SS_LOGI("home", "ALL stopped");
}

bool commission_home_all_active(void) { return s_ha_active; }
uint8_t commission_home_all_axis(void) { return s_ha_active ? s_ha_axis : 0xFF; }
uint8_t commission_home_all_mode(void) { return s_ha_mode; }

void commission_home_all_poll(void) {
  if (!s_ha_active) return;
  const uint32_t now = millis();
  if (s_ha_axis >= 4) {
    s_ha_active = false;
    SS_LOGI("home", "ALL complete");
    return;
  }

  if (!s_ha_sent) {
    int sent = 0;
    for (int i = 0; i < s_count; ++i) {
      ss_node_t n;
      if (!commission_get_node(i, &n) || !n.used || n.board_id < 0) continue;
      const bool online =
          (uint32_t)(now - n.last_seen_ms) <= kOnlineWindowMs;
      portENTER_CRITICAL(&s_lock);
      if (online) {
        s_nodes[i].axis_active = s_ha_axis;
      } else {
        s_nodes[i].axis_failed |= (uint8_t)(1u << s_ha_axis);
        s_nodes[i].axis_active = 0xFF;
      }
      portEXIT_CRITICAL(&s_lock);
      if (!online) {
        SS_LOGW("home", "ALL board %d axis %u offline", n.board_id,
                (unsigned)s_ha_axis);
        continue;
      }

      const uint16_t span_x100 = span_store_get(n.board_id, s_ha_axis);
      uint16_t max_turns = (uint16_t)((span_x100 + 99u) / 100u);
      if (s_ha_mode) {
        if (max_turns == 0) max_turns = 200;
        /* todo/37: worst case is unwind + wind of the full stroke,
         * 2 * 2 m / (40 mm * pi) ~ 31.8 turns; never cap below 35.  The
         * node floors independently; this also protects older nodes. */
        if (max_turns < MC_HOME_MIN_TURNS) max_turns = MC_HOME_MIN_TURNS;
        commission_measure_span(n.uuid, s_ha_axis, max_turns);
      } else {
        commission_home(n.uuid, s_ha_axis, max_turns, 0);
      }
      s_ha_wait[i] = true;
      s_ha_seen_homing[i] = false;
      ++sent;
    }
    s_ha_sent = true;
    s_ha_axis_ms = now;
    s_ha_deadline_ms = now + (s_ha_mode ? 300000u : 240000u);
    if (sent == 0) {
      ++s_ha_axis;
      s_ha_sent = false;
    }
    return;
  }

  int pending = 0;
  const uint8_t bit = (uint8_t)(1u << s_ha_axis);
  for (int i = 0; i < s_count; ++i) {
    if (!s_ha_wait[i]) continue;
    ss_node_t n;
    if (!commission_get_node(i, &n)) {
      s_ha_wait[i] = false;
      continue;
    }
    const bool online =
        (uint32_t)(now - n.last_seen_ms) <= kOnlineWindowMs;
    if (n.state == MC_STATUS_HOMING) s_ha_seen_homing[i] = true;
    const bool done = online && s_ha_seen_homing[i] &&
                      n.state == MC_STATUS_IDLE && (n.homed_mask & bit);
    const bool failed =
        !online || n.state == MC_STATUS_FAULT ||
        n.state == MC_STATUS_WAIT_DRIVER ||
        (int32_t)(now - s_ha_deadline_ms) >= 0;
    if (!done && !failed) {
      ++pending;
      continue;
    }
    s_ha_wait[i] = false;
    portENTER_CRITICAL(&s_lock);
    s_nodes[i].axis_active = 0xFF;
    if (failed) s_nodes[i].axis_failed |= bit;
    portEXIT_CRITICAL(&s_lock);
    if (failed && n.board_id >= 0) send_stop_board(n.board_id);
    if (failed) {
      const uint16_t span = n.board_id >= 0
                                ? span_store_get(n.board_id, s_ha_axis)
                                : 0;
      SS_LOGW("home",
              "ALL board %d axis %u failed state=%u fault=0x%02x homed=0x%02x "
              "online=%d span=%u deadline=%ldms",
              n.board_id, (unsigned)s_ha_axis, (unsigned)n.state,
              (unsigned)n.fault_flags, (unsigned)n.homed_mask, online ? 1 : 0,
              (unsigned)span, (long)((int32_t)(now - s_ha_deadline_ms)));
    } else {
      SS_LOGI("home", "ALL board %d axis %u done span=%u", n.board_id,
              (unsigned)s_ha_axis,
              (unsigned)(n.board_id >= 0
                             ? span_store_get(n.board_id, s_ha_axis)
                             : 0));
    }
  }
  if (pending == 0) {
    ++s_ha_axis;
    s_ha_sent = false;
  }
}
