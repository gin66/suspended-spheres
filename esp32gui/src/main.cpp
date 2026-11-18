/*
 * esp32gui — installation master and operator UI.
 *
 * Stage 1 scaffolding + stage 3 commissioning UI. There is no WiFi, no OTA and
 * no .private secret in this project. CAN runs through can_transport; the
 * default bench build is the mock because the bus is not wired yet.
 */

#include <Arduino.h>
#include "release_gate.h"
#include <lvgl.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <Preferences.h>

#include <cstdio>
#include <cstring>

#include "animation_store.h"
#include "app_log.h"
#include "app_watchdog.h"
#include "board_ws7.h"
#include "can_monitor.h"
#include "can_transport.h"
#include "commission.h"
#include "config_store.h"
#include "firmware_image.h"
#include "motion_core.h"
#include "net_manager.h"
#include <esp_heap_caps.h>
#include "katapult_client.h"
#include "panel_console.h"
#include "panel_ota.h"
#include "panel_update.h"
#include "show_player.h"
#include "ui.h"
#include "upgrade_manager.h"

#ifndef SS_FW_VERSION
#define SS_FW_VERSION "dev"
#endif
#ifndef SS_BUILD_ID
#define SS_BUILD_ID 0
#endif

namespace {

/* RGB565 draw buffer in internal RAM. The panel DMA cannot cross into PSRAM. */
uint8_t s_draw_buf[BOARD_WS7_SCREEN_WIDTH * BOARD_WS7_DRAW_LINES * 2];

/* ui_snapshot_t is ~17 KiB, far too large for a task stack. It lives in
 * .bss and is only touched by snapshot_task. */
ui_snapshot_t *s_snapshot = nullptr;
lv_display_t *s_display = nullptr;
SemaphoreHandle_t s_lvgl_mux = nullptr;
uint32_t s_test_run_started_ms = 0;

Preferences s_ui_prefs;
const uint16_t kDisplayTimeouts[] = {0, 30, 60, 300};
uint16_t s_display_timeout_s = 60;
uint32_t s_display_last_ms = 0;
bool s_display_on = true;
bool s_display_wake_lock = false;
int s_selected_animation = 0;
bool s_show_cycle_on = false;
char s_animation_status[64] = "";
char s_panel_status[64] = "";
ss_can_id_entry_t *s_can_scratch = nullptr;

static uint32_t lv_tick_cb(void) { return (uint32_t)millis(); }

void can_rx_callback(const ss_can_frame_t *frame, void *ctx) {
  (void)ctx;
  app_watchdog_note_can_rx();
  katapult_on_frame(frame);
  can_monitor_push(frame);
  commission_on_frame(frame, nullptr);
}

void on_safe_hold(const char *reason) {
  SS_LOGE("main", "safe hold: %s", reason != nullptr ? reason : "?");
  commission_stop_all();
}

const ss_node_t *selected_node(ss_node_t *out) {
  const int index = commission_selected_index();
  if (!commission_get_node(index, out)) return nullptr;
  return out;
}

void action_node_select(int index) {
  commission_select(index);
}

void action_motor(int action, int axis) {
  ss_node_t node;
  if (selected_node(&node) == nullptr || node.board_id < 0) {
    SS_LOGW("motor", "no assigned board selected");
    return;
  }
  const ss_config_t *cfg = config_store_get();
  ss_motor_action_t op = SS_MOTOR_STOP;
  uint16_t distance = 10;
  uint16_t speed = cfg->test_speed_mm_s;
  switch (action) {
    case 0:
      op = SS_MOTOR_HOME;
      distance = 0;
      break;
    case 1:
      op = SS_MOTOR_UP;
      break;
    case 2:
      op = SS_MOTOR_DOWN;
      break;
    default:
      op = SS_MOTOR_STOP;
      distance = 0;
      break;
  }
  commission_test_motor(node.uuid, (uint8_t)axis, op, distance, speed);
}

void action_assign_position(int position, int axis) {
  ss_node_t node;
  if (selected_node(&node) == nullptr || node.board_id < 0) {
    SS_LOGW("motor", "cannot assign: no assigned board selected");
    return;
  }
  if (config_store_assign_position((uint8_t)position, node.uuid,
                                   (uint8_t)axis)) {
    SS_LOGI("motor", "position %d <- board %d axis %d", position, node.board_id,
            axis);
  }
}

void action_unassign_position(int position) {
  config_store_unassign_position((uint8_t)position);
}

void action_grid_select(int position) {
  const ss_config_t *cfg = config_store_get();
  if (position < 0 || position >= config_store_capacity()) return;
  const ss_position_map_t *p = &cfg->positions[position];
  if (!p->assigned) return;
  const int idx = commission_find_node(p->uuid);
  if (idx >= 0) commission_select(idx);
}

void action_config_grid(int cols, int rows) {
  if (!config_store_set_grid((uint8_t)cols, (uint8_t)rows)) {
    SS_LOGW("config", "grid %dx%d rejected", cols, rows);
  }
  commission_sync_posmaps();
}

void action_config_test(int drop_mm, int speed_mm_s, int delay_ms, int serp) {
  if (!config_store_set_test_params((uint16_t)drop_mm, (uint16_t)speed_mm_s,
                                    (uint16_t)delay_ms, serp != 0)) {
    SS_LOGW("config", "test parameters rejected");
  }
}

void action_config_drum(uint16_t circumference_0p1mm) {
  if (!config_store_set_drum_circumference(circumference_0p1mm)) {
    SS_LOGW("config", "drum circumference %u rejected",
            (unsigned)circumference_0p1mm);
    return;
  }
  /* Re-send POSMAP + DRUM so the nodes pick up the new calibration. */
  commission_sync_posmaps();
}

void action_config_save(void) {
  commission_poll(); /* flush newly assigned board IDs into the config */
  if (config_store_save()) {
    SS_LOGI("config", "saved to SPIFFS");
  } else {
    SS_LOGE("config", "save failed");
  }
}

void action_config_reset(void) {
  config_store_reset_defaults();
  commission_reload_config();
  commission_select(0);
  commission_sync_posmaps();
}

void action_config_clear_map(void) {
  config_store_clear_positions();
  commission_sync_posmaps();
  SS_LOGI("config", "grid mapping cleared (unsaved)");
}

void action_test_start(void) {
  if (commission_test_run_start()) {
    s_test_run_started_ms = millis();
  }
}

void action_test_stop(void) { commission_test_run_stop(); }

void action_display_timeout_set(uint16_t seconds) {
  const int n = (int)(sizeof(kDisplayTimeouts) / sizeof(kDisplayTimeouts[0]));
  bool allowed = false;
  for (int i = 0; i < n; ++i) {
    if (kDisplayTimeouts[i] == seconds) {
      allowed = true;
      break;
    }
  }
  if (!allowed) return;
  s_display_timeout_s = seconds;
  s_display_last_ms = millis();
  if (s_ui_prefs.begin("ssui", false)) {
    s_ui_prefs.putUShort("timeout", s_display_timeout_s);
    s_ui_prefs.end();
  }
  SS_LOGI("display", "off timeout %us", (unsigned)s_display_timeout_s);
}

void action_display_timeout_cycle(void) {
  const int n = (int)(sizeof(kDisplayTimeouts) / sizeof(kDisplayTimeouts[0]));
  int idx = 0;
  for (int i = 0; i < n; ++i) {
    if (kDisplayTimeouts[i] == s_display_timeout_s) {
      idx = i;
      break;
    }
  }
  action_display_timeout_set(kDisplayTimeouts[(idx + 1) % n]);
}

void display_power_poll(void) {
  /* The update overlay is visible first; after a short dwell the backlight
   * is cut so the flash write cannot show a garbled RGB frame. */
  if (panel_update_blank_due(millis(), 1500u)) {
    board_ws7_backlight(false);
    s_display_on = false;
    panel_update_mark_blanked(true);
    SS_LOGI("ota", "backlight off for flash write");
  }
  bool pu_active = false;
  bool pu_error = false;
  panel_update_get(&pu_active, &pu_error, nullptr, nullptr, 0, nullptr, 0);
  (void)pu_active;
  if (panel_update_blanked() && pu_error) {
    board_ws7_backlight(true);
    s_display_on = true;
    s_display_last_ms = millis();
    panel_update_mark_blanked(false);
    SS_LOGW("ota", "update failed; backlight restored");
  }
  if (!s_display_on || s_display_timeout_s == 0) return;
  /* Never blank a running commissioning pass or a firmware queue. */
  if (commission_test_run_active() || upgrade_manager_active()) {
    s_display_last_ms = millis();
    return;
  }
  if ((uint32_t)(millis() - s_display_last_ms) >=
      (uint32_t)s_display_timeout_s * 1000u) {
    s_display_on = false;
    s_display_wake_lock = false;
    board_ws7_backlight(false);
    SS_LOGI("display", "backlight off after %us", (unsigned)s_display_timeout_s);
  }
}

/* First touch only wakes the panel.  The full press is consumed so the same
 * tap cannot activate the control underneath the finger. */
void panel_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data) {
  board_ws7_touch_read_cb(indev, data);
  const bool pressed = data->state == LV_INDEV_STATE_PRESSED;
  if (s_display_wake_lock) {
    data->state = LV_INDEV_STATE_RELEASED;
    if (!pressed) {
      s_display_wake_lock = false;
      s_display_last_ms = millis();
    }
    return;
  }
  if (!s_display_on) {
    if (pressed) {
      s_display_on = true;
      s_display_wake_lock = true;
      s_display_last_ms = millis();
      board_ws7_backlight(true);
      SS_LOGI("display", "wake by first touch");
    }
    data->state = LV_INDEV_STATE_RELEASED;
    return;
  }
  if (pressed) s_display_last_ms = millis();
}

void action_log_clear(void) { app_log_clear(); }

void action_animation_refresh(void) {
  animation_store_refresh();
  const int n = animation_store_count();
  std::snprintf(s_animation_status, sizeof(s_animation_status),
                "%d animation%s on SD", n, n == 1 ? "" : "s");
  SS_LOGI("anim", "refresh: %s", s_animation_status);
}

void action_animation_add(int index) {
  SS_LOGI("anim", "playlist add %d requested", index);
}

void action_animation_remove(int index) {
  SS_LOGI("anim", "playlist remove %d requested", index);
}

void action_animation_select(int index) {
  if (index < 0) index = 0;
  if (index >= UI_MAX_ANIMATIONS) index = UI_MAX_ANIMATIONS - 1;
  s_selected_animation = index;
}

void action_animation_load(void) {
  char name[40];
  if (!animation_store_get_name(s_selected_animation, name, sizeof(name))) {
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "no animation selected");
    return;
  }
  if (!can_transport_running()) {
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "CAN is off");
    return;
  }
  const ss_commission_stats_t *cs = commission_stats();
  if (cs != nullptr && cs->assigned_positions < cs->capacity) {
    /* The master still sends all 120 position frames; a position without an
     * owner is simply ignored by every Fly.  Report it, do not block the
     * burst: this is also how a bench validates the stream before all nodes
     * are commissioned. */
    SS_LOGW("anim", "%lu positions unassigned; those balls stay still",
            (unsigned long)(cs->capacity - cs->assigned_positions));
  }
  if (cs != nullptr && cs->online_boards < cs->assigned_boards) {
    /* Degraded mode is allowed: an offline node simply holds its four
     * balls.  Log it, but do not block the other 116. */
    SS_LOGW("anim", "%lu boards offline; degraded show",
            (unsigned long)(cs->assigned_boards - cs->online_boards));
  }
  ss_show_status_t st;
  show_player_snapshot(&st);
  if (st.state == SS_SHOW_PAUSED && std::strcmp(st.name, name) == 0) {
    if (show_player_resume())
      std::snprintf(s_animation_status, sizeof(s_animation_status),
                    "resuming %s", name);
    return;
  }
  char path[160];
  std::snprintf(path, sizeof(path), "/sdcard/animations/%s", name);
  /* The nodes must have the current motor -> position map before the first
   * window.  A node that just rebooted has none yet. */
  commission_sync_posmaps();
  if (show_player_start(path, name, s_show_cycle_on)) {
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "loading %s", name);
    SS_LOGI("anim", "show start requested: %s", name);
  } else {
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "show request refused");
  }
}

void action_animation_cycle(bool on) {
  s_show_cycle_on = on;
  show_player_set_cycle(on);
  SS_LOGI("anim", "cycle %s", on ? "on" : "off");
}

void action_animation_pause(void) {
  show_player_pause();
  std::snprintf(s_animation_status, sizeof(s_animation_status), "pausing");
}

void action_animation_stop(void) {
  show_player_stop();
  std::snprintf(s_animation_status, sizeof(s_animation_status), "stop sent");
  SS_LOGW("anim", "show stop requested");
}

void action_animation_stop_immediate(void) {
  commission_stop_all();
  show_player_stop();
  std::snprintf(s_animation_status, sizeof(s_animation_status),
                "immediate stop sent");
  SS_LOGW("anim", "immediate stop sent to all boards");
}

void action_version_query_all(void) {
  if (commission_query_versions()) {
    SS_LOGI("upgrade", "VERSION query sent");
  } else {
    SS_LOGW("upgrade", "VERSION query refused: CAN is not running");
  }
  upgrade_manager_refresh();
}

void action_upgrade_selected(void) {
  if (!upgrade_manager_start_selected())
    SS_LOGW("upgrade", "UPGRADE SELECTED refused");
}

void action_upgrade_all_outdated(void) {
  if (!upgrade_manager_start_all())
    SS_LOGW("upgrade", "UPGRADE ALL OUTDATED refused");
}

void action_upgrade_stop(void) { upgrade_manager_stop(); }

void action_wifi_setup(void) { net_manager_setup(); }
void action_wifi_ap(void) { net_manager_ap(); }
void action_wifi_new_ap_key(void) { net_manager_ap_new_key(); }
void action_wifi_set_ap_key(const char *key) {
  if (!net_manager_set_ap_key(key))
    SS_LOGW("wifi", "AP key must be 8..63 characters");
}
void action_wifi_off(void) { net_manager_off(); }
void action_wifi_retry(void) { net_manager_retry(); }
void action_wifi_forget(void) { net_manager_forget(); }
void action_wifi_scan(void) { net_manager_scan(); }
void action_service_toggle(void) { net_manager_service_toggle(); }
void action_github_check(void) { net_manager_github_check(); }
void action_github_install(void) { net_manager_github_install(); }
void action_wifi_connect(const char *ssid, const char *password) {
  if (!net_manager_connect(ssid, password))
    SS_LOGW("wifi", "connect refused: SSID/password required");
}
void action_wifi_set_admin(const char *password) {
  if (!net_manager_set_admin(password))
    SS_LOGW("wifi", "admin password required");
}

void action_panel_update(void) {
  std::snprintf(s_panel_status, sizeof(s_panel_status), "starting...");
  if (!panel_ota_start(s_panel_status, sizeof(s_panel_status)))
    SS_LOGW("ota", "%s", s_panel_status);
}

void action_can_start(void) {
  if (!can_transport_start(1000000u, can_rx_callback, nullptr)) {
    SS_LOGE("can", "start failed");
    return;
  }
  app_watchdog_set_can_expected(!can_transport_is_mock());
}

void action_can_stop(void) {
  /* Drop the link requirement first: the stop deliberately silences the bus
   * for >150 ms and must not trip the "CAN link silent" safe hold. */
  app_watchdog_set_can_expected(false);
  can_transport_stop();
}

void action_can_clear(void) { can_monitor_reset(); }

#ifdef SS_CAN_MOCK
void action_mock_inject(void) {
  static uint8_t counter = 1;
  ss_can_frame_t f;
  std::memset(&f, 0, sizeof(f));
  f.id = 8; /* field 0, type DISC */
  f.len = 8;
  f.data[0] = counter++;
  f.data[1] = 0x11;
  f.data[2] = 0x22;
  f.data[3] = 0x33;
  f.data[4] = 0x44;
  f.data[5] = 0x55;
  f.data[6] = 0x66;
  f.data[7] = 0x77;
  can_transport_mock_inject(&f);
  SS_LOGI("mock", "injected DISC node");
}
#endif

void build_snapshot(ui_snapshot_t *snap) {
  std::memset(snap, 0, sizeof(*snap));

  const ss_config_t *cfg = config_store_get();
  const ss_commission_stats_t *stats = commission_stats();
  const app_watchdog_status_t *wd = app_watchdog_status();
  ss_can_stats_t can;
  can_transport_get_stats(&can);

  snap->can_running = can.running;
  snap->can_mock = can.mock;
  snap->bus_ok = can.running && !can.bus_off;
  snap->can_rx_frames = can.rx_frames;
  snap->can_tx_frames = can.tx_frames;
  snap->can_errors = can.tx_failed + can.bus_errors;
  snap->can_tx_failed = can.tx_failed;
  snap->can_rx_dropped = can.rx_dropped;
  snap->can_bus_off = can.bus_off;

  const ss_can_monitor_counters_t *mon = can_monitor_counters();
  snap->can_rate_1s = mon->rate_1s;
  snap->can_dropped = mon->dropped;
  snap->can_unique_ids = mon->unique_ids;
  int can_n = s_can_scratch != nullptr
                  ? can_monitor_copy(s_can_scratch, SS_CAN_MONITOR_MAX_IDS)
                  : 0;
  if (can_n > UI_MAX_CAN_IDS) can_n = UI_MAX_CAN_IDS;
  snap->can_entry_count = can_n;
  for (int i = 0; i < can_n; ++i) {
    const ss_can_id_entry_t *src = &s_can_scratch[i];
    ui_can_entry_t *dst = &snap->can_entries[i];
    dst->identifier = src->identifier;
    dst->type = (uint8_t)mc_id_type((int)src->identifier);
    dst->data_len = src->data_len;
    std::memcpy(dst->data, src->data, sizeof(dst->data));
    dst->frame_count = src->frame_count;
    dst->changed_count = src->changed_count;
    dst->interval_ms = src->interval_ms;
    dst->interval_min_ms = src->interval_min_ms;
    dst->interval_max_ms = src->interval_max_ms;
  }
  ss_show_status_t show;
  show_player_snapshot(&show);
  const bool test_run = commission_test_run_active();
  const bool show_loading = show.state == SS_SHOW_LOADING;
  const bool show_playing = show.state == SS_SHOW_PLAYING;
  const bool show_paused = show.state == SS_SHOW_PAUSED;
  const bool show_fault = show.state == SS_SHOW_FAULT;
  const bool show_active = show_loading || show_playing || show_paused;

  snap->safe_hold = wd->safe_hold;
  snap->show_playing = show_playing;
  snap->show_cycle = (show_active || show_fault) ? show.cycle : s_show_cycle_on;
  std::snprintf(snap->hold_reason, sizeof(snap->hold_reason), "%s",
                wd->hold_reason);
  if (!test_run && show_active) {
    std::snprintf(snap->run_state, sizeof(snap->run_state), "%s",
                  show_loading ? "LOADING" : (show_paused ? "PAUSED" : "PLAYING"));
    std::snprintf(snap->pattern_name, sizeof(snap->pattern_name), "%s",
                  show.name[0] ? show.name : "NO ANIMATION");
    snap->elapsed_ms = show_loading ? 0 : show.elapsed_ms;
  } else if (!test_run && show_fault) {
    std::snprintf(snap->run_state, sizeof(snap->run_state), "FAULT");
    std::snprintf(snap->pattern_name, sizeof(snap->pattern_name), "%s",
                  show.name[0] ? show.name : "NO ANIMATION");
    snap->elapsed_ms = 0;
  } else {
    std::snprintf(snap->run_state, sizeof(snap->run_state), "%s",
                  test_run ? "TEST RUN" : (wd->safe_hold ? "SAFE HOLD" : "IDLE"));
    std::snprintf(snap->pattern_name, sizeof(snap->pattern_name), "%s",
                  test_run ? "COMMISSIONING TEST" : "NO ANIMATION");
    snap->elapsed_ms = test_run ? (millis() - s_test_run_started_ms) : 0;
  }
  snap->uptime_s = millis() / 1000u;

  snap->discovered_boards = stats->discovered_boards;
  snap->assigned_boards = stats->assigned_boards;
  snap->online_boards = stats->online_boards;
  snap->discovered_steppers = stats->discovered_steppers;
  snap->assigned_positions = stats->assigned_positions;
  snap->unassigned_positions = stats->unassigned_positions;
  snap->unassigned_steppers = stats->unassigned_steppers;
  snap->capacity = stats->capacity;

  snap->node_count = commission_node_count();
  if (snap->node_count > UI_MAX_NODES) snap->node_count = UI_MAX_NODES;
  for (int i = 0; i < snap->node_count; ++i) {
    ss_node_t n;
    if (!commission_get_node(i, &n)) continue;
    ui_node_t *u = &snap->nodes[i];
    u->used = n.used;
    std::memcpy(u->uuid, n.uuid, sizeof(u->uuid));
    u->board_id = n.board_id;
    u->online = (uint32_t)(millis() - n.last_seen_ms) <= 10000u;
    u->status_seen = n.status_seen;
    u->state = n.state;
    u->fault_flags = n.fault_flags;
    u->buffer_depth = n.buffer_depth;
    u->health_seen = n.health_seen;
    u->health_age_ms =
        n.health_seen ? (uint32_t)(millis() - n.last_health_ms) : 0u;
    u->mcu_temp_c = n.mcu_temp_c;
    u->otpw_mask = n.otpw_mask;
    u->ot_mask = n.ot_mask;
    u->diag_mask = n.diag_mask;
    u->ntc_t0_c = n.ntc_t0_c;
    u->ntc_bed_c = n.ntc_bed_c;
    u->health_valid = n.health_valid;
    u->health_seq = n.health_seq;
    u->version_seen = n.version_seen;
    std::snprintf(u->sw_version, sizeof(u->sw_version), "%s", n.sw_version);
    u->version_flags = n.version_flags;
    u->current_build = n.current_build;
    u->version_age_ms = n.version_seen
                            ? (uint32_t)(millis() - n.last_version_ms)
                            : 0u;
    u->assigned_positions = n.assigned_positions;
  }
  upgrade_manager_snapshot(snap);
  net_manager_snapshot(snap);
  snap->selected_node = commission_selected_index();
  int animation_count = 0;
  char animation_status[64] = "no animations";
  animation_store_snapshot(&animation_count, snap->animations,
                           UI_MAX_ANIMATIONS, animation_status,
                           sizeof(animation_status));
  if (s_selected_animation >= animation_count)
    s_selected_animation = animation_count > 0 ? animation_count - 1 : 0;
  snap->animation_count = animation_count;
  snap->selected_animation = s_selected_animation;
  snap->animation_loading = show_loading;
  std::snprintf(snap->animation_source, sizeof(snap->animation_source), "SD");
  /* A running show owns the status line; an old action message must not
   * reappear after it ends. */
  if (show_active || show_fault) s_animation_status[0] = '\0';
  const char *status_text = nullptr;
  if (show_fault) status_text = show.error;
  else if (show_loading) status_text = "loading";
  else if (show_playing) status_text = "playing";
  else if (show_paused) status_text = "paused";
  else status_text = s_animation_status[0] ? s_animation_status : animation_status;
  std::snprintf(snap->animation_status, sizeof(snap->animation_status), "%s",
                status_text != nullptr ? status_text : "idle");
  snap->grid_cols = cfg->grid_cols;
  snap->grid_rows = cfg->grid_rows;
  for (int pos = 0; pos < UI_MAX_POSITIONS; ++pos) {
    if (pos >= config_store_capacity()) break;
    const ss_position_map_t *p = &cfg->positions[pos];
    snap->cells[pos].assigned = p->assigned;
    snap->cells[pos].axis = p->axis;
    snap->cells[pos].node_index = -1;
    if (p->assigned) {
      const int idx = commission_find_node(p->uuid);
      if (idx >= 0) snap->cells[pos].node_index = idx;
    }
  }

  snap->test_drop_mm = cfg->test_drop_mm;
  snap->test_speed_mm_s = cfg->test_speed_mm_s;
  snap->test_step_delay_ms = cfg->test_step_delay_ms;
  snap->test_serpentine = cfg->test_serpentine != 0;
  snap->drum_circumference_0p1mm = cfg->drum_circumference_0p1mm;
  snap->test_run_active = commission_test_run_active();
  snap->test_run_remaining = commission_test_run_remaining();
  snap->config_dirty = config_store_dirty();

  std::snprintf(snap->panel_status, sizeof(snap->panel_status), "%s",
                s_panel_status);
  snap->panel_image_ready = firmware_image_panel() != nullptr;
  panel_ota_last_note(snap->ota_last_result, sizeof(snap->ota_last_result));
  uint32_t sd_free_kb = 0;
  firmware_image_sd_info(&snap->sd_present, &snap->sd_fly_images,
                         &snap->sd_panel_images, &sd_free_kb);
  snap->sd_free_mb = sd_free_kb / 1024u;
  panel_update_get(&snap->panel_update_active, &snap->panel_update_error,
                   &snap->panel_update_progress, snap->panel_update_stage,
                   sizeof(snap->panel_update_stage),
                   snap->panel_update_result,
                   sizeof(snap->panel_update_result));
  snap->display_timeout_s = s_display_timeout_s;
  snap->boot_count = wd->boot_count;
  snap->last_watchpoint = wd->last_watchpoint;
  std::snprintf(snap->firmware_version, sizeof(snap->firmware_version),
                "%s+%lu", SS_FW_VERSION, (unsigned long)SS_BUILD_ID);
  app_log_dump(snap->log_text, sizeof(snap->log_text));
}

/* Snapshot task: runs at FreeRTOS priority 1 (below the LVGL input reader
 * which typically runs at priority 2).  It builds the UI snapshot every 500 ms
 * and calls ui_update().  By keeping the SPIFFS read + node iteration off
 * the main loop / touch path, the GT911 I2C bus is no longer starved and
 * touch latency drops from seconds to milliseconds.
 *
 * The snapshot itself lives in s_snapshot, not on this stack.  LVGL is built
 * with LV_USE_OS = LV_OS_NONE, so widget updates and lv_task_handler() are
 * serialized through s_lvgl_mux. */
static void snapshot_task(void *arg) {
  (void)arg;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(500));
    build_snapshot(s_snapshot);
    xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
    ui_update(s_snapshot);
    xSemaphoreGive(s_lvgl_mux);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(100);

  app_log_init(APP_LOG_DEFAULT_BYTES);
  /* The 19 KiB snapshot does not need internal DMA RAM; PSRAM keeps the
   * internal heap free for lwIP and the WiFi driver. */
  s_snapshot = (ui_snapshot_t *)heap_caps_malloc(
      sizeof(ui_snapshot_t), MALLOC_CAP_SPIRAM);
  if (s_snapshot == nullptr) {
    s_snapshot = (ui_snapshot_t *)heap_caps_malloc(
        sizeof(ui_snapshot_t), MALLOC_CAP_INTERNAL);
  }
  if (s_snapshot == nullptr)
    SS_LOGE("boot", "snapshot allocation failed");
  s_can_scratch = (ss_can_id_entry_t *)heap_caps_malloc(
      sizeof(ss_can_id_entry_t) * SS_CAN_MONITOR_MAX_IDS, MALLOC_CAP_SPIRAM);
  if (s_can_scratch == nullptr) {
    s_can_scratch = (ss_can_id_entry_t *)heap_caps_malloc(
        sizeof(ss_can_id_entry_t) * SS_CAN_MONITOR_MAX_IDS,
        MALLOC_CAP_INTERNAL);
  }
  if (s_can_scratch == nullptr)
    SS_LOGE("boot", "CAN scratch allocation failed");
  SS_LOGI("boot", "esp32gui %s starting (no WiFi/secrets)", SS_FW_VERSION);
  app_watchdog_init();
  app_watchdog_set_hold_callback(on_safe_hold);
  WATCH(1);

  config_store_init();

  /* CH422G first: it owns touch reset, panel reset, backlight, USB_SEL and
   * the SD chip-select used by the image scan. */
  if (board_ws7_expander_init() != ESP_OK) {
    SS_LOGE("boot", "CH422G expander init failed");
  }
  /* Keep the CH9102 console: USB_SEL low means native USB on 19/20. CAN start
   * raises it only when the transport actually starts. */
  board_ws7_set_usb_mode(true);
  board_ws7_backlight(false);

  firmware_image_init();
  animation_store_init();
  commission_init();
  show_player_init();
  upgrade_manager_init();
  net_manager_init();
  if (s_ui_prefs.begin("ssui", false)) {
    s_display_timeout_s = s_ui_prefs.getUShort("timeout", 60);
    s_ui_prefs.end();
  }
  can_monitor_start();

  /* Start CAN before LVGL builds the widget tree. The persistent RX task
   * needs a 4 KiB stack, and internal heap is fragmented after ui_init(). */
  action_can_start();
  app_watchdog_set_can_expected(!can_transport_is_mock());

  WATCH(2);
  board_ws7_panel_reset();
  const bool touch_ok = (board_ws7_touch_init() == ESP_OK);
  SS_LOGI("boot", "GT911 touch: %s", touch_ok ? "ready" : "not found");

  lv_init();
  lv_tick_set_cb(lv_tick_cb);
  s_display = board_ws7_display_init(BOARD_WS7_ROTATION,
                                     reinterpret_cast<uint32_t *>(s_draw_buf),
                                     sizeof(s_draw_buf));
  if (s_display == nullptr) {
    SS_LOGE("boot", "RGB panel init failed");
  } else {
    if (touch_ok) {
      lv_indev_t *indev = lv_indev_create();
      lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
      lv_indev_set_read_cb(indev, panel_touch_read_cb);
      lv_indev_set_display(indev, s_display);
    }
  }

  ui_actions_t actions;
  std::memset(&actions, 0, sizeof(actions));
  actions.node_select = action_node_select;
  actions.motor_action = action_motor;
  actions.assign_position = action_assign_position;
  actions.unassign_position = action_unassign_position;
  actions.grid_select = action_grid_select;
  actions.config_grid = action_config_grid;
  actions.config_test = action_config_test;
  actions.config_drum = action_config_drum;
  actions.config_save = action_config_save;
  actions.config_reset = action_config_reset;
  actions.config_clear_map = action_config_clear_map;
  actions.test_run_start = action_test_start;
  actions.test_run_stop = action_test_stop;
  actions.display_timeout_cycle = action_display_timeout_cycle;
  actions.display_timeout_set = action_display_timeout_set;
  actions.panel_update_dismiss = panel_update_clear;
  actions.log_clear = action_log_clear;
  actions.can_start = action_can_start;
  actions.can_stop = action_can_stop;
  actions.can_clear = action_can_clear;
  actions.animation_refresh = action_animation_refresh;
  actions.animation_select = action_animation_select;
  actions.animation_add = action_animation_add;
  actions.animation_remove = action_animation_remove;
  actions.animation_load = action_animation_load;
  actions.animation_pause = action_animation_pause;
  actions.animation_stop = action_animation_stop;
  actions.animation_stop_immediate = action_animation_stop_immediate;
  actions.animation_cycle = action_animation_cycle;
  actions.version_query_all = action_version_query_all;
  actions.upgrade_selected = action_upgrade_selected;
  actions.upgrade_all_outdated = action_upgrade_all_outdated;
  actions.upgrade_stop = action_upgrade_stop;
  actions.panel_update = action_panel_update;
  actions.wifi_setup = action_wifi_setup;
  actions.wifi_ap = action_wifi_ap;
  actions.wifi_new_ap_key = action_wifi_new_ap_key;
  actions.wifi_set_ap_key = action_wifi_set_ap_key;
  actions.wifi_off = action_wifi_off;
  actions.wifi_retry = action_wifi_retry;
  actions.wifi_forget = action_wifi_forget;
  actions.wifi_scan = action_wifi_scan;
  actions.service_toggle = action_service_toggle;
  actions.github_check = action_github_check;
  actions.github_install = action_github_install;
  actions.wifi_connect = action_wifi_connect;
  actions.wifi_set_admin = action_wifi_set_admin;
#ifdef SS_CAN_MOCK
  actions.mock_inject = action_mock_inject;
#endif
  ui_init(&actions);

  if (s_display != nullptr) {
    lv_refr_now(s_display);
    board_ws7_backlight(true);
    s_display_on = true;
    s_display_last_ms = millis();
  }

  panel_ota_boot_check(s_display != nullptr, can_transport_running());
  panel_console_begin();
  WATCH(3);
  SS_LOGI("boot", "ready: %s transport, %d position capacity",
          can_transport_is_mock() ? "mock" : "TWAI",
          config_store_capacity());

  /* Start the snapshot task: keeps SPIFFS reads + node iteration off the
   * main loop / touch path so the GT911 I2C bus is never starved.  The
   * stack only holds build_snapshot()'s locals; the snapshot is static. */
  s_lvgl_mux = xSemaphoreCreateMutex();
  if (s_lvgl_mux == nullptr || s_snapshot == nullptr ||
      xTaskCreate(snapshot_task, "snapshot", 4096, nullptr, 1, nullptr) !=
          pdPASS) {
    SS_LOGE("boot", "snapshot task not started");
  }
}

void loop() {
  panel_console_poll();
  if (s_lvgl_mux != nullptr) xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
  lv_task_handler();
  if (s_lvgl_mux != nullptr) xSemaphoreGive(s_lvgl_mux);
  commission_poll();
  upgrade_manager_poll();
  animation_store_poll();
  app_watchdog_poll();
  display_power_poll();
  app_watchdog_kick(SS_WATCH_ALL);

  delay(5);
}
