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
#include <string>
#include <vector>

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
#include "panel_core.h"
#include "pattern_core/pattern_core.h"
#include "net_manager.h"
#include <esp_heap_caps.h>
#include "katapult_client.h"
#include "lang.h"
#include "panel_console.h"
#include "panel_ota.h"
#include "panel_update.h"
#include "show_player.h"
#include "playlist.h"
#include "span_store.h"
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
SemaphoreHandle_t s_snapshot_mux = nullptr;
SemaphoreHandle_t s_cfg_mux = nullptr;
uint32_t s_test_run_started_ms = 0;

#if defined(SS_BENCH_CONSOLE)
/* Bench timing: serial `press` -> UI action -> first completed display flush. */
bool s_press_pending = false;
char s_press_name[48] = "";
uint32_t s_press_ts = 0;
bool s_ui_refresh_now = false;
bool s_render_pending = false;
char s_render_label[16] = "";
uint32_t s_render_ts = 0;
uint32_t s_render_flush_before = 0;
bool s_action_active = false;
uint32_t s_action_ts = 0;
pc_touch_sim_t s_touch_sim;
#else
bool s_ui_refresh_now = false;
#endif

Preferences s_ui_prefs;
const uint16_t kDisplayTimeouts[] = {0, 30, 60, 300, 3600};
uint16_t s_display_timeout_s = 60;
bool s_display_rot180 = false;
uint32_t s_display_last_ms = 0;
bool s_display_on = true;
bool s_display_wake_lock = false;
int s_selected_animation = 0;
char s_animation_restore[UI_ANIM_NAME_LEN];
bool s_animation_restore_pending = false;
bool s_show_cycle_on = false;
bool s_home_required = false;
char s_home_required_text[72] = "";
char s_animation_status[64] = "";
char s_panel_status[64] = "";
ss_can_id_entry_t *s_can_scratch = nullptr;
bool s_cfg_save_pending = false;
uint32_t s_cfg_save_due_ms = 0;
char s_pose_status[64] = "";
int s_pose_selected = 0;

#if defined(SS_BENCH_CONSOLE)
void mark_render_start(const char *label) {
  s_render_pending = true;
  std::snprintf(s_render_label, sizeof(s_render_label), "%s",
                label ? label : "ui");
  s_render_ts = millis();
  s_render_flush_before = board_ws7_flush_count();
}

void action_screen_changed(int index) {
  if (s_action_active) {
    SS_LOGI("bench", "screen %d built +%lu ms", index,
            (unsigned long)(millis() - s_action_ts));
  } else {
    SS_LOGI("bench", "screen %d built t=%lu", index,
            (unsigned long)millis());
  }
  mark_render_start("screen");
}
#else
inline void mark_render_start(const char *) {}
inline void action_screen_changed(int) {}
#endif

/* Do not write SPIFFS from a touch event: the erase/rename can block the
 * LVGL loop long enough to leave a button pressed and make the screen feel
 * frozen.  Coalesce a burst of assignments into one save after a pause. */
void schedule_config_save(void) {
  s_cfg_save_pending = true;
  s_cfg_save_due_ms = millis() + 1500u;
}

static uint32_t lv_tick_cb(void) { return (uint32_t)millis(); }

void can_rx_callback(const ss_can_frame_t *frame, void *ctx) {
  (void)ctx;
  app_watchdog_note_can_rx();
  katapult_on_frame(frame);
  can_monitor_push(frame);
  commission_on_frame(frame, nullptr);
}

void on_precaution_hold(const char *reason) {
  SS_LOGE("main", "precaution hold: %s", reason != nullptr ? reason : "?");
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

void action_forget_board(int board_id) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool ok = config_store_remove_board(board_id);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (!ok) {
    SS_LOGW("config", "board %d is not in the paired list", board_id);
    return;
  }
  commission_reload_config();
  schedule_config_save();
  s_ui_refresh_now = true;
  SS_LOGI("config", "board %d removed from paired list", board_id);
}

void action_motor(int action, int axis) {
  ss_node_t node;
  if (selected_node(&node) == nullptr || node.board_id < 0) {
    SS_LOGW("motor", "no assigned board selected");
    return;
  }
  const ss_config_t *cfg = config_store_get();
  /* Long enough to cover the full stroke while the finger is held.  The
   * release sends STOP, so this cap only bounds a lost STOP. */
  uint16_t distance = 2000;
  uint16_t speed = cfg->jog_speed_mm_s;
  switch (action) {
    case 0: {
      /* Global one-way span L sets the search cap: the doubled drive can
       * need a full 2L/C loop, plus margin.  The show top margin is NOT the
       * homing backoff; keep the node's default backoff so the stop stays
       * outside the 30–40 mm SG calibration window.  The double-home result
       * remains a reference only. */
      const uint16_t span_mm = span_store_span_mm();
      const uint16_t turns_x100 = span_store_get(node.board_id, (uint8_t)axis);
      uint16_t max_turns = 0;
      if (span_mm >= 100 && span_mm <= 4000) {
        uint16_t circ_0p1mm = cfg->drum_circumference_0p1mm;
        const int cap = config_store_capacity();
        for (int p = 0; p < cap; ++p) {
          const ss_position_map_t *pm = &cfg->positions[p];
          if (pm->assigned && pm->axis == axis &&
              std::memcmp(pm->uuid, node.uuid, SS_UUID_LEN) == 0) {
            circ_0p1mm = config_store_drum_circumference((uint8_t)p);
            break;
          }
        }
        if (circ_0p1mm < 200 || circ_0p1mm > 4000) circ_0p1mm = 1257;
        const uint32_t circ_mm = circ_0p1mm / 10u;
        uint32_t turns = (2u * span_mm + circ_mm - 1u) / circ_mm + 2u;
        if (turns > 0xFFFFu) turns = 0xFFFFu;
        max_turns = (uint16_t)turns;
      } else if (turns_x100 != 0) {
        max_turns = (uint16_t)((turns_x100 + 99u) / 100u);
      }
      commission_home(node.uuid, (uint8_t)axis, max_turns, 0);
      return;
    }
    case 1:
      commission_test_motor(node.uuid, (uint8_t)axis, SS_MOTOR_UP, distance,
                            speed);
      return;
    case 2:
      commission_test_motor(node.uuid, (uint8_t)axis, SS_MOTOR_DOWN, distance,
                            speed);
      return;
    case 4:
      commission_measure_span(node.uuid, (uint8_t)axis, 200);
      return;
    case 5: /* Toggle this axis's DIR-pin polarity (Normal <-> Revert). */
    {
      if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
      const bool cur = config_store_axis_inverted((uint8_t)axis);
      const bool ok = config_store_set_axis_inverted((uint8_t)axis, !cur);
      if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
      SS_LOGI("motor", "axis %d DIR polarity -> %s (stored=%d)", axis,
              !cur ? "revert" : "normal", ok);
      if (ok) {
        schedule_config_save();
        /* The polarity is a per-axis wiring fact every board applies; push
         * the new DIRPOL before the axis is homed or moved again. */
        commission_sync_posmaps();
      }
      s_ui_refresh_now = true;
      return;
    }
    case 6: {
      /* Clear this axis's stored turn count (thread exchange,
       * NFR-MAINT-002): the measurement belongs to the thread that came
       * off.  The clear persists, retires the node's RAM count and pushes
       * the no-range geometry — until a new double home the motor has no
       * range (FR-MOT-017) and multi-motor runs are refused. */
      span_store_set(node.board_id, (uint8_t)axis, 0);
      commission_clear_span(node.board_id, (uint8_t)axis);
      commission_send_geometry(node.board_id);
      SS_LOGI("motor", "axis %d turn count cleared (board %d)", axis,
              node.board_id);
      s_ui_refresh_now = true;
      return;
    }
    case 7: {
      /* DISENGAGE: free the axis for hand alignment.  STOP first so a jog
       * or home in flight decelerates before the driver loses torque, then
       * de-energise the selected axis only (the board's other axes stay
       * energised), then retire the stored zero exactly as CLEAR (case 6)
       * does: turning the sphere by hand invalidates the stored turn count,
       * so the axis has no range until a new HOME / HOME x2 (FR-MOT-017)
       * and multi-motor runs stay refused until then. */
      commission_test_motor(node.uuid, (uint8_t)axis, SS_MOTOR_STOP, 0, 0);
      commission_disengage_axis(node.uuid, (uint8_t)axis);
      span_store_set(node.board_id, (uint8_t)axis, 0);
      commission_clear_span(node.board_id, (uint8_t)axis);
      commission_send_geometry(node.board_id);
      SS_LOGI("motor", "axis %d disengaged (board %d)", axis, node.board_id);
      s_ui_refresh_now = true;
      return;
    }
    case 10:
      commission_test_motor_all(node.uuid, true, distance, speed);
      return;
    case 11:
      commission_test_motor_all(node.uuid, false, distance, speed);
      return;
    case 12:
      commission_test_motor_all_stop(node.uuid);
      return;
    default:
      commission_test_motor(node.uuid, (uint8_t)axis, SS_MOTOR_STOP, 0, 0);
      return;
  }
}

void action_assign_position(int position, int axis) {
  ss_node_t node;
  if (selected_node(&node) == nullptr || node.board_id < 0) {
    SS_LOGW("motor", "cannot assign: no assigned board selected");
    return;
  }
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool assigned = config_store_assign_position(
      (uint8_t)position, node.uuid, (uint8_t)axis);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (assigned) {
    commission_sync_posmaps();
    commission_send_geometry(node.board_id);
    schedule_config_save();
    s_ui_refresh_now = true;
    SS_LOGI("motor", "position %d <- board %d axis %d", position,
            node.board_id, axis);
  }
}

void action_unassign_position(int position) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  config_store_unassign_position((uint8_t)position);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  commission_sync_posmaps();
  schedule_config_save();
  s_ui_refresh_now = true;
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
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool ok = config_store_set_grid((uint8_t)cols, (uint8_t)rows);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (!ok) SS_LOGW("config", "grid %dx%d rejected", cols, rows);
  commission_sync_posmaps();
}

void action_config_test(int drop_mm, int speed_mm_s, int delay_ms, int serp) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool ok = config_store_set_test_params(
      (uint16_t)drop_mm, (uint16_t)speed_mm_s, (uint16_t)delay_ms, serp != 0);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (!ok) SS_LOGW("config", "test parameters rejected");
}

void action_config_drum(uint16_t circumference_0p1mm) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool ok = config_store_set_drum_circumference(circumference_0p1mm);
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (!ok) {
    SS_LOGW("config", "drum circumference %u rejected",
            (unsigned)circumference_0p1mm);
    return;
  }
  /* Re-send POSMAP + DRUM so the nodes pick up the new calibration. */
  commission_sync_posmaps();
  schedule_config_save();
}

void action_config_motion(int field, int value) {
  if (value < 0) return;
  const ss_config_t *cfg = config_store_get();
  bool ok = false;
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  switch (field) {
    case UI_MOTION_DRUM:
      ok = config_store_set_drum_circumference((uint16_t)value);
      break;
    case UI_MOTION_V_MAX:
      ok = config_store_set_motion_limits((uint16_t)value,
                                          cfg->a_max_0p01m_s2,
                                          cfg->max_steps_s);
      break;
    case UI_MOTION_A_MAX:
      ok = config_store_set_motion_limits(cfg->v_max_mm_s, (uint16_t)value,
                                          cfg->max_steps_s);
      break;
    case UI_MOTION_MAX_STEPS:
      ok = config_store_set_motion_limits(cfg->v_max_mm_s,
                                          cfg->a_max_0p01m_s2,
                                          (uint16_t)value);
      break;
    case UI_MOTION_HOME_PRE:
      ok = config_store_set_homing((uint16_t)value, cfg->home_crawl_mm,
                                   cfg->home_crawl_speed_0p1mm_s,
                                   cfg->home_post_down_mm, cfg->home_pos0_mm);
      break;
    case UI_MOTION_HOME_CRAWL:
      ok = config_store_set_homing(cfg->home_pre_down_mm, (uint16_t)value,
                                   cfg->home_crawl_speed_0p1mm_s,
                                   cfg->home_post_down_mm, cfg->home_pos0_mm);
      break;
    case UI_MOTION_HOME_CRAWL_SPEED:
      ok = config_store_set_homing(cfg->home_pre_down_mm,
                                   cfg->home_crawl_mm, (uint16_t)value,
                                   cfg->home_post_down_mm, cfg->home_pos0_mm);
      break;
    case UI_MOTION_HOME_POST:
      ok = config_store_set_homing(cfg->home_pre_down_mm,
                                   cfg->home_crawl_mm,
                                   cfg->home_crawl_speed_0p1mm_s,
                                   (uint16_t)value, cfg->home_pos0_mm);
      break;
    case UI_MOTION_HOME_POS0:
      ok = config_store_set_homing(cfg->home_pre_down_mm,
                                   cfg->home_crawl_mm,
                                   cfg->home_crawl_speed_0p1mm_s,
                                   cfg->home_post_down_mm, (uint16_t)value);
      break;
    case UI_MOTION_JOG_MARGIN:
      ok = config_store_set_jog((uint16_t)value, cfg->jog_distance_mm,
                                cfg->jog_speed_mm_s,
                                cfg->move_to_duration_ms);
      break;
    case UI_MOTION_JOG_DIST:
      ok = config_store_set_jog(cfg->jog_margin_mm, (uint16_t)value,
                                cfg->jog_speed_mm_s,
                                cfg->move_to_duration_ms);
      break;
    case UI_MOTION_JOG_SPEED:
      ok = config_store_set_jog(cfg->jog_margin_mm, cfg->jog_distance_mm,
                                (uint16_t)value, cfg->move_to_duration_ms);
      break;
    case UI_MOTION_MOVE_MS:
      ok = config_store_set_jog(cfg->jog_margin_mm, cfg->jog_distance_mm,
                                cfg->jog_speed_mm_s, (uint16_t)value);
      break;
    default:
      break;
  }
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (!ok) {
    SS_LOGW("config", "motion field %d value %d rejected", field, value);
    return;
  }
  commission_sync_posmaps();
  schedule_config_save();
}

void action_config_save(void) {
  commission_poll(); /* flush newly assigned board IDs into the config */
  s_cfg_save_pending = false;
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  const bool saved = config_store_save();
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  if (saved) {
    SS_LOGI("config", "saved to SPIFFS");
  } else {
    SS_LOGE("config", "save failed");
  }
}

void action_config_reset(void) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  config_store_reset_defaults();
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  commission_reload_config();
  commission_select(0);
  commission_sync_posmaps();
}

void action_config_clear_map(void) {
  if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
  config_store_clear_positions();
  if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
  commission_sync_posmaps();
  SS_LOGI("config", "grid mapping cleared (unsaved)");
}

void action_test_start(void) {
  if (commission_test_run_start()) {
    s_test_run_started_ms = millis();
  }
}

void action_test_stop(void) { commission_test_run_stop(); }

/* Read the persisted UI language ("ssui"/"lang"); an absent, unreadable or
 * unknown key is English, which is also lang_core's default. */
lang_t lang_load_persisted(void) {
  if (!s_ui_prefs.begin("ssui", true)) return LANG_EN;
  char name[8] = "";
  s_ui_prefs.getString("lang", name, sizeof(name));
  s_ui_prefs.end();
  return lang_from_name(name);
}

/* Persist the operator's choice; lang-06 calls this from the Settings
 * selector. Nothing else writes the key, so boot never persists. */
void lang_save_persisted(lang_t which) {
  if (!s_ui_prefs.begin("ssui", false)) return;
  s_ui_prefs.putString("lang", lang_name(which));
  s_ui_prefs.end();
}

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

void action_display_rotation_set(int on) {
  s_display_rot180 = on != 0;
  if (s_ui_prefs.begin("ssui", false)) {
    s_ui_prefs.putUChar("rot180", s_display_rot180 ? 1 : 0);
    s_ui_prefs.end();
  }
  board_ws7_set_rotation_180(s_display_rot180);
  SS_LOGI("display", "rotation %s", s_display_rot180 ? "180" : "0");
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

/* lang-06: the Settings LANGUAGE selector persists the operator's choice and
 * switches the active strings.  The UI re-applies the visible screen only
 * (no screen is rebuilt); lang-07 completes the visible-only re-application. */
void action_language_set(lang_t which) {
  lang_save_persisted(which);
  lang_set(which);
  SS_LOGI("ui", "language %s", lang_name(lang_current()));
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
#if defined(SS_BENCH_CONSOLE)
  {
    int sx = 0, sy = 0;
    if (pc_touch_sim_read(&s_touch_sim, millis(), &sx, &sy)) {
      data->state = LV_INDEV_STATE_PRESSED;
      data->point.x = sx;
      data->point.y = sy;
    }
  }
#endif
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
  if (index < 0 || index >= UI_MAX_ANIMATIONS) return;
  if (show_player_playlist_add(index)) {
    SS_LOGI("anim", "playlist add %d", index);
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "queued %d", index);
  } else {
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "cannot queue %d (full or already queued)", index);
  }
}

void action_animation_remove(int index) {
  if (index < 0 || index >= UI_MAX_ANIMATIONS) return;
  if (show_player_playlist_remove(index)) {
    SS_LOGI("anim", "playlist remove %d", index);
    std::snprintf(s_animation_status, sizeof(s_animation_status),
                  "removed %d", index);
  }
}

void action_animation_select(int index) {
  if (index < 0) index = 0;
  if (index >= UI_MAX_ANIMATIONS) index = UI_MAX_ANIMATIONS - 1;
  s_selected_animation = index;
  char name[UI_ANIM_NAME_LEN];
  if (animation_store_get_name(index, name, sizeof(name))) {
    if (s_ui_prefs.begin("ssui", false)) {
      s_ui_prefs.putString("anim", name);
      s_ui_prefs.end();
    }
  }
}

void action_home_warning_dismiss(void) {
  s_home_required = false;
  s_home_required_text[0] = '\0';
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
    /* The show player skips positions that are unassigned or owned by an
     * unknown board; those balls simply stay still.  Report it, do not block
     * the other positions. */
    SS_LOGW("anim", "%lu positions unassigned; those balls stay still",
            (unsigned long)(cs->capacity - cs->assigned_positions));
  }
  if (cs != nullptr && cs->online_boards < cs->assigned_boards) {
    /* Degraded mode is allowed: an offline node simply holds its four
     * balls.  Log it, but do not block the other 116. */
    SS_LOGW("anim", "%lu boards offline; degraded show",
            (unsigned long)(cs->assigned_boards - cs->online_boards));
  }
  /* A motor without a valid top reference must not be driven by a show. */
  {
    const ss_config_t *cfg = config_store_get();
    const int cap = config_store_capacity();
    for (int p = 0; p < cap; ++p) {
      const ss_position_map_t *pm = &cfg->positions[p];
      if (!pm->assigned) continue;
      const int idx = commission_find_node(pm->uuid);
      ss_node_t n;
      const bool node_ok = idx >= 0 && commission_get_node(idx, &n) &&
                           n.board_id >= 0;
      const bool fresh = node_ok && n.health_seen &&
                         (uint32_t)(millis() - n.last_health_ms) <= 3000u;
      if (!fresh || (n.homed_mask & (uint8_t)(1u << pm->axis)) == 0) {
        std::snprintf(s_animation_status, sizeof(s_animation_status),
                      "HOME required: board %d axis %u",
                      node_ok ? n.board_id : -1, (unsigned)pm->axis);
        s_home_required = true;
        std::snprintf(s_home_required_text, sizeof(s_home_required_text),
                      "Board %d axis %u is not homed.\n"
                      "Home it in ALIGN MOTORS.",
                      node_ok ? n.board_id : -1, (unsigned)pm->axis);
        s_ui_refresh_now = true;
        SS_LOGW("anim", "%s; play refused", s_animation_status);
        return;
      }
    }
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
  /* PLAY runs the queue when it is non-empty (todo/20 D3); otherwise it
   * plays the selected animation on its own. */
  if (!show_player_playlist_empty()) {
    if (show_player_start_playlist()) {
      s_home_required = false;
      s_home_required_text[0] = '\0';
      std::snprintf(s_animation_status, sizeof(s_animation_status),
                    "loading playlist (%d)", st.playlist_count);
      SS_LOGI("anim", "playlist start requested (%d items)",
              st.playlist_count);
    } else {
      std::snprintf(s_animation_status, sizeof(s_animation_status),
                    "playlist start refused");
    }
    return;
  }
  if (show_player_start(path, name, s_show_cycle_on)) {
    s_home_required = false;
    s_home_required_text[0] = '\0';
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

void action_motor_power(int enable, int board_id) {
  if (!commission_motor_power(enable != 0, board_id)) {
    SS_LOGW("power", "MOTORS %s refused", enable ? "ON" : "OFF");
  }
}

void action_home_all(int mode) {
  if (!commission_home_all_start((uint8_t)mode)) {
    SS_LOGW("home", "ALL start refused");
  }
}

void action_home_all_stop(void) { commission_home_all_stop(); }

static const char *pose_ascii_name(int index) {
  switch (index) {
    case 0: return "POSE ALL ZERO";
    case 1: return "POSE ALL MID";
    case 2: return "POSE ALL END";
    case 3: return "POSE TILTED PLANE";
    case 4: return "POSE CENTRE PEAK";
    case 5: return "POSE SINE XY";
    default: return "POSE";
  }
}

/* Bake a static pose in the shared pattern core and stream it through the
 * normal show path (todo 43 amendment).  Positions are per-position
 * millimetres of each motor's stored stroke, so ALL MID / ALL END / the
 * plane are relative to the motor's own stroke; a pose that exceeds a
 * stroke is scaled down by the node exactly like any other take. */
void action_pose_run(int index, int transition_ms) {
  if (index < 0 || index > 5) index = 0;
  s_pose_selected = index;
  if (!can_transport_running()) {
    std::snprintf(s_pose_status, sizeof(s_pose_status), "CAN is off");
    s_ui_refresh_now = true;
    return;
  }
  const ss_config_t *cfg = config_store_get();
  const int cap = config_store_capacity();
  for (int p = 0; p < cap; ++p) {
    const ss_position_map_t *pm = &cfg->positions[p];
    if (!pm->assigned) continue;
    const int idx = commission_find_node(pm->uuid);
    ss_node_t n;
    const bool node_ok = idx >= 0 && commission_get_node(idx, &n) &&
                         n.board_id >= 0;
    const bool fresh = node_ok && n.health_seen &&
                       (uint32_t)(millis() - n.last_health_ms) <= 3000u;
    if (!fresh || (n.homed_mask & (uint8_t)(1u << pm->axis)) == 0) {
      std::snprintf(s_pose_status, sizeof(s_pose_status),
                    "HOME required: board %d axis %u",
                    node_ok ? n.board_id : -1, (unsigned)pm->axis);
      s_ui_refresh_now = true;
      return;
    }
    if (span_store_get(n.board_id, pm->axis) == 0) {
      std::snprintf(s_pose_status, sizeof(s_pose_status),
                    "board %d axis %u has no stored range", n.board_id,
                    (unsigned)pm->axis);
      s_ui_refresh_now = true;
      return;
    }
  }
  if (transition_ms < 100) transition_ms = 4000;

  pc::AnimFile f;
  f.version = 1;
  f.cols = cfg->grid_cols;
  f.rows = cfg->grid_rows;
  f.dt_ms = 10;
  f.n = 3;
  f.duration_ms = transition_ms + (int)PC_POSE_GAP_CLOSING_MS;
  f.tier = pc::TIER_ORDINARY;
  f.base_um = 0;
  pc::Layer layer;
  layer.op = pc::OP_POSE;
  layer.pose = index;
  layer.amplitude_um = 200000;   /* 0.20 m peak / sine amplitude */
  layer.sigma_q8 = 512;          /* 2.0 cells */
  f.layers.push_back(layer);

  pc::Trajectory traj = pc::bake(f);
  const int balls = f.cols * f.rows;
  const uint16_t top_01 = (uint16_t)(span_store_margin_mm() * 10u);
  const uint16_t bot_01 = (uint16_t)(span_store_bottom_margin_mm() * 10u);
  uint32_t take_max_um = 0;
  const bool stroke_relative = (index != 4);
  for (int p = 0; p < balls && p < cap; ++p) {
    const ss_position_map_t *pm = &cfg->positions[p];
    uint32_t target = 0;
    const int32_t nominal = traj.frame_count > 0 ? traj.at(0, p) : 0;
    if (pm->assigned) {
      const int idx = commission_find_node(pm->uuid);
      ss_node_t n;
      int32_t stroke_01 = 0;
      if (idx >= 0 && commission_get_node(idx, &n) && n.board_id >= 0) {
        const uint16_t circ = config_store_drum_circumference((uint8_t)p);
        stroke_01 = pc_axis_range_0p1mm(
            span_store_get(n.board_id, pm->axis),
            circ >= 200 && circ <= 4000 ? circ : 1257, top_01, bot_01);
      }
      const int64_t stroke_um = (int64_t)stroke_01 * 100;
      const int64_t v = stroke_relative && stroke_um > 0
                            ? ((int64_t)nominal * stroke_um) / 2000000
                            : (int64_t)nominal;
      target = v < 0 ? 0u : (v > 2000000 ? 2000000u : (uint32_t)v);
    } else {
      target = nominal < 0 ? 0u
             : (nominal > 2000000 ? 2000000u : (uint32_t)nominal);
    }
    if (pm->assigned && target > take_max_um) take_max_um = target;
    for (int fr = 0; fr < traj.frame_count; ++fr) {
      traj.samples[(size_t)fr * balls + p] = (int32_t)target;
    }
  }

  std::vector<uint8_t> bytes;
  std::string err;
  if (!pc::encode_hbp(f, traj, &bytes, &err)) {
    std::snprintf(s_pose_status, sizeof(s_pose_status), "bake failed: %s",
                  err.c_str());
    s_ui_refresh_now = true;
    return;
  }
  uint8_t *buf = (uint8_t *)heap_caps_malloc(
      bytes.size(), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (buf == nullptr) buf = (uint8_t *)std::malloc(bytes.size());
  if (buf == nullptr) {
    std::snprintf(s_pose_status, sizeof(s_pose_status), "no memory");
    s_ui_refresh_now = true;
    return;
  }
  std::memcpy(buf, bytes.data(), bytes.size());
  commission_sync_posmaps();
  const char *name = pose_ascii_name(index);
  if (!show_player_start_buffer(buf, bytes.size(), name, false, take_max_um)) {
    heap_caps_free(buf);
    std::snprintf(s_pose_status, sizeof(s_pose_status), "pose refused");
    s_ui_refresh_now = true;
    return;
  }
  std::snprintf(s_pose_status, sizeof(s_pose_status),
                "running %s (%d + %u ms)", name, transition_ms,
                PC_POSE_GAP_CLOSING_MS);
  SS_LOGI("pose", "run %s %d ms take_max=%lu", name, transition_ms,
          (unsigned long)take_max_um);
  s_ui_refresh_now = true;
}

void action_pose_stop(void) {
  show_player_stop();
  commission_stop_all();
  std::snprintf(s_pose_status, sizeof(s_pose_status), "stop sent");
  s_ui_refresh_now = true;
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
   * for >150 ms and must not trip the "CAN link silent" precaution hold. */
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

  snap->precaution_hold = wd->precaution_hold;
  snap->show_playing = show_playing;
  snap->show_cycle = (show_active || show_fault) ? show.cycle : s_show_cycle_on;
  snap->playlist_count = show.playlist_count;
  snap->playlist_pos = show.playlist_pos;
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
                  test_run ? "TEST RUN" : (wd->precaution_hold ? "PRECAUTION HOLD" : "IDLE"));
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
  bool paired_recent[PC_MAX_BOARDS] = {};
  static pc_paired_watch_t s_paired_watch[PC_MAX_BOARDS];
  static bool s_paired_watch_ready = false;
  if (!s_paired_watch_ready) {
    for (int i = 0; i < PC_MAX_BOARDS; ++i)
      pc_paired_watch_init(&s_paired_watch[i]);
    s_paired_watch_ready = true;
  }
  snap->home_all_active = commission_home_all_active();
  snap->home_all_axis = commission_home_all_axis();
  snap->home_all_mode = commission_home_all_mode();
  snap->pose_selected = s_pose_selected;
  snap->pose_transition_ms = 4000;
  std::snprintf(snap->pose_status, sizeof(snap->pose_status), "%s",
                s_pose_status);
  for (int i = 0; i < snap->node_count; ++i) {
    ss_node_t n;
    if (!commission_get_node(i, &n)) continue;
    ui_node_t *u = &snap->nodes[i];
    u->used = n.used;
    std::memcpy(u->uuid, n.uuid, sizeof(u->uuid));
    u->board_id = n.board_id;
    const uint32_t seen_age = (uint32_t)(millis() - n.last_seen_ms);
    u->online = seen_age <= 10000u;
    if (n.used && n.board_id >= 0 && n.board_id < PC_MAX_BOARDS &&
        seen_age <= PC_PAIRED_ONLINE_WINDOW_MS) {
      paired_recent[n.board_id] = true;
    }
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
    u->diag_suspect_mask = n.diag_suspect_mask;
    u->ntc_t0_c = n.ntc_t0_c;
    u->ntc_bed_c = n.ntc_bed_c;
    u->health_valid = n.health_valid;
    u->health_seq = n.health_seq;
    u->homed_mask = n.homed_mask;
    u->axis_failed = n.axis_failed;
    u->axis_active = n.axis_active;
    u->disengaged_mask = n.disengaged_mask;
    u->axis_assigned = 0;
    if (n.board_id >= 0) {
      uint8_t pos[4] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                        MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
      if (commission_positions_for_board(n.board_id, pos)) {
        for (int a = 0; a < 4; ++a) {
          if (pos[a] != MC_POS_UNASSIGNED)
            u->axis_assigned |= (uint8_t)(1u << a);
        }
      }
    }
    u->version_seen = n.version_seen;
    std::snprintf(u->sw_version, sizeof(u->sw_version), "%s", n.sw_version);
    u->version_flags = n.version_flags;
    u->current_build = n.current_build;
    u->version_age_ms = n.version_seen
                            ? (uint32_t)(millis() - n.last_version_ms)
                            : 0u;
    u->assigned_positions = n.assigned_positions;
    u->span_seen = n.span_seen;
    u->span_axis = n.span_axis;
    u->span_status = n.span_status;
    u->span_turns_x100 = n.span_turns_x100;
    u->span_age_ms = n.span_seen
                         ? (uint32_t)(millis() - n.last_span_ms)
                         : 0u;
    u->position_seen = n.position_seen;
    u->axis_pos_valid = 0;
    for (int a = 0; a < 4; ++a) {
      u->axis_pos_0p1mm[a] = 0;
      u->axis_span_turns_x100[a] =
          n.board_id >= 0 ? span_store_get(n.board_id, (uint8_t)a) : 0;
    }
    if (n.position_seen) {
      /* The node sends the folded physical position; subtract T for the
       * displayed position p = -T … L_i+B … -T. */
      const int32_t top = (int32_t)span_store_margin_mm() * 10;
      for (int a = 0; a < 4; ++a) {
        if (n.position_folded_0p1mm[a] == MC_POSITION_BITS_UNHOMED) continue;
        u->axis_pos_0p1mm[a] = (int32_t)n.position_folded_0p1mm[a] - top;
        u->axis_pos_valid |= (uint8_t)(1u << a);
      }
    }
  }
  snap->missing_paired_count = 0;
  for (int id = 0; id < PC_MAX_BOARDS; ++id) {
    bool paired = false;
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
      if (cfg->boards[i].board_id == id) {
        paired = true;
        break;
      }
    }
    const bool was_missing = s_paired_watch[id].missing;
    const bool missing = pc_paired_watch_update(
        &s_paired_watch[id], paired, paired_recent[id], millis());
    if (missing && !was_missing)
      SS_LOGW("commission", "paired board %d missing from CAN", id);
    if (missing && snap->missing_paired_count < UI_MAX_NODES)
      snap->missing_paired_ids[snap->missing_paired_count++] = (uint8_t)id;
  }
  upgrade_manager_snapshot(snap);
  net_manager_snapshot(snap);
  snap->selected_node = commission_selected_index();
  int animation_count = 0;
  char animation_status[64] = "no animations";
  animation_store_snapshot(&animation_count, snap->animations,
                           UI_MAX_ANIMATIONS, animation_status,
                           sizeof(animation_status));
  /* Mark the queued animations (todo/20 D3) so the UI flags them. */
  int queued[PANEL_PLAYLIST_MAX];
  const int queued_n = show_player_playlist_items(queued, PANEL_PLAYLIST_MAX);
  for (int i = 0; i < animation_count; ++i)
    snap->animations[i].in_playlist = false;
  for (int i = 0; i < queued_n; ++i) {
    if (queued[i] >= 0 && queued[i] < animation_count)
      snap->animations[queued[i]].in_playlist = true;
  }
  if (s_selected_animation >= animation_count)
    s_selected_animation = animation_count > 0 ? animation_count - 1 : 0;
  snap->animation_count = animation_count;
  snap->home_required = s_home_required;
  std::snprintf(snap->home_required_text, sizeof(snap->home_required_text),
                "%s", s_home_required_text);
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
  for (int a = 0; a < SS_AXES_PER_BOARD &&
              a < PC_MAX_AXES; ++a) {
    snap->axis_dir_inverted[a] = cfg->axis_dir_inverted[a];
  }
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
  snap->v_max_mm_s = cfg->v_max_mm_s;
  snap->a_max_0p01m_s2 = cfg->a_max_0p01m_s2;
  snap->max_steps_s = cfg->max_steps_s;
  snap->home_pre_down_mm = cfg->home_pre_down_mm;
  snap->home_crawl_mm = cfg->home_crawl_mm;
  snap->home_crawl_speed_0p1mm_s = cfg->home_crawl_speed_0p1mm_s;
  snap->home_post_down_mm = cfg->home_post_down_mm;
  snap->home_pos0_mm = cfg->home_pos0_mm;
  snap->jog_margin_mm = cfg->jog_margin_mm;
  snap->jog_distance_mm = cfg->jog_distance_mm;
  snap->jog_speed_mm_s = cfg->jog_speed_mm_s;
  snap->move_to_duration_ms = cfg->move_to_duration_ms;
  {
    bool clamped = false;
    const int32_t l_min = commission_effective_l_min_0p1mm(&clamped);
    snap->effective_l_min_0p1mm = l_min > 0 ? (uint32_t)l_min : 0u;
    snap->effective_l_min_known = l_min > 0;
    snap->effective_l_min_cap_clamped = clamped;
  }
  {
    mc_axis_motion_t m;
    if (mc_derive_axis_motion(cfg->drum_circumference_0p1mm,
                              MC_DEFAULT_MICROSTEPS, cfg->max_steps_s,
                              (int32_t)cfg->v_max_mm_s * 1000,
                              (int32_t)cfg->a_max_0p01m_s2 * 10000,
                              &m) == 0) {
      snap->motion_steps_per_mm_x100 = (uint32_t)(
          ((int64_t)m.steps_per_mm_q16 * 100 + 32768) / 65536);
      snap->motion_v_eff_mm_s = (uint32_t)(m.max_speed_um_s / 1000);
      snap->motion_a_steps_s2 = (uint32_t)m.max_accel_steps_s2;
      snap->motion_stroke_steps = (uint32_t)m.max_stroke_steps;
    } else {
      snap->motion_steps_per_mm_x100 = 0;
      snap->motion_v_eff_mm_s = 0;
      snap->motion_a_steps_s2 = 0;
      snap->motion_stroke_steps = 0;
    }
  }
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
  snap->display_rot180 = s_display_rot180;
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
    if (s_snapshot_mux != nullptr)
      xSemaphoreTake(s_snapshot_mux, portMAX_DELAY);
    build_snapshot(s_snapshot);
    xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
#if defined(SS_BENCH_CONSOLE)
    const uint32_t u0 = millis();
#endif
    ui_update(s_snapshot);
#if defined(SS_BENCH_CONSOLE)
    const uint32_t udt = (uint32_t)(millis() - u0);
#endif
    static bool s_canvases_primed = false;
    if (!s_canvases_primed && millis() >= 2000u) {
      s_canvases_primed = true;
      ui_prime_canvases();
    }
    xSemaphoreGive(s_lvgl_mux);
#if defined(SS_BENCH_CONSOLE)
    if (udt >= 20) SS_LOGI("bench", "ui_update %lu ms", (unsigned long)udt);
#endif
    if (s_snapshot_mux != nullptr) xSemaphoreGive(s_snapshot_mux);
    /* The SPIFFS write blocks for ~0.6 s.  Do it here, not in the main loop,
     * so touch/render keep running on the other core. */
    if (s_cfg_save_pending &&
        (int32_t)(millis() - s_cfg_save_due_ms) >= 0) {
      s_cfg_save_pending = false;
      if (s_cfg_mux != nullptr) xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
      const uint32_t t0 = millis();
      const bool ok = config_store_save();
      if (s_cfg_mux != nullptr) xSemaphoreGive(s_cfg_mux);
      SS_LOGI("cfg", "deferred save %lu ms %s",
              (unsigned long)(millis() - t0), ok ? "ok" : "FAILED");
    }
  }
}

}  // namespace

#if defined(SS_BENCH_CONSOLE)
/* Bench hook: the serial `press <name>` command queues one simulated UI press.
 * The main loop executes it under the LVGL mutex, then logs action and flush
 * timestamps. */
extern "C" void bench_ui_press(const char *name) {
  if (name == nullptr || *name == '\0') return;
  std::snprintf(s_press_name, sizeof(s_press_name), "%s", name);
  s_press_ts = millis();
  s_press_pending = true;
}

/* Bench hook for the serial `touch` command: feeds the same simulated
 * pointer state panel_touch_read_cb samples, never a second UI action path. */
extern "C" void bench_ui_touch_cmd(const pc_touch_cmd_t *cmd) {
  if (cmd == nullptr) return;
  const uint32_t now = millis();
  const bool ok = pc_touch_sim_apply(&s_touch_sim, cmd, now);
  if (cmd->kind == PC_TOUCH_CMD_PRESS) {
    SS_LOGI("bench", "touch press x=%d y=%d ms=%lu", cmd->x, cmd->y,
            (unsigned long)cmd->duration_ms);
    mark_render_start("touch");
  } else if (cmd->kind == PC_TOUCH_CMD_RELEASE) {
    SS_LOGI("bench", "touch release ok=%d", ok ? 1 : 0);
    mark_render_start("touch");
  } else if (cmd->kind == PC_TOUCH_CMD_CANCEL) {
    SS_LOGI("bench", "touch cancel ok=%d", ok ? 1 : 0);
    mark_render_start("touch");
  }
  (void)ok;
}

void bench_touch_poll(void) {
  int x = 0, y = 0;
  (void)pc_touch_sim_read(&s_touch_sim, millis(), &x, &y);
  if (pc_touch_sim_take_release(&s_touch_sim)) {
    SS_LOGI("bench", "touch release after duration");
    mark_render_start("touch");
  }
}
#endif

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
  app_watchdog_set_hold_callback(on_precaution_hold);
  WATCH(1);

  config_store_init();
  span_store_init();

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
  /* Language before any screen is built: lang-05 persists the operator's
   * choice under "ssui"/"lang" and an absent key means English. */
  lang_set(lang_load_persisted());
  if (s_ui_prefs.begin("ssui", false)) {
    if (s_ui_prefs.isKey("anim"))
      s_ui_prefs.getString("anim", s_animation_restore,
                          sizeof(s_animation_restore));
    s_ui_prefs.end();
    s_animation_restore_pending = s_animation_restore[0] != '\0';
  }
  commission_init();
  show_player_init();
  upgrade_manager_init();
  net_manager_init();
  if (s_ui_prefs.begin("ssui", false)) {
    const uint16_t stored = s_ui_prefs.getUShort("timeout", 60);
    bool known = false;
    for (uint16_t v : kDisplayTimeouts) {
      if (v == stored) {
        known = true;
        break;
      }
    }
    s_display_timeout_s = known ? stored : 60;
    s_display_rot180 = s_ui_prefs.getUChar("rot180", 0) != 0;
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
    board_ws7_set_rotation_180(s_display_rot180);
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
  actions.forget_board = action_forget_board;
  actions.motor_action = action_motor;
  actions.assign_position = action_assign_position;
  actions.unassign_position = action_unassign_position;
  actions.grid_select = action_grid_select;
  actions.config_grid = action_config_grid;
  actions.config_test = action_config_test;
  actions.config_drum = action_config_drum;
  actions.config_motion = action_config_motion;
  actions.config_save = action_config_save;
  actions.config_reset = action_config_reset;
  actions.config_clear_map = action_config_clear_map;
  actions.test_run_start = action_test_start;
  actions.test_run_stop = action_test_stop;
  actions.display_timeout_cycle = action_display_timeout_cycle;
  actions.display_timeout_set = action_display_timeout_set;
  actions.display_rotation_set = action_display_rotation_set;
  actions.language_set = action_language_set;
  actions.panel_update_dismiss = panel_update_clear;
  actions.screen_changed = action_screen_changed;
  actions.log_clear = action_log_clear;
  actions.can_start = action_can_start;
  actions.can_stop = action_can_stop;
  actions.can_clear = action_can_clear;
  actions.animation_refresh = action_animation_refresh;
  actions.animation_select = action_animation_select;
  actions.animation_add = action_animation_add;
  actions.animation_remove = action_animation_remove;
  actions.animation_load = action_animation_load;
  actions.home_warning_dismiss = action_home_warning_dismiss;
  actions.animation_pause = action_animation_pause;
  actions.animation_stop = action_animation_stop;
  actions.animation_stop_immediate = action_animation_stop_immediate;
  actions.animation_cycle = action_animation_cycle;
  actions.home_all = action_home_all;
  actions.home_all_stop = action_home_all_stop;
  actions.pose_run = action_pose_run;
  actions.pose_stop = action_pose_stop;
  actions.motor_power = action_motor_power;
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
  s_snapshot_mux = xSemaphoreCreateMutex();
  s_cfg_mux = xSemaphoreCreateMutex();
  if (s_lvgl_mux == nullptr || s_snapshot_mux == nullptr ||
      s_cfg_mux == nullptr ||
      s_snapshot == nullptr ||
      xTaskCreatePinnedToCore(snapshot_task, "snapshot", 4096, nullptr, 1,
                              nullptr, 0) != pdPASS) {
    SS_LOGE("boot", "snapshot task not started");
  }
}

void loop() {
  panel_console_poll();

#if defined(SS_BENCH_CONSOLE)
  bench_touch_poll();
  if (s_press_pending) {
    s_press_pending = false;
    s_action_active = true;
    s_action_ts = s_press_ts;
    SS_LOGI("bench", "press %s start +%lu ms", s_press_name,
            (unsigned long)(millis() - s_press_ts));
    if (s_lvgl_mux != nullptr) xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
    const char *anim_arg = nullptr;
    if (std::strncmp(s_press_name, "select ", 7) == 0) {
      anim_arg = s_press_name + 7;
    } else if (std::strncmp(s_press_name, "play ", 5) == 0) {
      anim_arg = s_press_name + 5;
    }
    if (std::strncmp(s_press_name, "span ", 5) == 0) {
      unsigned mm = 0, top = 0, bottom = 0;
      if (std::sscanf(s_press_name + 5, "%u %u %u", &mm, &top, &bottom) >= 1) {
        span_store_set_span_mm((uint16_t)mm);
        if (top) span_store_set_margin_mm((uint16_t)top);
        if (bottom) span_store_set_bottom_margin_mm((uint16_t)bottom);
        commission_send_geometry_all();
        SS_LOGI("bench", "span L=%u mm top=%u mm bottom=%u mm",
                (unsigned)span_store_span_mm(),
                (unsigned)span_store_margin_mm(),
                (unsigned)span_store_bottom_margin_mm());
      }
    } else if (std::strncmp(s_press_name, "drum ", 5) == 0) {
      const unsigned long circ = std::strtoul(s_press_name + 5, nullptr, 10);
      if (circ <= 4000) action_config_drum((uint16_t)circ);
    } else if (anim_arg != nullptr) {
      bool found = false;
      for (int i = 0; i < animation_store_count(); ++i) {
        char name[UI_ANIM_NAME_LEN];
        if (animation_store_get_name(i, name, sizeof(name)) &&
            std::strcmp(name, anim_arg) == 0) {
          action_animation_select(i);
          found = true;
          break;
        }
      }
      if (found && std::strncmp(s_press_name, "play ", 5) == 0) {
        action_animation_load();
      } else if (!found) {
        SS_LOGW("bench", "animation '%s' not found", anim_arg);
      }
    } else if (std::strcmp(s_press_name, "grid") == 0) {
      ui_show_screen(UI_SCREEN_GRID);
    } else if (std::strcmp(s_press_name, "motor") == 0) {
      ui_show_screen(UI_SCREEN_MOTOR);
    } else if (std::strcmp(s_press_name, "setup") == 0) {
      ui_show_screen(UI_SCREEN_SETUP);
    } else if (std::strcmp(s_press_name, "show") == 0) {
      ui_show_screen(UI_SCREEN_SHOW);
    } else if (std::strcmp(s_press_name, "config") == 0) {
      ui_show_screen(UI_SCREEN_CONFIG);
    } else if (std::strcmp(s_press_name, "assign") == 0) {
      action_assign_position(ui_assign_position(), ui_selected_axis());
      s_ui_refresh_now = true;
    } else if (std::strcmp(s_press_name, "unassign") == 0) {
      action_unassign_position(ui_assign_position());
      s_ui_refresh_now = true;
    } else if (std::strcmp(s_press_name, "home") == 0) {
      action_motor(0, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "span") == 0) {
      action_motor(4, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "up") == 0) {
      action_motor(1, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "down") == 0) {
      action_motor(2, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "stop") == 0) {
      action_motor(3, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "disengage") == 0) {
      action_motor(7, ui_selected_axis());
    } else if (std::strcmp(s_press_name, "play") == 0) {
      action_animation_load();
    } else {
      SS_LOGW("bench", "unknown press '%s'", s_press_name);
    }
    if (s_lvgl_mux != nullptr) xSemaphoreGive(s_lvgl_mux);
    SS_LOGI("bench", "press %s action +%lu ms", s_press_name,
            (unsigned long)(millis() - s_press_ts));
  }

#endif
  if (s_ui_refresh_now) {
    s_ui_refresh_now = false;
    if (s_snapshot_mux != nullptr)
      xSemaphoreTake(s_snapshot_mux, portMAX_DELAY);
    build_snapshot(s_snapshot);
    if (s_lvgl_mux != nullptr) xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
#if defined(SS_BENCH_CONSOLE)
    const uint32_t u0 = millis();
#endif
    ui_update(s_snapshot);
#if defined(SS_BENCH_CONSOLE)
    const uint32_t udt = (uint32_t)(millis() - u0);
#endif
    if (s_lvgl_mux != nullptr) xSemaphoreGive(s_lvgl_mux);
#if defined(SS_BENCH_CONSOLE)
    if (udt >= 20) SS_LOGI("bench", "ui_update %lu ms", (unsigned long)udt);
#endif
    if (s_snapshot_mux != nullptr) xSemaphoreGive(s_snapshot_mux);
    mark_render_start("update");
  }

  if (s_lvgl_mux != nullptr) xSemaphoreTake(s_lvgl_mux, portMAX_DELAY);
  board_ws7_frame_reset();
#if defined(SS_BENCH_CONSOLE)
  const uint32_t l0 = millis();
#endif
  lv_task_handler();
#if defined(SS_BENCH_CONSOLE)
  const uint32_t ldt = (uint32_t)(millis() - l0);
  const uint32_t ff = board_ws7_frame_flush_count();
  const uint32_t fm = board_ws7_frame_flush_ms();
  if (s_lvgl_mux != nullptr) xSemaphoreGive(s_lvgl_mux);
  if (s_render_pending || ldt >= 20) {
    SS_LOGI("bench", "lv_task %lu ms%s flush %lu/%lu ms", (unsigned long)ldt,
            s_render_pending ? " (render pending)" : "", (unsigned long)ff,
            (unsigned long)fm);
  }

  if (s_render_pending &&
      board_ws7_flush_count() != s_render_flush_before) {
    const uint32_t dt = millis() - s_render_ts;
    if (s_action_active) {
      SS_LOGI("bench", "render %s +%lu ms (last flush %lu ms)",
              s_render_label, (unsigned long)dt,
              (unsigned long)board_ws7_last_flush_ms());
      s_action_active = false;
    } else {
      SS_LOGI("bench", "render %s %lu ms (last flush %lu ms)", s_render_label,
              (unsigned long)dt, (unsigned long)board_ws7_last_flush_ms());
    }
    s_render_pending = false;
  }
#else
  if (s_lvgl_mux != nullptr) xSemaphoreGive(s_lvgl_mux);
#endif

  commission_poll();
  {
    int span_board = -1;
    uint8_t span_axis = 0, span_status = 0;
    uint16_t span_turns = 0;
    if (commission_take_span_report(&span_board, &span_axis, &span_status,
                                    &span_turns)) {
      if (span_status == 0 && span_board >= 0) {
        span_store_set(span_board, span_axis, span_turns);
        commission_send_geometry(span_board);
        SS_LOGI("span", "board %d axis %u: %u.%02u turns stored", span_board,
                (unsigned)span_axis, (unsigned)(span_turns / 100u),
                (unsigned)(span_turns % 100u));
        /* Every motor must clear the common animation range plus the bottom
         * margin: L_i >= L_min + B.  Log a short axis once when its span
         * arrives; the animation would otherwise enter its bottom margin. */
        uint8_t posmap[4] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                             MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
        commission_positions_for_board(span_board, posmap);
        uint16_t circ = 0;
        if (span_axis < 4 && posmap[span_axis] != MC_POS_UNASSIGNED) {
          circ = config_store_drum_circumference(posmap[span_axis]);
        }
        if (circ < 200 || circ > 4000) circ = 1257;
        const int32_t usable = span_store_usable_0p1mm(span_turns, circ);
        const int32_t need =
            (int32_t)span_store_span_mm() * 10 +
            (int32_t)span_store_bottom_margin_mm() * 10;
        if (usable < need) {
          SS_LOGW("span",
                  "board %d axis %u L=%ld.%ld mm < L_min+B=%ld.%ld mm",
                  span_board, (unsigned)span_axis,
                  (long)(usable / 10), (long)(usable % 10),
                  (long)(need / 10), (long)(need % 10));
        } else {
          SS_LOGI("span", "board %d axis %u L=%ld.%ld mm >= L_min+B",
                  span_board, (unsigned)span_axis, (long)(usable / 10),
                  (long)(usable % 10));
        }
      } else {
        SS_LOGW("span", "board %d axis %u failed (status %u)", span_board,
                (unsigned)span_axis, (unsigned)span_status);
      }
    }
  }
  upgrade_manager_poll();
  animation_store_poll();
  if (s_animation_restore_pending && animation_store_count() > 0) {
    for (int i = 0; i < animation_store_count(); ++i) {
      char name[UI_ANIM_NAME_LEN];
      if (animation_store_get_name(i, name, sizeof(name)) &&
          std::strcmp(name, s_animation_restore) == 0) {
        s_selected_animation = i;
        break;
      }
    }
    s_animation_restore_pending = false;
  }
  app_watchdog_poll();
  display_power_poll();
  app_watchdog_kick(SS_WATCH_ALL);

  delay(5);
}
