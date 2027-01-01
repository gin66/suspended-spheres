#include "ui.h"
#include "release_gate.h"

#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <lvgl.h>

#include "lang.h"
#include "motion_core.h"
#include "panel_core.h"

#ifdef BOARD_HAS_PSRAM
#include <esp_heap_caps.h>
#endif

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 480;
constexpr int kRailW = 88;
constexpr int kRailX = kWidth - kRailW;
constexpr int kStatusH = 28;
constexpr int kScreenW = kRailX;
constexpr int kScreenH = kHeight - kStatusH;

/* Node state text for the BOARDS rows. IDLE is the normal case and is not
 * printed; MC_STATUS_WAIT_DRIVER means the TMC UART/driver power is missing
 * and the node keeps retrying. */
const char *mc_state_text(uint8_t s) {
  switch (s) {
    case MC_STATUS_HOMING: return lang.state_homing;
    case MC_STATUS_PRIMED: return lang.state_primed;
    case MC_STATUS_PLAYING: return lang.state_playing;
    case MC_STATUS_HOLDING: return lang.state_holding;
    case MC_STATUS_FAULT: return lang.state_fault;
    case MC_STATUS_WAIT_DRIVER: return lang.wait_driver;
    default: return "";
  }
}

/* CAN scope: fixed columns and a paged row pool. A proportional font cannot
 * keep space-padded columns aligned, so each field has its own label x. */
constexpr int kCanRows = 16;
constexpr int kCanRowH = 20;
constexpr int kCanIdX = 8;
constexpr int kCanTypeX = 56;
constexpr int kCanCntX = 104;
constexpr int kCanCntW = 60;
constexpr int kCanDataX = 176;

const lv_color_t C_BG = lv_color_hex(0x0E1116);
const lv_color_t C_RAIL = lv_color_hex(0x0A0D12);
const lv_color_t C_PANEL = lv_color_hex(0x171C24);
const lv_color_t C_PANEL2 = lv_color_hex(0x222A35);
const lv_color_t C_LINE = lv_color_hex(0x303A48);
const lv_color_t C_TEXT = lv_color_hex(0xE6EDF3);
const lv_color_t C_MUTED = lv_color_hex(0x8B949E);
const lv_color_t C_ACCENT = lv_color_hex(0x3AA0FF);
const lv_color_t C_OK = lv_color_hex(0x2ECC71);
const lv_color_t C_WARN = lv_color_hex(0xF1C40F);
const lv_color_t C_ERR = lv_color_hex(0xE74C3C);
const lv_color_t C_OFF = lv_color_hex(0x2A2F38);

/* set_label_text() invalidates the widget even when the text is identical.
 * The 500 ms snapshot sets dozens of labels; without this guard every refresh
 * repaints most of the visible screen. */
void set_label_text(lv_obj_t *obj, const char *text) {
  if (obj == nullptr || text == nullptr) return;
  const char *old = lv_label_get_text(obj);
  if (old != nullptr && std::strcmp(old, text) == 0) return;
  lv_label_set_text(obj, text);
}

void set_label_text_fmt(lv_obj_t *obj, const char *fmt, ...) {
  if (obj == nullptr || fmt == nullptr) return;
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  set_label_text(obj, buf);
}

/* lv_obj_set_style_* and lv_bar_set_value invalidate even when the value is
 * unchanged. The 500 ms snapshot was repainting the Show screen on every
 * pass, and each of those flushes flashed the whole panel. */
bool local_color_is(lv_obj_t *obj, lv_style_prop_t prop, lv_color_t color,
                    lv_style_selector_t sel) {
  lv_style_value_t cur;
  if (lv_obj_get_local_style_prop(obj, prop, &cur, sel) != LV_STYLE_RES_FOUND)
    return false;
  return lv_color_eq(cur.color, color);
}

void set_bg_color(lv_obj_t *obj, lv_color_t color, lv_style_selector_t sel) {
  if (obj == nullptr || local_color_is(obj, LV_STYLE_BG_COLOR, color, sel))
    return;
  lv_obj_set_style_bg_color(obj, color, sel);
}

void set_border_color(lv_obj_t *obj, lv_color_t color,
                      lv_style_selector_t sel) {
  if (obj == nullptr ||
      local_color_is(obj, LV_STYLE_BORDER_COLOR, color, sel))
    return;
  lv_obj_set_style_border_color(obj, color, sel);
}

void set_text_color(lv_obj_t *obj, lv_color_t color, lv_style_selector_t sel) {
  if (obj == nullptr || local_color_is(obj, LV_STYLE_TEXT_COLOR, color, sel))
    return;
  lv_obj_set_style_text_color(obj, color, sel);
}

void set_bar_value(lv_obj_t *obj, int32_t value, lv_anim_enable_t anim) {
  if (obj == nullptr) return;
  if (anim == LV_ANIM_OFF && lv_bar_get_value(obj) == value) return;
  lv_bar_set_value(obj, value, anim);
}

ui_actions_t s_actions;
ui_snapshot_t *s_snap = nullptr;
lv_obj_t *s_screens[UI_SCREEN_COUNT];
lv_obj_t *s_nav;
lv_obj_t *s_nav_labels[4];
int s_nav_section = -1;
lv_obj_t *s_link_label;
int s_screen = UI_SCREEN_SHOW;
int s_selected_axis = 0;
int s_assign_position = 0;
uint32_t s_log_hash = 0;
uint32_t s_log_last_ms = 0;

/* Show screen */
lv_obj_t *s_show_pattern;
lv_obj_t *s_show_state;
lv_obj_t *s_show_elapsed;
lv_obj_t *s_show_bus;
lv_obj_t *s_show_discovered;
lv_obj_t *s_show_assigned_boards;
lv_obj_t *s_show_online;
lv_obj_t *s_show_positions;
lv_obj_t *s_show_unassigned;
lv_obj_t *s_show_testrun;
lv_obj_t *s_show_thermal;
lv_obj_t *s_show_hold;
lv_obj_t *s_show_run_btn;
lv_obj_t *s_show_list;
lv_obj_t *s_show_anim_summary;
lv_obj_t *s_show_library_summary;
lv_obj_t *s_show_library_list;
lv_obj_t *s_show_lang_lbl;
lv_obj_t *s_show_lang_btn[LANG_COUNT];
lv_obj_t *s_show_progress;
lv_obj_t *s_show_play;
lv_obj_t *s_show_pause;
lv_obj_t *s_show_stop;
lv_obj_t *s_show_cycle;
lv_obj_t *s_show_transport;
lv_obj_t *s_show_range;
lv_obj_t *s_show_playlist_panel;
lv_obj_t *s_show_library_panel;
lv_obj_t *s_show_big_stop;
lv_obj_t *s_show_status;
uint32_t s_show_list_hash = 0;
uint32_t s_playlist_source_hash = 0;
lv_obj_t *s_update_overlay;
lv_obj_t *s_update_title;
lv_obj_t *s_update_stage;
lv_obj_t *s_update_result;
lv_obj_t *s_update_bar;
lv_obj_t *s_update_dismiss;
bool s_playlist_flags[UI_MAX_ANIMATIONS];

/* Prominent block for PLAY without a homed motor. */
lv_obj_t *s_home_overlay;
lv_obj_t *s_home_msg;

/* Animations screen */
/* Grid screen.  The cells are a read-only layout view; position selection
 * belongs on the Align Motors screen. */
lv_obj_t *s_grid_summary;
lv_obj_t *s_grid_canvas;
lv_draw_buf_t *s_grid_draw_buf;
uint32_t s_grid_canvas_hash;
lv_color_t s_grid_canvas_bg[UI_MAX_POSITIONS];
bool s_grid_canvas_assigned[UI_MAX_POSITIONS];
bool s_grid_canvas_valid[UI_MAX_POSITIONS];
int s_grid_canvas_cols = 0;
int s_grid_canvas_rows = 0;
lv_obj_t *s_grid_cells[UI_MAX_POSITIONS];
lv_color_t s_grid_cell_bg[UI_MAX_POSITIONS];
bool s_grid_cell_bg_valid[UI_MAX_POSITIONS];
int s_grid_cols = 0;
int s_grid_rows = 0;

/* Nodes screen */
lv_obj_t *s_nodes_list;
lv_obj_t *s_nodes_summary;
uint32_t s_nodes_shown_hash = 0;

/* Motor screen */
lv_obj_t *s_motor_node;
lv_obj_t *s_motor_flash;
lv_obj_t *s_motor_axis_btn[4];
lv_obj_t *s_motor_dir_btn[4];  /* [axis]: DIR-pin polarity toggle; the label
                                * is the confirmed state (NORMAL / REVERT) */
lv_obj_t *s_motor_pos[4];   /* position from the endstop, mm */
lv_obj_t *s_motor_span[4];  /* stored end-to-end span, turns */
lv_obj_t *s_motor_result;
lv_obj_t *s_motor_assign_pos;
lv_obj_t *s_motor_grid;
lv_obj_t *s_motor_canvas;
lv_draw_buf_t *s_motor_draw_buf;
uint32_t s_motor_canvas_hash;
lv_color_t s_motor_canvas_bg[UI_MAX_POSITIONS];
bool s_motor_canvas_assigned[UI_MAX_POSITIONS];
bool s_motor_canvas_valid[UI_MAX_POSITIONS];
int s_motor_canvas_selected = -1;
int s_motor_canvas_cols = 0;
int s_motor_canvas_rows = 0;
lv_obj_t *s_motor_cells[UI_MAX_POSITIONS];
lv_color_t s_motor_cell_bg[UI_MAX_POSITIONS];
bool s_motor_cell_bg_valid[UI_MAX_POSITIONS];
int s_motor_cell_border[UI_MAX_POSITIONS];
int s_motor_cols = 0;
int s_motor_rows = 0;
lv_color_t s_motor_axis_bg[4];
int s_motor_axis_border[4];
bool s_motor_axis_valid[4];
lv_color_t s_motor_dir_bg[4];
bool s_motor_dir_valid[4] = {};

/* Press-and-hold jog.  The press starts one long finite move; release sends
 * STOP, so the move runs while the finger stays down. */
int s_jog_dir = 0;
int s_jog_axis = 0;
int s_jog_all_dir = 0;

/* Numeric entry keypad modal (todo 66). */
lv_obj_t *s_num_modal;
lv_obj_t *s_num_title;
lv_obj_t *s_num_status;
lv_obj_t *s_num_ta;
lv_obj_t *s_num_kb;
pc_num_field_t s_num_field = PC_NUM_DRUM;

/* POSE screen (todo 43 amendment). */
lv_obj_t *s_pose_list;
lv_obj_t *s_pose_row_btn[6];
lv_obj_t *s_pose_val;
lv_obj_t *s_pose_status;
lv_obj_t *s_pose_run_btn;
lv_obj_t *s_pose_stop_btn;
uint32_t s_pose_shown_hash = 0;
int s_pose_selected = 0;
uint16_t s_pose_transition_ms = 4000;

/* Config screen */
lv_obj_t *s_cfg_cols;
lv_obj_t *s_cfg_rows;
lv_obj_t *s_cfg_drop;
lv_obj_t *s_cfg_speed;
lv_obj_t *s_cfg_delay;
lv_obj_t *s_cfg_drum;
lv_obj_t *s_cfg_serp;
lv_obj_t *s_cfg_status;

/* Motion config screen */
lv_obj_t *s_motion_val[UI_MOTION_FIELD_COUNT];
lv_obj_t *s_motion_derived[4];

/* Log screen */
lv_obj_t *s_log_text;
lv_obj_t *s_log_status;

/* CAN scope screen */
lv_obj_t *s_can_summary;
lv_obj_t *s_can_bus;
lv_obj_t *s_can_empty;
lv_obj_t *s_can_row_id[kCanRows];
lv_obj_t *s_can_row_type[kCanRows];
lv_obj_t *s_can_row_cnt[kCanRows];
lv_obj_t *s_can_row_data[kCanRows];
int s_can_first = 0;
uint32_t s_can_shown_hash = 0;
uint32_t s_can_last_ms = 0;

/* Upgrade screen */
lv_obj_t *s_upgrade_tiles;
lv_obj_t *s_upgrade_summary;
lv_obj_t *s_upgrade_status;
lv_obj_t *s_upgrade_progress;
lv_obj_t *s_upgrade_stop;
lv_obj_t *s_upgrade_selected;

/* Board overview / HOME ALL */
lv_obj_t *s_home_tiles;
lv_obj_t *s_home_status;
lv_obj_t *s_home_summary;
lv_obj_t *s_home_start;
lv_obj_t *s_home_start_x2;
lv_obj_t *s_home_stop;
uint32_t s_home_shown_hash = 0;
int s_home_selected = -1;  /* tile index for a single-board power command */
lv_obj_t *s_upg_github_check;
lv_obj_t *s_upg_github_install;
lv_obj_t *s_upg_github_status;
uint32_t s_upgrade_shown_hash = 0;

/* Settings screen */
lv_obj_t *s_set_wifi;
lv_obj_t *s_set_ip;
lv_obj_t *s_set_can;
lv_obj_t *s_set_firmware;
lv_obj_t *s_set_boot;
lv_obj_t *s_set_uptime;
lv_obj_t *s_set_capacity;
lv_obj_t *s_set_ota;
lv_obj_t *s_upg_panel_status;
lv_obj_t *s_upg_panel_update;
lv_obj_t *s_set_boards;
lv_obj_t *s_set_positions;
lv_obj_t *s_set_node_image;
lv_obj_t *s_set_sd;
lv_obj_t *s_disp_btn[5];
lv_obj_t *s_rot_btn[2];
lv_obj_t *s_lang_lbl;
lv_obj_t *s_lang_btn[LANG_COUNT];

/* lang-07: the labels whose text came from the language table, recorded at
 * creation (make_label/make_button).  Only table-text labels are recorded;
 * dynamic text (numbers, IDs, names, SSIDs, symbols) is never recorded, so a
 * switch re-applies static labels and nothing else.  Each record remembers
 * the top-level widget it was created under (a screen, an overlay, the rail,
 * the status strip), so the visible-only pass can skip everything hidden.
 * The array is filled during the initial ui_init() build and never grows. */
struct LangRecord {
  lv_obj_t *label; /* the label widget whose text to re-apply */
  lv_obj_t *root;  /* the top-level widget it belongs to */
  const char *text;/* creation-time text (kept for reference only) */
  int pair_idx;    /* lang_pairs[] index resolved at build time, -1 if the
                    * text is not a table string (dynamic numbers/names).  The
                    * switch re-applies by pair + lang_current(), so repeated
                    * switches toggle both ways instead of resolving "the other"
                    * relative to the frozen creation-time text. */
};
LangRecord s_lang_recs[512];
int s_lang_rec_count = 0;
bool s_lang_rec_active = false;  /* true while the initial build runs */

lv_obj_t *lang_root_of(lv_obj_t *obj) {
  lv_obj_t *root = obj;
  while (root != nullptr && lv_obj_get_parent(root) != nullptr)
    root = lv_obj_get_parent(root);
  return root;
}

void lang_rec(lv_obj_t *label, const char *text) {
  if (!s_lang_rec_active) return;
  if (label == nullptr || text == nullptr) return;
  if (s_lang_rec_count >= (int)(sizeof(s_lang_recs) / sizeof(s_lang_recs[0])))
    return;
  s_lang_recs[s_lang_rec_count].label = label;
  s_lang_recs[s_lang_rec_count].root = lang_root_of(label);
  s_lang_recs[s_lang_rec_count].text = text;
  /* Resolve the table pair once, at build time. */
  s_lang_recs[s_lang_rec_count].pair_idx = lang_pair_index(text);
  ++s_lang_rec_count;
}
lv_obj_t *s_wifi_list;
lv_obj_t *s_wifi_list_panel;
lv_obj_t *s_wifi_list_title;
lv_obj_t *s_wifi_qr_card;
lv_obj_t *s_wifi_qr;
lv_obj_t *s_wifi_url_qr;
uint32_t s_wifi_qr_hash = 0;
uint32_t s_wifi_url_qr_hash = 0;
lv_obj_t *s_wifi_status;
lv_obj_t *s_wifi_selected;
lv_obj_t *s_wifi_connect_hint;
lv_obj_t *s_wifi_pass;
lv_obj_t *s_wifi_modal;
lv_obj_t *s_wifi_modal_ta;
lv_obj_t *s_wifi_modal_title;
lv_obj_t *s_wifi_modal_kb;
lv_obj_t *s_wifi_modal_show_btn;
bool s_wifi_modal_show = false;
int s_wifi_modal_target = 0;
bool s_wifi_upper = false;
bool s_wifi_symbols = false;
bool s_wifi_sta_seeded = false;
lv_obj_t *s_wifi_scan_btn;
lv_obj_t *s_wifi_reason;
lv_obj_t *s_wifi_mode_off;
lv_obj_t *s_wifi_mode_connect;
lv_obj_t *s_wifi_mode_ap;
lv_obj_t *s_wifi_service;
lv_obj_t *s_wifi_forget;
lv_obj_t *s_wifi_admin_btn;
lv_obj_t *s_wifi_ap_info;
lv_obj_t *s_wifi_connect;
lv_obj_t *s_wifi_connect_panel;
lv_obj_t *s_wifi_ap_panel;
lv_obj_t *s_wifi_url_qr_card;
lv_obj_t *s_wifi_service_panel;
lv_obj_t *s_wifi_ap_service;
lv_obj_t *s_wifi_ap_forget;
lv_obj_t *s_wifi_ap_admin;
lv_obj_t *s_wifi_ap_name;
lv_obj_t *s_wifi_ap_reason;
lv_obj_t *s_wifi_ap_key;
lv_obj_t *s_wifi_new_key_btn;
lv_obj_t *s_wifi_set_key_btn;
char s_wifi_admin_buf[65];
char s_wifi_ap_key_buf[64];
int s_wifi_selected_index = -1;
uint32_t s_wifi_shown_hash = 0;
/* Hubs */
lv_obj_t *s_maint_net;
lv_obj_t *s_maint_fw;
lv_obj_t *s_diag_can;
lv_obj_t *s_diag_fly;
lv_obj_t *s_diag_radio;

/* ── helpers ───────────────────────────────────────────────────────────── */

lv_obj_t *make_label(lv_obj_t *parent, const char *text, const lv_font_t *font,
                     lv_color_t color) {
  lv_obj_t *l = lv_label_create(parent);
  set_label_text(l, text != nullptr ? text : "");
  lv_obj_set_style_text_font(l, font, 0);
  set_text_color(l, color, 0);
  lv_obj_clear_flag(l, LV_OBJ_FLAG_CLICKABLE);
  /* lang-07: record table-built labels for the visible-only re-application.
   * lang_other() decides at switch time whether the text is a table string. */
  lang_rec(l, text);
  return l;
}

lv_obj_t *make_panel(lv_obj_t *parent, int x, int y, int w, int h) {
  lv_obj_t *p = lv_obj_create(parent);
  lv_obj_remove_style_all(p);
  lv_obj_set_pos(p, x, y);
  lv_obj_set_size(p, w, h);
  set_bg_color(p, C_PANEL, 0);
  lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(p, 8, 0);
  lv_obj_set_style_border_width(p, 1, 0);
  set_border_color(p, C_LINE, 0);
  lv_obj_set_style_pad_all(p, 12, 0);
  lv_obj_clear_flag(p, LV_OBJ_FLAG_SCROLLABLE);
  return p;
}

lv_obj_t *make_button(lv_obj_t *parent, const char *text, int w, int h,
                      lv_event_cb_t cb, void *user) {
  lv_obj_t *b = lv_button_create(parent);
  lv_obj_set_size(b, w, h);
  lv_obj_set_style_radius(b, 6, 0);
  set_bg_color(b, C_PANEL2, 0);
  lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
  set_bg_color(b, C_ACCENT, LV_STATE_PRESSED);
  lv_obj_set_style_border_width(b, 1, 0);
  set_border_color(b, C_LINE, 0);
  lv_obj_set_style_shadow_width(b, 0, 0);
  lv_obj_set_style_pad_all(b, 0, 0);
  set_bg_color(b, C_OFF, LV_STATE_DISABLED);
  set_border_color(b, C_LINE, LV_STATE_DISABLED);
  lv_obj_set_style_opa(b, LV_OPA_70, LV_STATE_DISABLED);
  lv_obj_t *l = lv_label_create(b);
  set_label_text(l, text);
  lv_obj_set_style_text_font(l, &lv_font_ss_montserrat_14, 0);
  set_text_color(l, C_TEXT, 0);
  lv_obj_center(l);
  if (cb != nullptr) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, user);
  /* lang-07: record the button label for the visible-only re-application. */
  lang_rec(l, text);
  return b;
}

void center_small_button_label(lv_obj_t *button, int width, int height) {
  lv_obj_t *label = lv_obj_get_child(button, 0);
  if (label == nullptr) return;
  const lv_font_t *font = &lv_font_ss_montserrat_12;
  lv_obj_set_style_text_font(label, font, 0);
  lv_obj_set_width(label, width);
  lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_align(label, LV_ALIGN_TOP_LEFT, 0,
               (height - lv_font_get_line_height(font)) / 2);
}

lv_obj_t *make_kv(lv_obj_t *parent, const char *key, int y) {
  lv_obj_t *k = make_label(parent, key, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(k, 12, y);
  lv_obj_t *v = make_label(parent, "--", &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(v, 116, y - 2);
  return v;
}

void set_hidden(lv_obj_t *obj, bool hidden) {
  if (obj == nullptr) return;
  /* lv_obj_add_flag(HIDDEN) invalidates the object even when the flag is
   * already set.  The snapshot calls this every 500 ms for the large
   * playlist/library panels, so an unconditional call repainted most of the
   * screen. */
  if (lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN) == hidden) return;
  if (hidden) {
    lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
  }
}

void on_tab(lv_event_t *e);

void nav_job(void *arg) {
  ui_show_screen((int)(intptr_t)arg);
}

void on_tab(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  /* The rail tabs live in s_nav, which ui_show_screen() deletes.  Switching
   * screen from inside their event is unsafe, so those stay deferred.  Every
   * other caller (back chevron, hub row) is in the screen content and can
   * switch immediately: that removes the async delay on the way back. */
  bool in_nav = false;
  lv_obj_t *obj = static_cast<lv_obj_t *>(lv_event_get_target(e));
  for (lv_obj_t *p = obj; p != nullptr; p = lv_obj_get_parent(p)) {
    if (p == s_nav) {
      in_nav = true;
      break;
    }
  }
  if (in_nav) {
    lv_async_call(nav_job, (void *)(intptr_t)index);
  } else {
    ui_show_screen(index);
  }
}

/* Every detail screen carries the same back target as its section rail icon.
 * The chevron is the second way home, so a sub-screen is never a dead end. */
/* The chevron is centred in the head panel, whatever its height.  At the
 * content origin a 40 px button overruns the 48 px heads — it sits on the
 * bottom border — and its centre sat below the title's line.  The screen
 * title is centred the same way, so chevron, title and the right-hand
 * header controls share one line; the two-line MOTOR head re-centres the
 * chevron on its title instead (build_motor). */
lv_obj_t *make_back_button(lv_obj_t *head, int target) {
  lv_obj_t *b = make_button(head, LV_SYMBOL_LEFT, 40, 40, on_tab,
                            (void *)(intptr_t)target);
  lv_obj_align(b, LV_ALIGN_LEFT_MID, 0, 0);
  lv_obj_set_style_text_font(lv_obj_get_child(b, 0), &lv_font_ss_montserrat_16, 0);
  return b;
}

void on_node_row(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.node_select != nullptr) s_actions.node_select(index);
  ui_show_screen(UI_SCREEN_MOTOR);
}

void on_forget_board(lv_event_t *e) {
  const int board_id = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.forget_board != nullptr) s_actions.forget_board(board_id);
}

void on_axis(lv_event_t *e) {
  s_selected_axis = (int)(intptr_t)lv_event_get_user_data(e);
  ui_update(s_snap);
}

void on_axis_dir(lv_event_t *e) {
  const int axis = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.motor_action == nullptr || axis < 0 || axis > 3) return;
  /* One toggle: tap flips the DIR-pin polarity (Normal <-> Revert).  The
   * confirmed state comes back in the next snapshot and is shown by the
   * label and the highlight, so the press feedback never stays sticky. */
  s_actions.motor_action(5, axis);
}

void on_motor(lv_event_t *e) {
  const int action = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.motor_action != nullptr) {
    s_actions.motor_action(action, s_selected_axis);
  }
}

void on_jog(lv_event_t *e) {
  const int dir = (int)(intptr_t)lv_event_get_user_data(e);
  const lv_event_code_t code = lv_event_get_code(e);
  if (s_actions.motor_action == nullptr) return;

  if (code == LV_EVENT_PRESSED) {
    /* The action is a long finite move at the configured speed.  It runs
     * while the finger stays down and the release below stops it with the
     * normal deceleration, so it does not stutter by restarting the ramp. */
    s_jog_dir = dir;
    s_jog_axis = s_selected_axis;
    s_actions.motor_action(dir, s_jog_axis);
    return;
  }
  if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
    if (s_jog_dir == dir) {
      s_actions.motor_action(3, s_jog_axis);
      s_jog_dir = 0;
    }
  }
}

void on_jog_all(lv_event_t *e) {
  const int dir = (int)(intptr_t)lv_event_get_user_data(e);
  const lv_event_code_t code = lv_event_get_code(e);
  if (s_actions.motor_action == nullptr) return;
  if (code == LV_EVENT_PRESSED) {
    s_jog_all_dir = dir;
    s_actions.motor_action(dir, s_selected_axis);
    return;
  }
  if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
    if (s_jog_all_dir == dir) {
      s_actions.motor_action(12, s_selected_axis);
      s_jog_all_dir = 0;
    }
  }
}

void on_jog_all_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.motor_action != nullptr)
    s_actions.motor_action(12, s_selected_axis);
  s_jog_all_dir = 0;
}

void on_assign(lv_event_t *e) {
  (void)e;
  if (s_actions.assign_position != nullptr) {
    s_actions.assign_position(s_assign_position, s_selected_axis);
  }
}

void on_unassign(lv_event_t *e) {
  (void)e;
  if (s_actions.unassign_position != nullptr) {
    s_actions.unassign_position(s_assign_position);
  }
}

void on_motor_pos(lv_event_t *e) {
  s_assign_position = (int)(intptr_t)lv_event_get_user_data(e);
  ui_update(s_snap);
}

void on_motor_canvas(lv_event_t *e) {
  if (s_snap == nullptr || s_motor_canvas == nullptr) return;
  lv_indev_t *indev = lv_indev_active();
  if (indev == nullptr) return;
  lv_point_t p;
  lv_indev_get_point(indev, &p);
  lv_area_t area;
  lv_obj_get_coords(s_motor_canvas, &area);
  const int cols = s_snap->grid_cols;
  const int rows = s_snap->grid_rows;
  if (cols < 1 || rows < 1) return;
  const int gap = 3, cw = 36, ch = 26;
  const int gw = cols * cw + (cols - 1) * gap;
  const int x0 = (404 - gw) / 2;
  int relx = p.x - area.x1 - x0;
  int rely = p.y - area.y1;
  if (relx < 0 || rely < 0) return;
  const int c = relx / (cw + gap);
  const int r = rely / (ch + gap);
  if (c >= cols || r >= rows) return;
  relx -= c * (cw + gap);
  rely -= r * (ch + gap);
  if (relx >= cw || rely >= ch) return;
  const int pos = r * cols + c;
  if (pos >= cols * rows || pos >= UI_MAX_POSITIONS) return;
  s_assign_position = pos;
  ui_update(s_snap);
}

void on_node_prev(lv_event_t *e) {
  (void)e;
  if (s_actions.node_select != nullptr) {
    s_actions.node_select(s_snap->selected_node - 1);
  }
}

void on_node_next(lv_event_t *e) {
  (void)e;
  if (s_actions.node_select != nullptr) {
    s_actions.node_select(s_snap->selected_node + 1);
  }
}

void on_grid_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) {
    s_actions.config_grid(s_snap->grid_cols - 1, s_snap->grid_rows);
  }
}

void on_grid_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) {
    s_actions.config_grid(s_snap->grid_cols + 1, s_snap->grid_rows);
  }
}

void on_rows_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) {
    s_actions.config_grid(s_snap->grid_cols, s_snap->grid_rows - 1);
  }
}

void on_rows_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) {
    s_actions.config_grid(s_snap->grid_cols, s_snap->grid_rows + 1);
  }
}

void on_preset_10x10(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) s_actions.config_grid(10, 10);
}

void on_preset_10x12(lv_event_t *e) {
  (void)e;
  if (s_actions.config_grid != nullptr) s_actions.config_grid(10, 12);
}

void on_drum_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_drum == nullptr) return;
  uint16_t v = s_snap->drum_circumference_0p1mm;
  if (v == 0) v = 1260;   /* start from the 40 mm drum default */
  if (v > 210) s_actions.config_drum((uint16_t)(v - 10));
}

void on_drum_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_drum == nullptr) return;
  uint16_t v = s_snap->drum_circumference_0p1mm;
  if (v == 0) v = 1240;
  if (v < 3990) s_actions.config_drum((uint16_t)(v + 10));
}

void on_drum_preset(lv_event_t *e) {
  const uint16_t circ = (uint16_t)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.config_drum != nullptr) s_actions.config_drum(circ);
}

static int motion_field_value(int field) {
  switch (field) {
    case UI_MOTION_DRUM: return s_snap->drum_circumference_0p1mm;
    case UI_MOTION_V_MAX: return s_snap->v_max_mm_s;
    case UI_MOTION_A_MAX: return s_snap->a_max_0p01m_s2;
    case UI_MOTION_MAX_STEPS: return s_snap->max_steps_s;
    case UI_MOTION_HOME_PRE: return s_snap->home_pre_down_mm;
    case UI_MOTION_HOME_CRAWL: return s_snap->home_crawl_mm;
    case UI_MOTION_HOME_CRAWL_SPEED:
      return s_snap->home_crawl_speed_0p1mm_s;
    case UI_MOTION_HOME_POST: return s_snap->home_post_down_mm;
    case UI_MOTION_HOME_POS0: return s_snap->home_pos0_mm;
    case UI_MOTION_JOG_MARGIN: return s_snap->jog_margin_mm;
    case UI_MOTION_JOG_DIST: return s_snap->jog_distance_mm;
    case UI_MOTION_JOG_SPEED: return s_snap->jog_speed_mm_s;
    case UI_MOTION_MOVE_MS: return s_snap->move_to_duration_ms;
    default: return 0;
  }
}

static void motion_field_step(int field, int *step, int *lo, int *hi) {
  switch (field) {
    case UI_MOTION_DRUM: *step = 10; *lo = 200; *hi = 4000; break;
    case UI_MOTION_V_MAX: *step = 10; *lo = 10; *hi = 1300; break;
    case UI_MOTION_A_MAX: *step = 10; *lo = 10; *hi = 1000; break;
    case UI_MOTION_MAX_STEPS: *step = 1000; *lo = 1000; *hi = 65000; break;
    case UI_MOTION_HOME_PRE: *step = 5; *lo = 0; *hi = 500; break;
    case UI_MOTION_HOME_CRAWL: *step = 1; *lo = 0; *hi = 500; break;
    case UI_MOTION_HOME_CRAWL_SPEED: *step = 1; *lo = 1; *hi = 500; break;
    case UI_MOTION_HOME_POST: *step = 5; *lo = 0; *hi = 500; break;
    case UI_MOTION_HOME_POS0: *step = 5; *lo = 5; *hi = 500; break;
    case UI_MOTION_JOG_MARGIN: *step = 1; *lo = 0; *hi = 100; break;
    case UI_MOTION_JOG_DIST: *step = 5; *lo = 1; *hi = 2000; break;
    case UI_MOTION_JOG_SPEED: *step = 5; *lo = 10; *hi = 1300; break;
    case UI_MOTION_MOVE_MS: *step = 100; *lo = 100; *hi = 60000; break;
    default: *step = 1; *lo = 0; *hi = 0; break;
  }
}

static const char *num_field_label(pc_num_field_t field) {
  switch (field) {
    case PC_NUM_DRUM: return lang.drum_circ_mm;
    case PC_NUM_V_MAX: return lang.v_max;
    case PC_NUM_A_MAX: return lang.a_max;
    case PC_NUM_MAX_STEPS: return lang.max_steps;
    case PC_NUM_HOME_PRE: return lang.pre_down;
    case PC_NUM_HOME_CRAWL: return lang.crawl;
    case PC_NUM_HOME_CRAWL_SPEED: return lang.crawl_speed;
    case PC_NUM_HOME_POST: return lang.post_down;
    case PC_NUM_HOME_POS0: return lang.pos0;
    case PC_NUM_JOG_MARGIN: return lang.jog_margin;
    case PC_NUM_JOG_DIST: return lang.jog_dist;
    case PC_NUM_JOG_SPEED: return lang.jog_speed;
    case PC_NUM_MOVE_MS: return lang.move_ms;
    case PC_NUM_TEST_DROP: return lang.drop_mm;
    case PC_NUM_TEST_SPEED: return lang.speed_mm_s;
    case PC_NUM_TEST_GAP: return lang.gap_ms;
    case PC_NUM_GRID_COLS: return lang.columns;
    case PC_NUM_GRID_ROWS: return lang.rows;
    case PC_NUM_POSE_MS: return lang.pose_transition;
    default: return lang.edit_value;
  }
}

static int num_field_value(pc_num_field_t field) {
  if (s_snap == nullptr) return 0;
  switch (field) {
    case PC_NUM_DRUM:
      return s_snap->drum_circumference_0p1mm
                 ? s_snap->drum_circumference_0p1mm
                 : 1257;
    case PC_NUM_V_MAX: return s_snap->v_max_mm_s;
    case PC_NUM_A_MAX: return s_snap->a_max_0p01m_s2;
    case PC_NUM_MAX_STEPS: return s_snap->max_steps_s;
    case PC_NUM_HOME_PRE: return s_snap->home_pre_down_mm;
    case PC_NUM_HOME_CRAWL: return s_snap->home_crawl_mm;
    case PC_NUM_HOME_CRAWL_SPEED: return s_snap->home_crawl_speed_0p1mm_s;
    case PC_NUM_HOME_POST: return s_snap->home_post_down_mm;
    case PC_NUM_HOME_POS0: return s_snap->home_pos0_mm;
    case PC_NUM_JOG_MARGIN: return s_snap->jog_margin_mm;
    case PC_NUM_JOG_DIST: return s_snap->jog_distance_mm;
    case PC_NUM_JOG_SPEED: return s_snap->jog_speed_mm_s;
    case PC_NUM_MOVE_MS: return s_snap->move_to_duration_ms;
    case PC_NUM_TEST_DROP: return s_snap->test_drop_mm;
    case PC_NUM_TEST_SPEED: return s_snap->test_speed_mm_s;
    case PC_NUM_TEST_GAP: return s_snap->test_step_delay_ms;
    case PC_NUM_GRID_COLS: return s_snap->grid_cols;
    case PC_NUM_GRID_ROWS: return s_snap->grid_rows;
    case PC_NUM_POSE_MS: return s_pose_transition_ms;
    default: return 0;
  }
}

static void num_apply(pc_num_field_t field, int value) {
  if ((int)field < UI_MOTION_FIELD_COUNT) {
    if ((int)field == UI_MOTION_DRUM) {
      if (s_actions.config_drum != nullptr)
        s_actions.config_drum((uint16_t)value);
    } else if (s_actions.config_motion != nullptr) {
      s_actions.config_motion((int)field, value);
    }
    return;
  }
  (void)0;
  switch (field) {
    case PC_NUM_TEST_DROP:
      if (s_actions.config_test != nullptr && s_snap != nullptr)
        s_actions.config_test(value, s_snap->test_speed_mm_s,
                              s_snap->test_step_delay_ms,
                              s_snap->test_serpentine);
      break;
    case PC_NUM_TEST_SPEED:
      if (s_actions.config_test != nullptr && s_snap != nullptr)
        s_actions.config_test(s_snap->test_drop_mm, value,
                              s_snap->test_step_delay_ms,
                              s_snap->test_serpentine);
      break;
    case PC_NUM_TEST_GAP:
      if (s_actions.config_test != nullptr && s_snap != nullptr)
        s_actions.config_test(s_snap->test_drop_mm,
                              s_snap->test_speed_mm_s, value,
                              s_snap->test_serpentine);
      break;
    case PC_NUM_GRID_COLS:
      if (s_actions.config_grid != nullptr && s_snap != nullptr)
        s_actions.config_grid(value, s_snap->grid_rows);
      break;
    case PC_NUM_GRID_ROWS:
      if (s_actions.config_grid != nullptr && s_snap != nullptr)
        s_actions.config_grid(s_snap->grid_cols, value);
      break;
    case PC_NUM_POSE_MS:
      s_pose_transition_ms = (uint16_t)value;
      if (s_snap != nullptr) ui_update(s_snap);
      break;
    default:
      break;
  }
}

void num_close_modal(void) {
  if (s_num_modal != nullptr)
    lv_obj_add_flag(s_num_modal, LV_OBJ_FLAG_HIDDEN);
}

void num_open_modal(pc_num_field_t field) {
  if (s_num_modal == nullptr) return;
  s_num_field = field;
  char text[32];
  pc_num_format(field, num_field_value(field), text, sizeof(text));
  lv_textarea_set_text(s_num_ta, text);
  char title[80];
  std::snprintf(title, sizeof(title), "%s: %s", lang.edit_value,
                num_field_label(field));
  set_label_text(s_num_title, title);
  set_label_text(s_num_status, "");
  set_text_color(s_num_ta, C_TEXT, 0);
  lv_obj_clear_flag(s_num_modal, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(s_num_modal);
}

void on_num_value_click(lv_event_t *e) {
  const int field = (int)(intptr_t)lv_event_get_user_data(e);
  if (field < 0 || field >= PC_NUM_FIELD_COUNT) return;
  num_open_modal((pc_num_field_t)field);
}

void make_value_editable(lv_obj_t *label, pc_num_field_t field) {
  if (label == nullptr) return;
  lv_obj_add_flag(label, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(label, on_num_value_click, LV_EVENT_CLICKED,
                      (void *)(intptr_t)field);
}

constexpr int kNumDel = -1;
constexpr int kNumCancel = -2;
constexpr int kNumDone = -3;
constexpr int kNumDot = -4;

void on_num_key(lv_event_t *e) {
  const int code = (int)(intptr_t)lv_event_get_user_data(e);
  if (code == kNumCancel) {
    num_close_modal();
    return;
  }
  if (code == kNumDone) {
    char text[32];
    std::snprintf(text, sizeof(text), "%s", lv_textarea_get_text(s_num_ta));
    int current = num_field_value(s_num_field);
    int value = current;
    if (pc_num_commit(current, s_num_field, text, &value)) {
      num_apply(s_num_field, value);
      num_close_modal();
    } else {
      set_label_text(s_num_status, lang.invalid);
      set_text_color(s_num_status, C_ERR, 0);
      set_text_color(s_num_ta, C_ERR, 0);
    }
    return;
  }
  if (code == kNumDel) {
    lv_textarea_delete_char(s_num_ta);
    return;
  }
  if (code == kNumDot) {
    if (pc_num_field_decimals(s_num_field) <= 0) return;
    const char *cur = lv_textarea_get_text(s_num_ta);
    if (std::strchr(cur, '.') != nullptr) return;
    lv_textarea_add_char(s_num_ta, '.');
    return;
  }
  if (code >= 0 && code <= 9) {
    char buf[2] = {(char)('0' + code), '\0'};
    const char *cur = lv_textarea_get_text(s_num_ta);
    if (cur != nullptr && std::strlen(cur) >= 12) return;
    lv_textarea_add_char(s_num_ta, buf[0]);
  }
}

lv_obj_t *num_button(lv_obj_t *parent, const char *label, int x, int y,
                     int w, int h, int code) {
  lv_obj_t *b = make_button(parent, label, w, h, on_num_key,
                            (void *)(intptr_t)code);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_style_text_font(b, &lv_font_ss_montserrat_20, 0);
  return b;
}

void build_num_modal(void) {
  s_num_modal = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s_num_modal);
  lv_obj_set_pos(s_num_modal, 0, 0);
  lv_obj_set_size(s_num_modal, kWidth, kHeight);
  set_bg_color(s_num_modal, C_BG, 0);
  lv_obj_set_style_bg_opa(s_num_modal, LV_OPA_COVER, 0);
  lv_obj_clear_flag(s_num_modal, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(s_num_modal, LV_OBJ_FLAG_HIDDEN);

  s_num_title = make_label(s_num_modal, lang.edit_value,
                           &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_set_pos(s_num_title, 16, 10);
  s_num_status = make_label(s_num_modal, "", &lv_font_ss_montserrat_16, C_ERR);
  lv_obj_set_width(s_num_status, 240);
  lv_obj_set_style_text_align(s_num_status, LV_TEXT_ALIGN_RIGHT, 0);
  lv_obj_set_pos(s_num_status, 544, 14);

  s_num_ta = lv_textarea_create(s_num_modal);
  lv_obj_set_pos(s_num_ta, 12, 58);
  lv_obj_set_size(s_num_ta, 776, 56);
  lv_obj_set_style_text_font(s_num_ta, &lv_font_ss_montserrat_20, 0);
  lv_textarea_set_one_line(s_num_ta, true);
  lv_textarea_set_max_length(s_num_ta, 12);

  s_num_kb = lv_obj_create(s_num_modal);
  lv_obj_remove_style_all(s_num_kb);
  lv_obj_set_pos(s_num_kb, 12, 126);
  lv_obj_set_size(s_num_kb, 776, 344);
  lv_obj_set_style_bg_opa(s_num_kb, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(s_num_kb, LV_OBJ_FLAG_SCROLLABLE);
  const int bw = 184, bh = 80, gap = 8;
  const char *r0[4] = {"7", "8", "9", "DEL"};
  const int c0[4] = {7, 8, 9, kNumDel};
  const char *r1[4] = {"4", "5", "6", "CANCEL"};
  const int c1[4] = {4, 5, 6, kNumCancel};
  const char *r2[4] = {"1", "2", "3", "DONE"};
  const int c2[4] = {1, 2, 3, kNumDone};
  for (int i = 0; i < 4; ++i) {
    num_button(s_num_kb, r0[i], i * (bw + gap), 0, bw, bh, c0[i]);
    num_button(s_num_kb, r1[i], i * (bw + gap), bh + gap, bw, bh, c1[i]);
    num_button(s_num_kb, r2[i], i * (bw + gap), 2 * (bh + gap), bw, bh,
               c2[i]);
  }
  lv_obj_t *zero = make_button(s_num_kb, "0", bw * 2 + gap, bh, on_num_key,
                               (void *)(intptr_t)0);
  lv_obj_set_pos(zero, 0, 3 * (bh + gap));
  lv_obj_set_style_text_font(zero, &lv_font_ss_montserrat_20, 0);
  num_button(s_num_kb, ".", 2 * (bw + gap), 3 * (bh + gap), bw, bh, kNumDot);
}

void on_motion_step(lv_event_t *e) {
  const int code = (int)(intptr_t)lv_event_get_user_data(e);
  const int field = code >> 1;
  const int dir = (code & 1) ? 1 : -1;
  if (field < 0 || field >= UI_MOTION_FIELD_COUNT) return;
  int step = 1, lo = 0, hi = 0;
  motion_field_step(field, &step, &lo, &hi);
  int v = motion_field_value(field);
  if (field == UI_MOTION_DRUM && v == 0) v = 1257;
  v += dir * step;
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  if (field == UI_MOTION_DRUM) {
    if (s_actions.config_drum != nullptr)
      s_actions.config_drum((uint16_t)v);
  } else if (s_actions.config_motion != nullptr) {
    s_actions.config_motion(field, v);
  }
}

void on_drop_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm - 10, s_snap->test_speed_mm_s,
                          s_snap->test_step_delay_ms, s_snap->test_serpentine);
  }
}

void on_drop_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm + 10, s_snap->test_speed_mm_s,
                          s_snap->test_step_delay_ms, s_snap->test_serpentine);
  }
}

void on_speed_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm, s_snap->test_speed_mm_s - 5,
                          s_snap->test_step_delay_ms, s_snap->test_serpentine);
  }
}

void on_speed_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm, s_snap->test_speed_mm_s + 5,
                          s_snap->test_step_delay_ms, s_snap->test_serpentine);
  }
}

void on_delay_minus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm, s_snap->test_speed_mm_s,
                          s_snap->test_step_delay_ms - 50, s_snap->test_serpentine);
  }
}

void on_delay_plus(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm, s_snap->test_speed_mm_s,
                          s_snap->test_step_delay_ms + 50, s_snap->test_serpentine);
  }
}

void on_serp(lv_event_t *e) {
  (void)e;
  if (s_actions.config_test != nullptr) {
    s_actions.config_test(s_snap->test_drop_mm, s_snap->test_speed_mm_s,
                          s_snap->test_step_delay_ms, !s_snap->test_serpentine);
  }
}

void on_save(lv_event_t *e) {
  (void)e;
  if (s_actions.config_save != nullptr) s_actions.config_save();
}

void on_reset(lv_event_t *e) {
  (void)e;
  if (s_actions.config_reset != nullptr) s_actions.config_reset();
}

void on_clear_map(lv_event_t *e) {
  (void)e;
  if (s_actions.config_clear_map != nullptr) s_actions.config_clear_map();
}

void on_test_start(lv_event_t *e) {
  (void)e;
  if (s_actions.test_run_start != nullptr) s_actions.test_run_start();
}

void on_test_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.test_run_stop != nullptr) s_actions.test_run_stop();
}

void on_log_clear(lv_event_t *e) {
  (void)e;
  if (s_actions.log_clear != nullptr) s_actions.log_clear();
}

void on_scroll_up(lv_event_t *e) {
  lv_obj_t *target = static_cast<lv_obj_t *>(lv_event_get_user_data(e));
  if (target != nullptr) lv_obj_scroll_by_bounded(target, 0, -160, LV_ANIM_ON);
}

void on_scroll_down(lv_event_t *e) {
  lv_obj_t *target = static_cast<lv_obj_t *>(lv_event_get_user_data(e));
  if (target != nullptr) lv_obj_scroll_by_bounded(target, 0, 160, LV_ANIM_ON);
}

/* The panel has no swipe gestures: clearing SCROLLABLE stops touch scrolling
 * while the two buttons still move the content with lv_obj_scroll_by_bounded. */
void add_scroll_buttons(lv_obj_t *parent, lv_obj_t *target, int x, int y,
                        int w, int h, int gap, bool vertical) {
  lv_obj_clear_flag(target, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_scrollbar_mode(target, LV_SCROLLBAR_MODE_OFF);
  lv_obj_t *up = make_button(parent, LV_SYMBOL_UP, w, h, on_scroll_up, target);
  lv_obj_set_pos(up, x, y);
  lv_obj_t *down = make_button(parent, LV_SYMBOL_DOWN, w, h, on_scroll_down,
                               target);
  lv_obj_set_pos(down, vertical ? x : x + w + gap,
                 vertical ? y + h + gap : y);
}

void can_refresh_rows(void) {
  const int n = s_snap->can_entry_count;
  const int max_first = n > kCanRows ? n - kCanRows : 0;
  if (s_can_first > max_first) s_can_first = max_first;
  if (s_can_first < 0) s_can_first = 0;

  for (int i = 0; i < kCanRows; ++i) {
    lv_obj_t *id = s_can_row_id[i];
    lv_obj_t *type = s_can_row_type[i];
    lv_obj_t *cnt = s_can_row_cnt[i];
    lv_obj_t *data = s_can_row_data[i];
    const int idx = s_can_first + i;
    if (idx >= n) {
      lv_obj_add_flag(id, LV_OBJ_FLAG_HIDDEN);
      lv_obj_add_flag(type, LV_OBJ_FLAG_HIDDEN);
      lv_obj_add_flag(cnt, LV_OBJ_FLAG_HIDDEN);
      lv_obj_add_flag(data, LV_OBJ_FLAG_HIDDEN);
      continue;
    }

    const ui_can_entry_t *e = &s_snap->can_entries[idx];
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%03lx", (unsigned long)e->identifier);
    set_label_text(id, buf);
    std::snprintf(buf, sizeof(buf), "%u", (unsigned)e->type);
    set_label_text(type, buf);
    std::snprintf(buf, sizeof(buf), "%lu", (unsigned long)e->frame_count);
    set_label_text(cnt, buf);
    size_t dp = 0;
    for (int b = 0; b < e->data_len && b < 8; ++b) {
      dp += (size_t)std::snprintf(buf + dp, sizeof(buf) - dp, "%s%02x",
                                  b ? " " : "", e->data[b]);
    }
    buf[dp] = '\0';
    set_label_text(data, buf);

    lv_obj_clear_flag(id, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(type, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(cnt, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(data, LV_OBJ_FLAG_HIDDEN);
  }

  if (s_can_empty != nullptr) {
    if (n == 0) lv_obj_clear_flag(s_can_empty, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_can_empty, LV_OBJ_FLAG_HIDDEN);
  }
}

void on_can_page_up(lv_event_t *e) {
  (void)e;
  s_can_first -= kCanRows;
  if (s_can_first < 0) s_can_first = 0;
  can_refresh_rows();
}

void on_can_page_down(lv_event_t *e) {
  (void)e;
  s_can_first += kCanRows;
  can_refresh_rows();
}

void on_can_toggle(lv_event_t *e) {
  (void)e;
  if (s_snap->can_running) {
    if (s_actions.can_stop != nullptr) s_actions.can_stop();
  } else {
    if (s_actions.can_start != nullptr) s_actions.can_start();
  }
}

#ifdef SS_CAN_MOCK
void on_mock_inject(lv_event_t *e) {
  (void)e;
  if (s_actions.mock_inject != nullptr) s_actions.mock_inject();
}
#endif

void on_anim_row(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.animation_select != nullptr) s_actions.animation_select(index);
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_refresh(lv_event_t *e) {
  (void)e;
  if (s_actions.animation_refresh != nullptr) s_actions.animation_refresh();
}

void on_anim_load(lv_event_t *e) {
  (void)e;
  if (s_actions.animation_load != nullptr) s_actions.animation_load();
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_add(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (index >= 0 && index < UI_MAX_ANIMATIONS) s_playlist_flags[index] = true;
  if (s_actions.animation_add != nullptr) s_actions.animation_add(index);
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_remove(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (index >= 0 && index < UI_MAX_ANIMATIONS) s_playlist_flags[index] = false;
  if (s_actions.animation_remove != nullptr) s_actions.animation_remove(index);
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_pause(lv_event_t *e) {
  (void)e;
  if (s_actions.animation_pause != nullptr) s_actions.animation_pause();
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.animation_stop != nullptr) s_actions.animation_stop();
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_stop_now(lv_event_t *e) {
  (void)e;
  if (s_actions.animation_stop_immediate != nullptr)
    s_actions.animation_stop_immediate();
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_anim_cycle(lv_event_t *e) {
  (void)e;
  const bool next = !(s_snap != nullptr && s_snap->show_cycle);
  if (s_actions.animation_cycle != nullptr) s_actions.animation_cycle(next);
  if (s_snap != nullptr) {
    s_snap->show_cycle = next;
    ui_update(s_snap);
  }
}

void on_can_clear(lv_event_t *e) {
  (void)e;
  if (s_actions.can_clear != nullptr) s_actions.can_clear();
}

void on_version_query(lv_event_t *e) {
  (void)e;
  if (s_actions.version_query_all != nullptr) s_actions.version_query_all();
}

void on_home_all(lv_event_t *e) {
  (void)e;
  if (s_actions.home_all != nullptr) s_actions.home_all(0);
}

void on_home_all_x2(lv_event_t *e) {
  (void)e;
  if (s_actions.home_all != nullptr) s_actions.home_all(1);
}

void on_home_all_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.home_all_stop != nullptr) s_actions.home_all_stop();
}

void on_home_tile(lv_event_t *e) {
  const int slot = (int)(intptr_t)lv_event_get_user_data(e);
  s_home_selected = (slot == s_home_selected) ? -1 : slot;
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_motor_power(lv_event_t *e) {
  const int enable = (int)(intptr_t)lv_event_get_user_data(e);
  int board_id = -1;  /* all boards */
  if (s_snap != nullptr && s_home_selected >= 0 &&
      s_home_selected < s_snap->node_count) {
    const ui_node_t *n = &s_snap->nodes[s_home_selected];
    if (n->used && n->board_id >= 0) board_id = n->board_id;
  }
  if (s_actions.motor_power != nullptr)
    s_actions.motor_power(enable, board_id);
}

void on_upgrade_start(lv_event_t *e) {
  (void)e;
  if (s_actions.upgrade_selected != nullptr) s_actions.upgrade_selected();
}

void on_upgrade_all(lv_event_t *e) {
  (void)e;
  if (s_actions.upgrade_all_outdated != nullptr)
    s_actions.upgrade_all_outdated();
}

void on_upgrade_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.upgrade_stop != nullptr) s_actions.upgrade_stop();
}

void on_wifi_setup(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_setup != nullptr) s_actions.wifi_setup();
}

void on_wifi_forget(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_forget != nullptr) s_actions.wifi_forget();
}

void on_wifi_scan(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_scan != nullptr) s_actions.wifi_scan();
}

void on_service_toggle(lv_event_t *e) {
  (void)e;
  if (s_actions.service_toggle != nullptr) s_actions.service_toggle();
}

void on_github_check(lv_event_t *e) {
  (void)e;
  if (s_actions.github_check != nullptr) s_actions.github_check();
}

void on_github_install(lv_event_t *e) {
  (void)e;
  if (s_actions.github_install != nullptr) s_actions.github_install();
}

void on_wifi_join(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_connect == nullptr) return;
  const char *pass = lv_textarea_get_text(s_wifi_pass);
  if (s_wifi_selected_index >= 0) {
    const char *ssid = s_snap->wifi_scan_ssid[s_wifi_selected_index];
    if (ssid != nullptr && ssid[0] != '\0' && pass != nullptr &&
        pass[0] != '\0') {
      s_actions.wifi_connect(ssid, pass);
      lv_textarea_set_text(s_wifi_pass, "");
      return;
    }
  }
  if (s_actions.wifi_retry != nullptr) s_actions.wifi_retry();
}

void on_wifi_off(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_off != nullptr) s_actions.wifi_off();
}

void on_wifi_ap(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_ap != nullptr) s_actions.wifi_ap();
}

void wifi_open_modal(int target);

void on_wifi_new_key(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_new_ap_key != nullptr) s_actions.wifi_new_ap_key();
}

void on_wifi_set_ap_key(lv_event_t *e) {
  (void)e;
  wifi_open_modal(2);
}

void on_wifi_admin(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_set_admin == nullptr) return;
  if (s_wifi_admin_buf[0] != '\0') {
    s_actions.wifi_set_admin(s_wifi_admin_buf);
    s_wifi_admin_buf[0] = '\0';
  }
}

void on_wifi_forget_btn(lv_event_t *e) {
  (void)e;
  if (s_actions.wifi_forget != nullptr) s_actions.wifi_forget();
}

void on_wifi_row(lv_event_t *e) {
  s_wifi_selected_index = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_snap != nullptr &&
      s_wifi_selected_index >= 0 &&
      s_wifi_selected_index < s_snap->wifi_scan_count &&
      std::strcmp(s_snap->wifi_scan_ssid[s_wifi_selected_index],
                  s_snap->wifi_ssid) != 0) {
    lv_textarea_set_text(s_wifi_pass, "");
    s_wifi_sta_seeded = true;
  }
  if (s_snap != nullptr) ui_update(s_snap);
}

void wifi_close_modal(bool keep) {
  if (s_wifi_modal == nullptr) return;
  if (keep) {
    const char *text = lv_textarea_get_text(s_wifi_modal_ta);
    if (s_wifi_modal_target == 0) {
      lv_textarea_set_text(s_wifi_pass, text);
    } else if (s_wifi_modal_target == 1) {
      std::snprintf(s_wifi_admin_buf, sizeof(s_wifi_admin_buf), "%s", text);
    } else {
      std::snprintf(s_wifi_ap_key_buf, sizeof(s_wifi_ap_key_buf), "%s", text);
    }
  }
  lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
}

constexpr int kWifiBack = -1;
constexpr int kWifiShift = -2;
constexpr int kWifiSym = -3;
constexpr int kWifiSpace = -4;
constexpr int kWifiDone = -5;

void wifi_build_keypad(void);

void on_wifi_key(lv_event_t *e) {
  const int code = (int)(intptr_t)lv_event_get_user_data(e);
  if (code == kWifiShift) {
    s_wifi_upper = !s_wifi_upper;
    wifi_build_keypad();
  } else if (code == kWifiSym) {
    s_wifi_symbols = !s_wifi_symbols;
    wifi_build_keypad();
  } else if (code == kWifiBack) {
    lv_textarea_delete_char(s_wifi_modal_ta);
  } else if (code == kWifiSpace) {
    lv_textarea_add_char(s_wifi_modal_ta, ' ');
  } else if (code == kWifiDone) {
    wifi_close_modal(true);
  } else {
    lv_textarea_add_char(s_wifi_modal_ta, (uint32_t)code);
  }
}

void add_key(lv_obj_t *parent, const char *label, int x, int y, int w, int h,
             int code) {
  lv_obj_t *b = make_button(parent, label, w, h, on_wifi_key,
                            (void *)(intptr_t)code);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_style_text_font(b, &lv_font_ss_montserrat_20, 0);
}

void wifi_build_keypad(void) {
  if (s_wifi_modal_kb == nullptr) return;
  lv_obj_clean(s_wifi_modal_kb);
  const char *digits = "1234567890";
  const char *row1 = s_wifi_symbols
                         ? "!@#$%^&*()"
                         : (s_wifi_upper ? "QWERTYUIOP" : "qwertyuiop");
  const char *row2 = s_wifi_symbols ? "-_=+[]{};"
                                    : (s_wifi_upper ? "ASDFGHJKL" : "asdfghjkl");
  const char *row3 = s_wifi_symbols
                         ? ",.<>/?\\"
                         : (s_wifi_upper ? "ZXCVBNM" : "zxcvbnm");
  for (int i = 0; i < 10; ++i) add_key(s_wifi_modal_kb,
                                       (const char[]){digits[i], 0},
                                       2 + i * 78, 0, 70, 58, digits[i]);
  for (int i = 0; i < 10; ++i) add_key(s_wifi_modal_kb,
                                       (const char[]){row1[i], 0},
                                       2 + i * 78, 66, 70, 58, row1[i]);
  for (int i = 0; i < 9; ++i) add_key(s_wifi_modal_kb,
                                      (const char[]){row2[i], 0},
                                      i * 87, 132, 79, 58, row2[i]);
  add_key(s_wifi_modal_kb, s_wifi_upper ? "SHIFT" : "shift", 0, 198, 96, 58,
          kWifiShift);
  for (int i = 0; i < 7; ++i) add_key(s_wifi_modal_kb,
                                      (const char[]){row3[i], 0},
                                      104 + i * 78, 198, 70, 58, row3[i]);
  add_key(s_wifi_modal_kb, "DEL", 650, 198, 96, 58, kWifiBack);
  add_key(s_wifi_modal_kb, s_wifi_symbols ? "ABC" : "SYM", 0, 264, 96, 58,
          kWifiSym);
  add_key(s_wifi_modal_kb, "SPACE", 104, 264, 672, 58, kWifiSpace);
}

void wifi_open_modal(int target) {
  if (s_wifi_modal == nullptr) return;
  s_wifi_modal_target = target;
  set_label_text(s_wifi_modal_title,
                    target == 0 ? lang.key_wifi_password
                                : (target == 1 ? lang.key_admin_password
                                               : lang.key_ap_password));
  const char *text = target == 0 ? lv_textarea_get_text(s_wifi_pass)
                                 : (target == 1 ? s_wifi_admin_buf
                                                : (s_snap != nullptr &&
                                                           s_snap->wifi_ap_password[0]
                                                       ? s_snap->wifi_ap_password
                                                       : s_wifi_ap_key_buf));
  lv_textarea_set_text(s_wifi_modal_ta, text);
  s_wifi_modal_show = (target == 2);
  lv_textarea_set_password_mode(s_wifi_modal_ta, !s_wifi_modal_show);
  if (s_wifi_modal_show_btn != nullptr) {
    set_hidden(s_wifi_modal_show_btn, target == 2);
    lv_obj_t *l = lv_obj_get_child(s_wifi_modal_show_btn, 0);
    if (l != nullptr)
      set_label_text(l, s_wifi_modal_show ? lang.hide : lang.show);
  }
  wifi_build_keypad();
  lv_obj_clear_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(s_wifi_modal);
}

void on_wifi_pass_focus(lv_event_t *e) {
  (void)e;
  wifi_open_modal(0);
}

void on_wifi_admin_focus(lv_event_t *e) {
  (void)e;
  wifi_open_modal(1);
}

void on_wifi_modal_show(lv_event_t *e) {
  (void)e;
  s_wifi_modal_show = !s_wifi_modal_show;
  lv_textarea_set_password_mode(s_wifi_modal_ta, !s_wifi_modal_show);
  lv_obj_t *l = lv_obj_get_child(s_wifi_modal_show_btn, 0);
  if (l != nullptr) set_label_text(l, s_wifi_modal_show ? lang.hide : lang.show);
}

void on_wifi_modal_done(lv_event_t *e) {
  (void)e;
  const int target = s_wifi_modal_target;
  wifi_close_modal(true);
  if (target == 1) on_wifi_admin(nullptr);
  else if (target == 2 && s_actions.wifi_set_ap_key != nullptr &&
           s_wifi_ap_key_buf[0] != '\0')
    s_actions.wifi_set_ap_key(s_wifi_ap_key_buf);
}

void on_wifi_modal_cancel(lv_event_t *e) {
  (void)e;
  wifi_close_modal(false);
}


void on_display_preset(lv_event_t *e) {
  const uint16_t seconds =
      (uint16_t)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.display_timeout_set != nullptr)
    s_actions.display_timeout_set(seconds);
  else if (s_actions.display_timeout_cycle != nullptr)
    s_actions.display_timeout_cycle();
}

void on_display_rotation(lv_event_t *e) {
  const int on = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.display_rotation_set != nullptr)
    s_actions.display_rotation_set(on);
}

/* lang-06: the Settings LANGUAGE selector.  The host action persists the
 * choice; the UI then re-applies the visible screen only (lang-07) and
 * re-asserts the selector highlight.  The screen is never rebuilt. */
/* lang-07: re-apply the translatable labels of the visible screen only.
 * Every recorded label whose text is a table string is re-set through its
 * current language counterpart; labels with dynamic text (numbers, IDs,
 * names, SSIDs, symbols) never match and stay untouched.  Widgets under a
 * hidden root (another screen, a closed overlay) are skipped, so the
 * partial-render path only invalidates what is actually on screen.  The
 * screens themselves are never rebuilt. */
void lang_apply_visible(void) {
  /* Resolve each recorded label from its stored table pair in the
   * language now active (lang_set() runs before this call).  Resolving from
   * the stored pair — not by toggling lang_other() against creation-time text,
   * which left the screen in Italian on a switch back to English — makes
   * repeated EN<->IT switches idempotent in both directions, and a label that
   * was hidden at an earlier switch still gets the correct text when it is
   * next visible. */
  for (int i = 0; i < s_lang_rec_count; ++i) {
    const LangRecord *r = &s_lang_recs[i];
    if (r->root == nullptr || r->label == nullptr) continue;
    if (lv_obj_has_flag(r->root, LV_OBJ_FLAG_HIDDEN)) continue;
    const char *text = lang_pair_text(r->pair_idx, lang_current());
    if (text == nullptr) continue;
    /* A textarea record re-sets its placeholder; a label record re-sets
     * its text.  set_label_text() compares first, so an unchanged label
     * (same text in both languages) invalidates nothing. */
    if (lv_obj_has_class(r->label, &lv_textarea_class)) {
      lv_textarea_set_placeholder_text(r->label, text);
    } else {
      set_label_text(r->label, text);
    }
  }
}

void nav_apply_language(void) {
  const char *text[4] = {lang.play, lang.build, lang.connect, lang.service};
  for (int i = 0; i < 4; ++i) {
    if (s_nav_labels[i] != nullptr)
      set_label_text(s_nav_labels[i], text[i]);
  }
}

void on_language_pick(lv_event_t *e) {
  const lang_t which = (lang_t)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.language_set != nullptr) s_actions.language_set(which);
  lang_set(which);
  nav_apply_language();
  /* Visible-only switch (lang-07): re-apply the recorded labels of the
   * visible screen, then invalidate the snapshot-driven list hashes so the
   * dynamic lists are rebuilt in the new language by the ui_update() pass
   * below.  No screen is rebuilt. */
  lang_apply_visible();
  s_show_list_hash = 0;
  s_nodes_shown_hash = 0;
  s_upgrade_shown_hash = 0;
  s_home_shown_hash = 0;
  s_wifi_shown_hash = 0;
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_panel_update(lv_event_t *e) {
  (void)e;
  if (s_actions.panel_update != nullptr) s_actions.panel_update();
}

void on_update_dismiss(lv_event_t *e) {
  (void)e;
  if (s_actions.panel_update_dismiss != nullptr)
    s_actions.panel_update_dismiss();
}

void on_upgrade_row(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (s_actions.node_select != nullptr) s_actions.node_select(index);
}

/* ── navigation rail ───────────────────────────────────────────────────── */

lv_obj_t *nav_part(lv_obj_t *parent, int x, int y, int w, int h,
                   lv_color_t color) {
  lv_obj_t *o = lv_obj_create(parent);
  lv_obj_remove_style_all(o);
  lv_obj_set_pos(o, x, y);
  lv_obj_set_size(o, w, h);
  set_bg_color(o, color, 0);
  lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
  lv_obj_clear_flag(o, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
  return o;
}

lv_obj_t *nav_dot(lv_obj_t *parent, int x, int y, int d, lv_color_t color) {
  lv_obj_t *o = nav_part(parent, x, y, d, d, color);
  lv_obj_set_style_radius(o, d / 2, 0);
  return o;
}

void nav_line(lv_obj_t *parent, const lv_point_precise_t *pts, int count,
              int x, int y, lv_color_t color) {
  lv_obj_t *l = lv_line_create(parent);
  lv_line_set_points(l, pts, count);
  lv_obj_set_pos(l, x, y);
  lv_obj_set_style_line_width(l, 2, 0);
  lv_obj_set_style_line_color(l, color, 0);
  lv_obj_set_style_line_rounded(l, true, 0);
  lv_obj_clear_flag(l, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
}

void nav_icon_grid(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  const int sq = 4;
  const int gap = 4;
  const int w = 4 * sq + 3 * gap;
  const int x0 = cx - w / 2;
  const int y0 = cy - 10;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 4; ++c) {
      lv_obj_t *o = nav_part(parent, x0 + c * (sq + gap), y0 + r * (sq + gap),
                             sq, sq, color);
      lv_obj_set_style_radius(o, 1, 0);
    }
  }
}

void nav_icon_nodes(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  static const lv_point_precise_t diag[] = {{0, 0}, {8, 8}};
  nav_line(parent, diag, 2, cx - 9, cy - 9, color);
  nav_line(parent, diag, 2, cx + 1, cy - 9, color);
  nav_line(parent, diag, 2, cx - 9, cy + 1, color);
  nav_line(parent, diag, 2, cx + 1, cy + 1, color);
  nav_dot(parent, cx - 4, cy - 4, 8, color);
  nav_dot(parent, cx - 12, cy - 12, 5, color);
  nav_dot(parent, cx + 7, cy - 12, 5, color);
  nav_dot(parent, cx - 12, cy + 7, 5, color);
  nav_dot(parent, cx + 7, cy + 7, 5, color);
}

void nav_icon_motor(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  static const lv_point_precise_t shaft[] = {{0, 0}, {0, 16}};
  static const lv_point_precise_t up_head[] = {{0, 5}, {5, 0}, {10, 5}};
  static const lv_point_precise_t down_head[] = {{0, 0}, {5, 5}, {10, 0}};
  nav_line(parent, shaft, 2, cx - 7, cy - 8, color);
  nav_line(parent, up_head, 3, cx - 12, cy - 8, color);
  nav_line(parent, shaft, 2, cx + 7, cy - 8, color);
  nav_line(parent, down_head, 3, cx + 2, cy + 3, color);
}

void nav_icon_pulse(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  static const lv_point_precise_t pts[] = {
      {0, 10}, {7, 10}, {10, 2}, {14, 18}, {18, 10}, {28, 10}};
  nav_line(parent, pts, 6, cx - 14, cy - 9, color);
}

void nav_icon_chip(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  static const lv_point_precise_t top[] = {{0, 0}, {16, 0}};
  static const lv_point_precise_t bottom[] = {{0, 0}, {16, 0}};
  static const lv_point_precise_t left[] = {{0, 0}, {0, 16}};
  static const lv_point_precise_t right[] = {{0, 0}, {0, 16}};
  nav_line(parent, top, 2, cx - 8, cy - 8, color);
  nav_line(parent, bottom, 2, cx - 8, cy + 8, color);
  nav_line(parent, left, 2, cx - 8, cy - 8, color);
  nav_line(parent, right, 2, cx + 8, cy - 8, color);
  static const lv_point_precise_t pin[] = {{0, 0}, {4, 0}};
  for (int i = -1; i <= 1; ++i) {
    nav_line(parent, pin, 2, cx - 13, cy + i * 5, color);
    nav_line(parent, pin, 2, cx + 9, cy + i * 5, color);
  }
  nav_dot(parent, cx - 3, cy - 3, 6, color);
}

void nav_icon_sliders(lv_obj_t *parent, int cx, int cy, lv_color_t color) {
  static const lv_point_precise_t line[] = {{0, 0}, {20, 0}};
  const int knob_x[3] = {2, 13, 8};
  for (int i = 0; i < 3; ++i) {
    const int y = cy - 8 + i * 8;
    nav_line(parent, line, 2, cx - 10, y, color);
    nav_dot(parent, cx - 10 + knob_x[i], y - 2, 5, color);
  }
}

void nav_icon_symbol(lv_obj_t *parent, const char *symbol, lv_color_t color) {
  lv_obj_t *l = make_label(parent, symbol, &lv_font_ss_montserrat_24, color);
  lv_obj_set_width(l, kRailW);
  lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(l, 0, 2);
}

/* Ordered by how often an operator needs it: SHOW every session, BUILD while
 * commissioning, CONNECT sometimes, SERVICE rarely (firmware, diagnostics,
 * system).  Four places, no action hiding behind an unrelated screen. */
int section_for_screen(int screen) {
  switch (screen) {
    case UI_SCREEN_SHOW:
      return 0;
    case UI_SCREEN_SETUP:
    case UI_SCREEN_GRID:
    case UI_SCREEN_NODES:
    case UI_SCREEN_MOTOR:
    case UI_SCREEN_CONFIG:
    case UI_SCREEN_MOTION:
    case UI_SCREEN_HOME_ALL:
    case UI_SCREEN_POSE:
      return 1;
    case UI_SCREEN_WIFI:
      return 2;
    default:
      return 3;
  }
}

int section_home(int section) {
  switch (section) {
    case 0: return UI_SCREEN_SHOW;
    case 1: return UI_SCREEN_SETUP;
    case 2: return UI_SCREEN_WIFI;
    default: return UI_SCREEN_SERVICE;
  }
}

void build_nav(int active_screen) {
  s_nav = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s_nav);
  lv_obj_set_pos(s_nav, kRailX, 0);
  lv_obj_set_size(s_nav, kRailW, kHeight);
  set_bg_color(s_nav, C_RAIL, 0);
  lv_obj_set_style_bg_opa(s_nav, LV_OPA_COVER, 0);
  lv_obj_clear_flag(s_nav, LV_OBJ_FLAG_SCROLLABLE);

  nav_part(s_nav, 0, 0, 1, kHeight, C_LINE);

  const int active = section_for_screen(active_screen);
  const int size = 72;
  const int count = 4;
  const int top = 20;
  const int span = kHeight - 2 * top - size;

  for (int i = 0; i < count; ++i) {
    const bool is_active = (i == active);
    const lv_color_t color = is_active ? C_ACCENT : C_MUTED;

    lv_obj_t *tab = lv_obj_create(s_nav);
    lv_obj_remove_style_all(tab);
    lv_obj_set_pos(tab, 8, top + (i * span) / (count - 1));
    lv_obj_set_size(tab, size, size);
    lv_obj_set_style_radius(tab, 18, 0);
    set_bg_color(tab, is_active ? C_PANEL2 : C_RAIL, 0);
    lv_obj_set_style_bg_opa(tab, LV_OPA_COVER, 0);
    set_bg_color(tab, C_PANEL, LV_STATE_PRESSED);
    lv_obj_add_flag(tab, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(tab, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(tab, on_tab, LV_EVENT_CLICKED,
                        (void *)(intptr_t)section_home(i));

    if (i == 0) {
      lv_obj_t *sym = make_label(tab, LV_SYMBOL_PLAY, &lv_font_ss_montserrat_24,
                                 color);
      lv_obj_set_width(sym, size);
      lv_obj_set_style_text_align(sym, LV_TEXT_ALIGN_CENTER, 0);
      lv_obj_set_pos(sym, 0, 8);
    } else if (i == 1) {
      nav_icon_sliders(tab, size / 2, 28, color);
    } else if (i == 2) {
      lv_obj_t *sym = make_label(tab, LV_SYMBOL_WIFI, &lv_font_ss_montserrat_24,
                                 color);
      lv_obj_set_width(sym, size);
      lv_obj_set_style_text_align(sym, LV_TEXT_ALIGN_CENTER, 0);
      lv_obj_set_pos(sym, 0, 8);
    } else {
      nav_icon_chip(tab, size / 2, 28, color);
    }
    const char *label_text = i == 0 ? lang.play
                               : i == 1 ? lang.build
                               : i == 2 ? lang.connect : lang.service;
    s_nav_labels[i] = make_label(tab, label_text,
                                 &lv_font_ss_montserrat_10, color);
    lv_obj_set_width(s_nav_labels[i], size);
    lv_obj_set_style_text_align(s_nav_labels[i], LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_nav_labels[i], 0, 50);
    lv_label_set_long_mode(s_nav_labels[i], LV_LABEL_LONG_CLIP);
  }
}

/* ── screen construction ───────────────────────────────────────────────── */

lv_obj_t *make_screen(void) {
  lv_obj_t *s = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s);
  lv_obj_set_pos(s, 0, kStatusH);
  lv_obj_set_size(s, kScreenW, kScreenH);
  lv_obj_set_style_bg_opa(s, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);
  return s;
}

void on_home_dismiss(lv_event_t *e) {
  (void)e;
  if (s_actions.home_warning_dismiss != nullptr)
    s_actions.home_warning_dismiss();
  set_hidden(s_home_overlay, true);
}

void build_home_overlay(void) {
  s_home_overlay = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s_home_overlay);
  lv_obj_set_pos(s_home_overlay, 0, 0);
  lv_obj_set_size(s_home_overlay, kWidth, kHeight);
  set_bg_color(s_home_overlay, C_BG, 0);
  lv_obj_set_style_bg_opa(s_home_overlay, LV_OPA_90, 0);
  lv_obj_clear_flag(s_home_overlay, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(s_home_overlay, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(s_home_overlay, LV_OBJ_FLAG_HIDDEN);

  lv_obj_t *card = make_panel(s_home_overlay, 100, 110, 600, 260);
  lv_obj_set_style_border_width(card, 3, 0);
  set_border_color(card, C_ERR, 0);
  lv_obj_t *title = make_label(card, lang.home_required, &lv_font_ss_montserrat_28,
                               C_ERR);
  lv_obj_set_width(title, 552);
  lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(title, 0, 0);
  s_home_msg = make_label(card, "", &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_home_msg, 552);
  lv_label_set_long_mode(s_home_msg, LV_LABEL_LONG_WRAP);
  lv_obj_set_style_text_align(s_home_msg, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_home_msg, 0, 54);
  lv_obj_t *dismiss = make_button(card, lang.dismiss, 180, 48, on_home_dismiss,
                                  nullptr);
  lv_obj_set_pos(dismiss, 186, 176);
}

void build_update_overlay(void) {
  s_update_overlay = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s_update_overlay);
  lv_obj_set_pos(s_update_overlay, 0, 0);
  lv_obj_set_size(s_update_overlay, kWidth, kHeight);
  set_bg_color(s_update_overlay, C_BG, 0);
  lv_obj_set_style_bg_opa(s_update_overlay, LV_OPA_COVER, 0);
  lv_obj_clear_flag(s_update_overlay, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(s_update_overlay, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(s_update_overlay, LV_OBJ_FLAG_HIDDEN);

  s_update_title = make_label(s_update_overlay, lang.updating_panel,
                              &lv_font_ss_montserrat_28, C_ACCENT);
  lv_obj_set_width(s_update_title, kWidth);
  lv_obj_set_style_text_align(s_update_title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_update_title, 0, 128);

  s_update_stage = make_label(s_update_overlay, lang.preparing,
                              &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_set_width(s_update_stage, kWidth);
  lv_obj_set_style_text_align(s_update_stage, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_update_stage, 0, 188);

  s_update_bar = lv_bar_create(s_update_overlay);
  lv_obj_set_pos(s_update_bar, 140, 232);
  lv_obj_set_size(s_update_bar, 520, 14);
  lv_bar_set_range(s_update_bar, 0, 100);
  set_bar_value(s_update_bar, 0, LV_ANIM_OFF);
  set_bg_color(s_update_bar, C_OFF, 0);
  set_bg_color(s_update_bar, C_ACCENT, LV_PART_INDICATOR);
  lv_obj_set_style_radius(s_update_bar, 7, 0);
  lv_obj_set_style_radius(s_update_bar, 7, LV_PART_INDICATOR);

  s_update_result = make_label(s_update_overlay, "",
                               &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_set_width(s_update_result, 600);
  lv_obj_set_style_text_align(s_update_result, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_update_result, 100, 264);
  lv_label_set_long_mode(s_update_result, LV_LABEL_LONG_WRAP);

  lv_obj_t *note = make_label(
      s_update_overlay,
      lang.hint_no_power_off,
      &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_width(note, kWidth);
  lv_obj_set_style_text_align(note, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(note, 0, 330);

  s_update_dismiss = make_button(s_update_overlay, lang.dismiss, 120, 40,
                                 on_update_dismiss, nullptr);
  lv_obj_set_pos(s_update_dismiss, 340, 380);
  lv_obj_add_flag(s_update_dismiss, LV_OBJ_FLAG_HIDDEN);
}

void build_status_strip(void) {
  lv_obj_t *strip = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(strip);
  lv_obj_set_pos(strip, 0, 0);
  lv_obj_set_size(strip, kScreenW, kStatusH);
  set_bg_color(strip, C_BG, 0);
  lv_obj_set_style_bg_opa(strip, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(strip, 1, 0);
  lv_obj_set_style_border_side(strip, LV_BORDER_SIDE_BOTTOM, 0);
  set_border_color(strip, C_LINE, 0);
  lv_obj_clear_flag(strip, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *title = make_label(strip, lang.suspended_spheres, &lv_font_ss_montserrat_12,
                               C_MUTED);
  lv_obj_set_pos(title, 12, 7);

  s_link_label = make_label(strip, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_link_label, LV_ALIGN_TOP_RIGHT, -12, 7);
}

void build_show(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_SHOW];

  lv_obj_t *now = make_panel(s, 12, 8, 688, 96);
  make_label(now, lang.now_playing, &lv_font_ss_montserrat_12, C_MUTED);
  s_show_pattern = make_label(now, lang.no_animation, &lv_font_ss_montserrat_28,
                              C_TEXT);
  lv_obj_set_pos(s_show_pattern, 0, 20);
  lv_obj_set_width(s_show_pattern, 470);
  lv_label_set_long_mode(s_show_pattern, LV_LABEL_LONG_CLIP);
  s_show_state = make_label(now, lang.status_idle, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_show_state, LV_ALIGN_TOP_RIGHT, -2, 4);
  s_show_elapsed = make_label(now, "0:00", &lv_font_ss_montserrat_20, C_MUTED);
  lv_obj_align(s_show_elapsed, LV_ALIGN_TOP_RIGHT, -2, 30);
  s_show_progress = lv_bar_create(now);
  lv_obj_set_pos(s_show_progress, 0, 64);
  lv_obj_set_size(s_show_progress, 640, 4);
  lv_bar_set_range(s_show_progress, 0, 1000);
  set_bar_value(s_show_progress, 0, LV_ANIM_OFF);
  set_bg_color(s_show_progress, C_OFF, 0);
  set_bg_color(s_show_progress, C_ACCENT, LV_PART_INDICATOR);
  lv_obj_set_style_radius(s_show_progress, 3, 0);
  lv_obj_set_style_radius(s_show_progress, 3, LV_PART_INDICATOR);

  lv_obj_t *transport = make_panel(s, 12, 112, 688, 92);
  lv_obj_set_style_pad_all(transport, 8, 0);
  s_show_play = make_button(transport, lang.play, 80, 36, on_anim_load, nullptr);
  lv_obj_set_pos(s_show_play, 0, 0);
  s_show_pause = make_button(transport, lang.pause, 84, 36, on_anim_pause,
                             nullptr);
  lv_obj_set_pos(s_show_pause, 86, 0);
  s_show_stop = make_button(transport, lang.stop, 68, 36, on_anim_stop,
                            nullptr);
  lv_obj_set_pos(s_show_stop, 176, 0);
  /* A single circular-arrow icon: accent when the cycle is on, muted when
   * it is off.  No ON/OFF wording, so the label can never be read as the
   * action instead of the state. */
  s_show_cycle = make_button(transport, LV_SYMBOL_REFRESH, 44, 36,
                             on_anim_cycle, nullptr);
  lv_obj_t *cycle_icon = lv_obj_get_child(s_show_cycle, 0);
  if (cycle_icon != nullptr)
    lv_obj_set_style_text_font(cycle_icon, &lv_font_ss_montserrat_20, 0);
  lv_obj_set_pos(s_show_cycle, 250, 0);
  s_show_transport = make_label(transport, lang.state_idle, &lv_font_ss_montserrat_12,
                                C_MUTED);
  lv_obj_set_pos(s_show_transport, 300, 6);
  lv_obj_set_width(s_show_transport, 364);
  lv_label_set_long_mode(s_show_transport, LV_LABEL_LONG_WRAP);
  lv_obj_t *all_up = make_button(transport, lang.all_up, 110, 30, nullptr,
                                 nullptr);
  lv_obj_set_pos(all_up, 0, 44);
  lv_obj_set_style_text_font(lv_obj_get_child(all_up, 0),
                             &lv_font_ss_montserrat_12, 0);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_PRESSED, (void *)10);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_RELEASED, (void *)10);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_PRESS_LOST, (void *)10);
  lv_obj_t *all_down = make_button(transport, lang.all_down, 120, 30, nullptr,
                                   nullptr);
  lv_obj_set_pos(all_down, 118, 44);
  lv_obj_set_style_text_font(lv_obj_get_child(all_down, 0),
                             &lv_font_ss_montserrat_12, 0);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_PRESSED, (void *)11);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_RELEASED, (void *)11);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_PRESS_LOST, (void *)11);
  lv_obj_t *all_stop = make_button(transport, lang.stop, 90, 30,
                                   on_jog_all_stop, nullptr);
  lv_obj_set_pos(all_stop, 246, 44);
  lv_obj_set_style_text_font(lv_obj_get_child(all_stop, 0),
                             &lv_font_ss_montserrat_12, 0);
  s_show_range = make_label(transport, lang.max_range_unknown,
                            &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_show_range, 348, 50);
  lv_obj_set_width(s_show_range, 320);
  lv_label_set_long_mode(s_show_range, LV_LABEL_LONG_CLIP);

  lv_obj_t *playlist = make_panel(s, 12, 212, 332, 192);
  make_label(playlist, lang.playlist, &lv_font_ss_montserrat_14, C_MUTED);
  s_show_anim_summary = make_label(playlist, "", &lv_font_ss_montserrat_12,
                                   C_MUTED);
  lv_obj_align(s_show_anim_summary, LV_ALIGN_TOP_RIGHT, -2, 0);
  s_show_list = lv_obj_create(playlist);
  lv_obj_remove_style_all(s_show_list);
  lv_obj_set_pos(s_show_list, 0, 30);
  lv_obj_set_size(s_show_list, 260, 126);
  lv_obj_set_style_bg_opa(s_show_list, LV_OPA_TRANSP, 0);
  lv_obj_set_style_pad_row(s_show_list, 4, 0);
  lv_obj_set_flex_flow(s_show_list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(s_show_list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(s_show_list, LV_SCROLLBAR_MODE_OFF);
  add_scroll_buttons(playlist, s_show_list, 268, 30, 32, 34, 8, true);

  /* The library is part of SHOW: the /sdcard/animations list is visible
   * here, not behind a tap-through.  A row selects the animation — the
   * now panel and the transport follow — its +/− button queues or retires
   * it for the playlist, and REFRESH rescans the SD in place.  A file
   * that fails HBP2 validation is shown but never queueable.  While the
   * show runs this panel yields to the precaution STOP, as before. */
  lv_obj_t *library = make_panel(s, 356, 212, 344, 192);
  lv_obj_t *library_title = make_label(library, lang.library,
                                       &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_set_pos(library_title, 0, 4);
  s_show_library_summary = make_label(library, "", &lv_font_ss_montserrat_12,
                                      C_MUTED);
  lv_obj_set_width(s_show_library_summary, 160);
  lv_label_set_long_mode(s_show_library_summary, LV_LABEL_LONG_CLIP);
  lv_obj_align(s_show_library_summary, LV_ALIGN_TOP_RIGHT, -84, 6);
  lv_obj_t *library_refresh =
      make_button(library, lang.refresh, 76, 26, on_anim_refresh, nullptr);
  lv_obj_set_pos(library_refresh, 242, 0);
  s_show_library_list = lv_obj_create(library);
  lv_obj_remove_style_all(s_show_library_list);
  lv_obj_set_pos(s_show_library_list, 0, 34);
  lv_obj_set_size(s_show_library_list, 274, 140);
  lv_obj_set_style_bg_opa(s_show_library_list, LV_OPA_TRANSP, 0);
  lv_obj_set_style_pad_row(s_show_library_list, 4, 0);
  lv_obj_set_flex_flow(s_show_library_list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(s_show_library_list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(s_show_library_list, LV_SCROLLBAR_MODE_OFF);
  add_scroll_buttons(library, s_show_library_list, 282, 34, 32, 34, 8, true);
  s_show_list_hash = 0;
  s_show_playlist_panel = playlist;
  s_show_library_panel = library;

  /* While the show runs, the precaution stop takes the library slot.  The
   * playlist on the left never moves, so the selected animation stays
   * visible and the target is still large and square. */
  s_show_big_stop = lv_button_create(s);
  lv_obj_set_pos(s_show_big_stop, 356, 212);
  lv_obj_set_size(s_show_big_stop, 344, 192);
  set_bg_color(s_show_big_stop, C_ERR, 0);
  lv_obj_set_style_bg_opa(s_show_big_stop, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(s_show_big_stop, 0, 0);
  lv_obj_set_style_radius(s_show_big_stop, 12, 0);
  lv_obj_set_style_shadow_width(s_show_big_stop, 0, 0);
  lv_obj_add_event_cb(s_show_big_stop, on_anim_stop_now, LV_EVENT_CLICKED,
                      nullptr);
  lv_obj_t *stop_lbl = make_label(s_show_big_stop, lang.stop,
                                  &lv_font_ss_montserrat_48, lv_color_white());
  lv_obj_set_width(stop_lbl, 320);
  lv_obj_set_style_text_align(stop_lbl, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_align(stop_lbl, LV_ALIGN_CENTER, 0, -12);
  lv_obj_t *stop_sub = make_label(s_show_big_stop, lang.immediate_stop,
                                  &lv_font_ss_montserrat_14, lv_color_white());
  lv_obj_set_width(stop_sub, 320);
  lv_obj_set_style_text_align(stop_sub, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_align(stop_sub, LV_ALIGN_CENTER, 0, 40);
  lv_obj_add_flag(s_show_big_stop, LV_OBJ_FLAG_HIDDEN);

  lv_obj_t *status = make_panel(s, 12, 412, 688, 32);
  lv_obj_set_style_pad_all(status, 8, 0);
  s_show_status = make_label(status, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_width(s_show_status, 410);
  lv_label_set_long_mode(s_show_status, LV_LABEL_LONG_CLIP);
  lv_obj_align(s_show_status, LV_ALIGN_LEFT_MID, 0, 0);
  s_show_bus = s_show_status;
  s_show_hold = make_label(status, "", &lv_font_ss_montserrat_12, C_ERR);
  lv_obj_set_width(s_show_hold, 300);
  lv_label_set_long_mode(s_show_hold, LV_LABEL_LONG_CLIP);
  lv_obj_align(s_show_hold, LV_ALIGN_LEFT_MID, 0, 0);
  lv_obj_add_flag(s_show_hold, LV_OBJ_FLAG_HIDDEN);
  s_show_lang_lbl = make_label(status, lang.language,
                               &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_show_lang_lbl, LV_ALIGN_LEFT_MID, 430, 0);
  for (int i = 0; i < LANG_COUNT; ++i) {
    const lang_t which = (lang_t)i;
    s_show_lang_btn[i] = make_button(status, lang_name(which), 60, 28,
                                     on_language_pick,
                                     (void *)(intptr_t)which);
    lv_obj_align(s_show_lang_btn[i], LV_ALIGN_LEFT_MID, 500 + i * 68, 0);
    center_small_button_label(s_show_lang_btn[i], 60, 28);
  }
}

void build_grid(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_GRID];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 58);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.grid, &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  /* lang-08: the summary and the hint share one 58-px header.  The Italian
   * strings are wider than the English ones, so the hint is width-limited
   * and clips instead of running into the summary (audit: grid). */
  s_grid_summary = make_label(head, "", &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_set_pos(s_grid_summary, 150, 8);
  lv_obj_t *hint = make_label(head, lang.hint_grid_readonly,
                              &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_width(hint, 200);
  lv_label_set_long_mode(hint, LV_LABEL_LONG_CLIP);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *body = lv_obj_create(s);
  lv_obj_remove_style_all(body);
  lv_obj_set_pos(body, 12, 72);
  lv_obj_set_size(body, 688, 372);
  lv_obj_clear_flag(body, LV_OBJ_FLAG_SCROLLABLE);
  s_grid_canvas = lv_canvas_create(body);
  s_grid_draw_buf =
      lv_draw_buf_create(688, 372, LV_COLOR_FORMAT_RGB565, 0);
  if (s_grid_draw_buf != nullptr) {
    lv_canvas_set_draw_buf(s_grid_canvas, s_grid_draw_buf);
    lv_obj_set_pos(s_grid_canvas, 0, 0);
    lv_obj_set_size(s_grid_canvas, 688, 372);
    lv_obj_clear_flag(s_grid_canvas, LV_OBJ_FLAG_SCROLLABLE);
  } else {
    lv_obj_delete(s_grid_canvas);
    s_grid_canvas = nullptr;
  }
  s_grid_canvas_hash = 0;
  s_grid_cols = 0;
  s_grid_rows = 0;
}

void rebuild_grid(int cols, int rows) {
  if (cols == s_grid_cols && rows == s_grid_rows) return;
  s_grid_cols = cols;
  s_grid_rows = rows;

  lv_obj_t *body = lv_obj_get_child(s_screens[UI_SCREEN_GRID], 1);
  if (s_grid_canvas != nullptr) {
    /* The canvas is the only child; keep it and redraw the cells. */
    s_grid_canvas_hash = 0;
    return;
  }
  lv_obj_clean(body);

  if (cols < 1 || rows < 1) return;
  const int gap = 4;
  const int cw = (660 - (cols - 1) * gap) / cols;
  const int ch = (344 - (rows - 1) * gap) / rows;
  const int gw = cols * cw + (cols - 1) * gap;
  const int gh = rows * ch + (rows - 1) * gap;
  const int x0 = (688 - gw) / 2;
  const int y0 = (372 - gh) / 2;

  for (int i = 0; i < UI_MAX_POSITIONS; ++i) {
    s_grid_cells[i] = nullptr;
    s_grid_cell_bg_valid[i] = false;
  }
  const int cap = cols * rows;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int pos = r * cols + c;
      if (pos >= cap) continue;
      /* A plain object, not a button: the layout view must not react to taps
       * or steal touch from the back chevron. */
      lv_obj_t *cell = lv_obj_create(body);
      lv_obj_set_pos(cell, x0 + c * (cw + gap), y0 + r * (ch + gap));
      lv_obj_set_size(cell, cw, ch);
      lv_obj_set_style_radius(cell, 4, 0);
      set_bg_color(cell, C_OFF, 0);
      lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(cell, 1, 0);
      set_border_color(cell, C_LINE, 0);
      lv_obj_set_style_pad_all(cell, 0, 0);
      lv_obj_clear_flag(cell, LV_OBJ_FLAG_SCROLLABLE);
      lv_obj_clear_flag(cell, LV_OBJ_FLAG_CLICKABLE);
      lv_obj_t *l = lv_label_create(cell);
      set_label_text_fmt(l, "%d", pos);
      lv_obj_set_style_text_font(l, &lv_font_ss_montserrat_12, 0);
      set_text_color(l, C_MUTED, 0);
      lv_obj_center(l);
      s_grid_cells[pos] = cell;
    }
  }
}

void grid_cell_appearance(int i, lv_color_t *bg, bool *assigned) {
  const ui_cell_t *c = &s_snap->cells[i];
  *assigned = c->assigned;
  lv_color_t color = c->assigned ? C_OK : C_OFF;
  const ui_node_t *n = nullptr;
  if (c->node_index >= 0 && c->node_index < s_snap->node_count) {
    n = &s_snap->nodes[c->node_index];
  }
  const bool has_fault = n != nullptr && n->status_seen && n->fault_flags != 0;
  if (has_fault) color = C_ERR;
  if (n != nullptr && n->health_seen && n->health_age_ms <= 3000u &&
      (n->health_valid & UI_HEALTH_VALID_DRV_STATUS) != 0) {
    if (n->ot_mask != 0)
      color = C_ERR;
    else if (n->otpw_mask != 0 && !has_fault)
      color = C_WARN;
  }
  *bg = color;
}

void draw_grid_cell(lv_layer_t *layer, int pos, int cols, int rows,
                    lv_color_t bg, bool assigned) {
  const int gap = 4;
  const int cw = (660 - (cols - 1) * gap) / cols;
  const int ch = (344 - (rows - 1) * gap) / rows;
  const int gw = cols * cw + (cols - 1) * gap;
  const int gh = rows * ch + (rows - 1) * gap;
  const int x0 = (688 - gw) / 2;
  const int y0 = (372 - gh) / 2;
  const int r = pos / cols;
  const int c = pos % cols;
  const int x = x0 + c * (cw + gap);
  const int y = y0 + r * (ch + gap);
  lv_area_t area = {x, y, x + cw - 1, y + ch - 1};

  lv_draw_rect_dsc_t clear;
  lv_draw_rect_dsc_init(&clear);
  clear.bg_color = C_BG;
  clear.bg_opa = LV_OPA_COVER;
  lv_draw_rect(layer, &clear, &area);

  lv_draw_rect_dsc_t rd;
  lv_draw_rect_dsc_init(&rd);
  rd.bg_color = bg;
  rd.bg_opa = LV_OPA_COVER;
  rd.radius = 4;
  rd.border_width = 1;
  rd.border_color = C_LINE;
  rd.border_opa = LV_OPA_COVER;
  lv_draw_rect(layer, &rd, &area);

  char num[8];
  std::snprintf(num, sizeof(num), "%d", pos);
  lv_draw_label_dsc_t td;
  lv_draw_label_dsc_init(&td);
  td.text = num;
  td.text_local = 1;
  td.font = &lv_font_ss_montserrat_12;
  td.color = assigned ? C_BG : C_MUTED;
  td.align = LV_TEXT_ALIGN_CENTER;
  td.ofs_y = (ch - lv_font_get_line_height(&lv_font_ss_montserrat_12)) / 2;
  lv_draw_label(layer, &td, &area);
}

void draw_motor_cell(lv_layer_t *layer, int pos, int cols, int rows,
                     bool assigned, bool selected) {
  const int gap = 3, cw = 36, ch = 26;
  const int gw = cols * cw + (cols - 1) * gap;
  const int x0 = (404 - gw) / 2;
  const int r = pos / cols;
  const int c = pos % cols;
  const int x = x0 + c * (cw + gap);
  const int y = r * (ch + gap);
  lv_area_t area = {x, y, x + cw - 1, y + ch - 1};

  lv_draw_rect_dsc_t clear;
  lv_draw_rect_dsc_init(&clear);
  clear.bg_color = C_BG;
  clear.bg_opa = LV_OPA_COVER;
  lv_draw_rect(layer, &clear, &area);

  lv_draw_rect_dsc_t rd;
  lv_draw_rect_dsc_init(&rd);
  rd.bg_color = assigned ? C_OK : C_OFF;
  rd.bg_opa = LV_OPA_COVER;
  rd.radius = 3;
  rd.border_width = selected ? 2 : 1;
  rd.border_color = selected ? C_ACCENT : C_LINE;
  rd.border_opa = LV_OPA_COVER;
  lv_draw_rect(layer, &rd, &area);

  char num[8];
  std::snprintf(num, sizeof(num), "%d", pos);
  lv_draw_label_dsc_t td;
  lv_draw_label_dsc_init(&td);
  td.text = num;
  td.text_local = 1;
  td.font = &lv_font_ss_montserrat_12;
  td.color = assigned ? C_BG : C_TEXT;
  td.align = LV_TEXT_ALIGN_CENTER;
  td.ofs_y = (ch - lv_font_get_line_height(&lv_font_ss_montserrat_12)) / 2;
  lv_draw_label(layer, &td, &area);
}

void draw_grid_canvas(void) {
  if (s_grid_canvas == nullptr || s_snap == nullptr) return;
  const int cols = s_snap->grid_cols;
  const int rows = s_snap->grid_rows;
  if (cols < 1 || rows < 1 || cols > UI_GRID_MAX_COLS ||
      rows > UI_GRID_MAX_ROWS) {
    return;
  }
  const int cap = cols * rows;
  const bool full = cols != s_grid_canvas_cols ||
                    rows != s_grid_canvas_rows ||
                    !s_grid_canvas_valid[0];
  if (full) {
    s_grid_canvas_cols = cols;
    s_grid_canvas_rows = rows;
    lv_canvas_fill_bg(s_grid_canvas, C_BG, LV_OPA_COVER);
    for (int i = 0; i < UI_MAX_POSITIONS; ++i) s_grid_canvas_valid[i] = false;
  }

  lv_layer_t layer;
  bool layer_ready = false;
  for (int i = 0; i < cap && i < UI_MAX_POSITIONS; ++i) {
    lv_color_t bg;
    bool assigned = false;
    grid_cell_appearance(i, &bg, &assigned);
    const bool changed =
        full || !s_grid_canvas_valid[i] ||
        !lv_color_eq(s_grid_canvas_bg[i], bg) ||
        s_grid_canvas_assigned[i] != assigned;
    if (!changed) continue;
    if (!layer_ready) {
      lv_canvas_init_layer(s_grid_canvas, &layer);
      layer_ready = true;
    }
    s_grid_canvas_bg[i] = bg;
    s_grid_canvas_assigned[i] = assigned;
    s_grid_canvas_valid[i] = true;
    draw_grid_cell(&layer, i, cols, rows, bg, assigned);
  }
  if (!layer_ready) return;
  lv_canvas_finish_layer(s_grid_canvas, &layer);
  lv_obj_invalidate(s_grid_canvas);
}

void draw_motor_canvas(void) {
  if (s_motor_canvas == nullptr || s_snap == nullptr) return;
  const int cols = s_snap->grid_cols;
  const int rows = s_snap->grid_rows;
  if (cols < 1 || rows < 1) return;
  const int cap = cols * rows;
  const bool full = cols != s_motor_canvas_cols ||
                    rows != s_motor_canvas_rows ||
                    !s_motor_canvas_valid[0];
  if (full) {
    s_motor_canvas_cols = cols;
    s_motor_canvas_rows = rows;
    lv_canvas_fill_bg(s_motor_canvas, C_BG, LV_OPA_COVER);
    for (int i = 0; i < UI_MAX_POSITIONS; ++i) s_motor_canvas_valid[i] = false;
    s_motor_canvas_selected = -1;
  }

  lv_layer_t layer;
  bool layer_ready = false;
  for (int i = 0; i < cap && i < UI_MAX_POSITIONS; ++i) {
    const bool assigned = s_snap->cells[i].assigned;
    const bool selected = (i == s_assign_position);
    const bool was_selected = (i == s_motor_canvas_selected);
    const bool changed = full || !s_motor_canvas_valid[i] ||
                         s_motor_canvas_assigned[i] != assigned ||
                         selected != was_selected;
    if (!changed) continue;
    if (!layer_ready) {
      lv_canvas_init_layer(s_motor_canvas, &layer);
      layer_ready = true;
    }
    s_motor_canvas_assigned[i] = assigned;
    s_motor_canvas_valid[i] = true;
    draw_motor_cell(&layer, i, cols, rows, assigned, selected);
  }
  s_motor_canvas_selected = s_assign_position;
  if (!layer_ready) return;
  lv_canvas_finish_layer(s_motor_canvas, &layer);
  lv_obj_invalidate(s_motor_canvas);
}

void build_nodes(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_NODES];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 58);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.boards_title, &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  s_nodes_summary = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_nodes_summary, LV_ALIGN_RIGHT_MID, -120, 0);

  lv_obj_t *list = lv_obj_create(s);
  lv_obj_remove_style_all(list);
  lv_obj_set_pos(list, 12, 72);
  lv_obj_set_size(list, 688, 372);
  set_bg_color(list, C_PANEL, 0);
  lv_obj_set_style_bg_opa(list, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(list, 8, 0);
  lv_obj_set_style_border_width(list, 1, 0);
  set_border_color(list, C_LINE, 0);
  lv_obj_set_style_pad_all(list, 8, 0);
  lv_obj_set_style_pad_row(list, 6, 0);
  lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(list, LV_SCROLLBAR_MODE_ACTIVE);
  s_nodes_list = list;
  s_nodes_shown_hash = 0;
  add_scroll_buttons(head, list, 560, 2, 44, 30, 12, false);
}

void build_motor(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_MOTOR];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 64);
  lv_obj_t *back = make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.align_motors, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_set_pos(title, 44, 0);
  /* This head carries two lines (title + the node line below), so the
   * title stays at the top; the chevron centres on the title's line
   * instead of the panel's. */
  lv_obj_align_to(back, title, LV_ALIGN_LEFT_MID, -44, 0);
  s_motor_node = make_label(head, lang.no_board, &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_pos(s_motor_node, 56, 26);
  /* The uuid sits right of the longest identity line ("board unassigned
   *  online" / "scheda non assegnata  online" at font 16 ends near x=306). */
  s_motor_flash = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_motor_flash, 330, 31);
  lv_obj_t *prev = make_button(head, "<", 36, 36, on_node_prev, nullptr);
  lv_obj_set_pos(prev, 580, 8);
  lv_obj_t *next = make_button(head, ">", 36, 36, on_node_next, nullptr);
  lv_obj_set_pos(next, 622, 8);

  /* 128 tall: the content column (AX buttons, position, span, polarity
   * row at y=76+22) ends at panel coordinate 111 with balanced 16 px
   * margins, and the assign panel below starts at 216 — the old 132/200
   * pair left the polarity buttons under the assign panel.  The colour
   * hint line is gone: the green fill and the selection ring say it on
   * the buttons themselves, and the freed band balances the panel. */
  lv_obj_t *axis = make_panel(s, 12, 80, 332, 128);
  for (int i = 0; i < 4; ++i) {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "AX %d", i);
    s_motor_axis_btn[i] = make_button(axis, buf, 68, 36, on_axis,
                                      (void *)(intptr_t)i);
    lv_obj_set_pos(s_motor_axis_btn[i], 8 + i * 75, 4);
    s_motor_pos[i] = make_label(axis, "--", &lv_font_ss_montserrat_12, C_TEXT);
    lv_obj_set_pos(s_motor_pos[i], 8 + i * 75, 46);
    lv_obj_set_width(s_motor_pos[i], 68);
    lv_obj_set_style_text_align(s_motor_pos[i], LV_TEXT_ALIGN_CENTER, 0);
    s_motor_span[i] = make_label(axis, "--", &lv_font_ss_montserrat_10,
                                 C_MUTED);
    lv_obj_set_pos(s_motor_span[i], 8 + i * 75, 60);
    lv_obj_set_width(s_motor_span[i], 68);
    lv_obj_set_style_text_align(s_motor_span[i], LV_TEXT_ALIGN_CENTER, 0);
    /* DIR-pin polarity toggle: one button per axis whose label is
     * the confirmed state (NORMAL / REVERT); a tap toggles the polarity the
     * node drives on the DIR pin.  The label is dynamic state, so it is
     * created empty and filled by the update pass — it is never recorded as
     * a table string. */
    s_motor_dir_btn[i] = make_button(axis, "", 68, 22, on_axis_dir,
                                     (void *)(intptr_t)i);
    lv_obj_set_pos(s_motor_dir_btn[i], 8 + i * 75, 76);
    center_small_button_label(s_motor_dir_btn[i], 68, 22);
    /* Font 12 "INVERTITO" touches both button borders at 68 px; font 10
     * keeps a visible margin (audit: motor_it). */
    lv_obj_t *dir_lbl = lv_obj_get_child(s_motor_dir_btn[i], 0);
    if (dir_lbl != nullptr)
      lv_obj_set_style_text_font(dir_lbl, &lv_font_ss_montserrat_10, 0);
  }

  /* The jog panel carries no title: the buttons say what they do, and the
   * freed vertical space lets every button sit fully inside the border (the
   * panel keeps its 344x128 geometry at (356, 80), aligned with the axis
   * panel and 8 px above the assign panel at y=216).  pad_all 6 puts every
   * child 7 px from the panel edge.  The six actions keep their 100x34 size
   * in a three-row, two-column grid: column 1 is the span-count clear and
   * the home commands (CLEAR retires the selected axis's stored turn count,
   * thread exchange NFR-MAINT-002 — the node then holds the axis at no
   * range until a new double home), column 2 is weight-direction motion
   * (UP and DOWN name the direction the sphere actually moves, not an
   * arbitrary forward/back, and STOP ends it).  DISENGAGE is the third
   * column across all three rows: it de-energises the selected axis so the
   * sphere can be turned by hand while aligning the grid, and retires the
   * stored zero behind it — a hand-turned axis has no range until a new
   * HOME / HOME x2.  Kept out of the motion column on purpose: reaching
   * for UP/DOWN must never brush the axis free. */
  lv_obj_t *jog = make_panel(s, 356, 80, 344, 128);
  lv_obj_set_style_pad_all(jog, 6, 0);
  lv_obj_t *clear_span =
      make_button(jog, lang.clear_span, 100, 34, on_motor, (void *)6);
  lv_obj_set_pos(clear_span, 0, 0);
  lv_obj_t *home = make_button(jog, lang.home, 100, 34, on_motor, (void *)0);
  lv_obj_set_pos(home, 0, 40);
  lv_obj_t *span = make_button(jog, lang.home_x2, 100, 34, on_motor, (void *)4);
  lv_obj_set_pos(span, 0, 80);
  lv_obj_t *up = make_button(jog, lang.up, 100, 34, nullptr, nullptr);
  lv_obj_set_pos(up, 115, 0);
  lv_obj_add_event_cb(up, on_jog, LV_EVENT_PRESSED, (void *)1);
  lv_obj_add_event_cb(up, on_jog, LV_EVENT_RELEASED, (void *)1);
  lv_obj_add_event_cb(up, on_jog, LV_EVENT_PRESS_LOST, (void *)1);
  lv_obj_t *down = make_button(jog, lang.down, 100, 34, nullptr, nullptr);
  lv_obj_set_pos(down, 115, 40);
  lv_obj_add_event_cb(down, on_jog, LV_EVENT_PRESSED, (void *)2);
  lv_obj_add_event_cb(down, on_jog, LV_EVENT_RELEASED, (void *)2);
  lv_obj_add_event_cb(down, on_jog, LV_EVENT_PRESS_LOST, (void *)2);
  lv_obj_t *stop = make_button(jog, lang.stop, 100, 34, on_motor, (void *)3);
  lv_obj_set_pos(stop, 115, 80);
  lv_obj_t *all_up = make_button(jog, lang.all_up, 100, 34, nullptr, nullptr);
  lv_obj_set_pos(all_up, 230, 0);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_PRESSED, (void *)10);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_RELEASED, (void *)10);
  lv_obj_add_event_cb(all_up, on_jog_all, LV_EVENT_PRESS_LOST, (void *)10);
  lv_obj_t *all_down = make_button(jog, lang.all_down, 100, 34, nullptr,
                                   nullptr);
  lv_obj_set_pos(all_down, 230, 40);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_PRESSED, (void *)11);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_RELEASED, (void *)11);
  lv_obj_add_event_cb(all_down, on_jog_all, LV_EVENT_PRESS_LOST, (void *)11);
  lv_obj_t *disengage =
      make_button(jog, lang.disengage, 100, 34, on_motor, (void *)7);
  lv_obj_set_pos(disengage, 230, 80);

  lv_obj_t *assign = make_panel(s, 12, 216, 688, 232);
  make_label(assign, lang.assign_to_grid_position, &lv_font_ss_montserrat_14, C_MUTED);

  lv_obj_t *grid = lv_obj_create(assign);
  lv_obj_remove_style_all(grid);
  lv_obj_set_pos(grid, 0, 26);
  /* 142 px is five full tile rows (5 x 26 + 4 x 3): the viewport ends on a
   * row boundary so no tile is sliced at the border; further rows scroll. */
  lv_obj_set_size(grid, 404, 142);
  set_bg_color(grid, C_BG, 0);
  lv_obj_set_style_bg_opa(grid, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(grid, 6, 0);
  lv_obj_set_style_border_width(grid, 1, 0);
  set_border_color(grid, C_LINE, 0);
  lv_obj_set_scroll_dir(grid, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(grid, LV_SCROLLBAR_MODE_ACTIVE);
  s_motor_grid = grid;
  s_motor_canvas = lv_canvas_create(grid);
  s_motor_draw_buf =
      lv_draw_buf_create(404, 345, LV_COLOR_FORMAT_RGB565, 0);
  if (s_motor_draw_buf != nullptr) {
    lv_canvas_set_draw_buf(s_motor_canvas, s_motor_draw_buf);
    lv_obj_set_pos(s_motor_canvas, 0, 0);
    lv_obj_set_size(s_motor_canvas, 404, 345);
    lv_obj_clear_flag(s_motor_canvas, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_motor_canvas, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_motor_canvas, on_motor_canvas, LV_EVENT_CLICKED,
                        nullptr);
  } else {
    lv_obj_delete(s_motor_canvas);
    s_motor_canvas = nullptr;
  }
  s_motor_canvas_hash = 0;
  s_motor_cols = 0;
  s_motor_rows = 0;
  add_scroll_buttons(assign, grid, 0, 176, 52, 24, 8, false);

  lv_obj_t *pos_lbl = make_label(assign, lang.position, &lv_font_ss_montserrat_12,
                                 C_MUTED);
  lv_obj_set_pos(pos_lbl, 420, 12);
  s_motor_assign_pos = make_label(assign, "0", &lv_font_ss_montserrat_28, C_TEXT);
  lv_obj_set_pos(s_motor_assign_pos, 420, 26);
  s_motor_result = make_label(assign, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_motor_result, 420, 72);
  lv_label_set_long_mode(s_motor_result, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(s_motor_result, 236);
  lv_obj_t *set = make_button(assign, lang.assign, 236, 40, on_assign, nullptr);
  lv_obj_set_pos(set, 420, 134);
  lv_obj_t *unset = make_button(assign, lang.unassign, 236, 40, on_unassign,
                                nullptr);
  lv_obj_set_pos(unset, 420, 178);
}

void rebuild_motor_grid(int cols, int rows) {
  if (cols == s_motor_cols && rows == s_motor_rows) return;
  s_motor_cols = cols;
  s_motor_rows = rows;

  if (s_motor_canvas != nullptr) {
    s_motor_canvas_hash = 0;
    return;
  }
  lv_obj_clean(s_motor_grid);
  for (int i = 0; i < UI_MAX_POSITIONS; ++i) {
    s_motor_cells[i] = nullptr;
    s_motor_cell_bg_valid[i] = false;
  }
  if (cols < 1 || rows < 1) return;

  const int gap = 3;
  const int cw = 36;
  const int ch = 26;
  const int gw = cols * cw + (cols - 1) * gap;
  const int x0 = (404 - gw) / 2;
  const int cap = cols * rows;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const int pos = r * cols + c;
      if (pos >= cap) continue;
      /* Plain clickable object, not an lv_button: the motor screen draws 120
       * of these and the button class adds state styles that dominate the
       * redraw time. */
      lv_obj_t *cell = lv_obj_create(s_motor_grid);
      lv_obj_set_pos(cell, x0 + c * (cw + gap), r * (ch + gap));
      lv_obj_set_size(cell, cw, ch);
      lv_obj_set_style_radius(cell, 3, 0);
      set_bg_color(cell, C_OFF, 0);
      lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
      set_bg_color(cell, C_ACCENT, LV_STATE_PRESSED);
      lv_obj_set_style_border_width(cell, 1, 0);
      set_border_color(cell, C_LINE, 0);
      lv_obj_set_style_pad_all(cell, 0, 0);
      lv_obj_clear_flag(cell, LV_OBJ_FLAG_SCROLLABLE);
      lv_obj_add_flag(cell, LV_OBJ_FLAG_CLICKABLE);
      lv_obj_add_event_cb(cell, on_motor_pos, LV_EVENT_CLICKED,
                          (void *)(intptr_t)pos);
      lv_obj_t *l = lv_label_create(cell);
      set_label_text_fmt(l, "%d", pos);
      lv_obj_set_style_text_font(l, &lv_font_ss_montserrat_12, 0);
      lv_obj_center(l);
      s_motor_cells[pos] = cell;
    }
  }
}

void build_config(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_CONFIG];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.test_config, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  lv_obj_t *hint = make_label(head, lang.hint_saved_spiffs, &lv_font_ss_montserrat_12,
                              C_MUTED);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *grid = make_panel(s, 12, 64, 332, 178);
  make_label(grid, lang.grid_size, &lv_font_ss_montserrat_14, C_MUTED);

  lv_obj_t *cols_lbl = make_label(grid, lang.columns, &lv_font_ss_montserrat_12,
                                  C_MUTED);
  lv_obj_set_pos(cols_lbl, 0, 38);
  lv_obj_t *cm = make_button(grid, "-", 42, 36, on_grid_minus, nullptr);
  lv_obj_set_pos(cm, 96, 30);
  s_cfg_cols = make_label(grid, "10", &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_set_width(s_cfg_cols, 88);
  lv_obj_set_style_text_align(s_cfg_cols, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_cols, 150, 32);
  make_value_editable(s_cfg_cols, PC_NUM_GRID_COLS);
  lv_obj_t *cp = make_button(grid, "+", 42, 36, on_grid_plus, nullptr);
  lv_obj_set_pos(cp, 250, 30);

  lv_obj_t *rows_lbl = make_label(grid, lang.rows, &lv_font_ss_montserrat_12,
                                  C_MUTED);
  lv_obj_set_pos(rows_lbl, 0, 76);
  lv_obj_t *rm = make_button(grid, "-", 42, 36, on_rows_minus, nullptr);
  lv_obj_set_pos(rm, 96, 68);
  s_cfg_rows = make_label(grid, "12", &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_set_width(s_cfg_rows, 88);
  lv_obj_set_style_text_align(s_cfg_rows, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_rows, 150, 70);
  make_value_editable(s_cfg_rows, PC_NUM_GRID_ROWS);
  lv_obj_t *rp = make_button(grid, "+", 42, 36, on_rows_plus, nullptr);
  lv_obj_set_pos(rp, 250, 68);

  lv_obj_t *presets = make_label(grid, lang.presets, &lv_font_ss_montserrat_12,
                                 C_MUTED);
  lv_obj_set_pos(presets, 0, 112);
  lv_obj_t *p10 = make_button(grid, "10 x 10", 100, 30, on_preset_10x10,
                              nullptr);
  lv_obj_set_pos(p10, 0, 128);
  lv_obj_t *p12 = make_button(grid, "10 x 12", 100, 30, on_preset_10x12,
                              nullptr);
  lv_obj_set_pos(p12, 108, 128);

  lv_obj_t *test = make_panel(s, 356, 64, 344, 178);
  make_label(test, lang.commissioning_test_run, &lv_font_ss_montserrat_14, C_MUTED);
  static const struct {
    const char *label;
    int y;
  } rows_ui[3] = {{lang.drop_mm, 26}, {lang.speed_mm_s, 58}, {lang.gap_ms, 90}};
  lv_obj_t *drop_lbl = make_label(test, rows_ui[0].label,
                                  &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(drop_lbl, 0, rows_ui[0].y + 4);
  lv_obj_t *dm = make_button(test, "-", 40, 30, on_drop_minus, nullptr);
  lv_obj_set_pos(dm, 96, rows_ui[0].y);
  s_cfg_drop = make_label(test, "100", &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_cfg_drop, 88);
  lv_obj_set_style_text_align(s_cfg_drop, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_drop, 144, rows_ui[0].y + 2);
  make_value_editable(s_cfg_drop, PC_NUM_TEST_DROP);
  lv_obj_t *dp = make_button(test, "+", 40, 30, on_drop_plus, nullptr);
  lv_obj_set_pos(dp, 240, rows_ui[0].y);

  lv_obj_t *speed_lbl = make_label(test, rows_ui[1].label,
                                   &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(speed_lbl, 0, rows_ui[1].y + 4);
  lv_obj_t *sm = make_button(test, "-", 40, 30, on_speed_minus, nullptr);
  lv_obj_set_pos(sm, 96, rows_ui[1].y);
  s_cfg_speed = make_label(test, "20", &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_cfg_speed, 88);
  lv_obj_set_style_text_align(s_cfg_speed, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_speed, 144, rows_ui[1].y + 2);
  make_value_editable(s_cfg_speed, PC_NUM_TEST_SPEED);
  lv_obj_t *sp = make_button(test, "+", 40, 30, on_speed_plus, nullptr);
  lv_obj_set_pos(sp, 240, rows_ui[1].y);

  lv_obj_t *gap_lbl = make_label(test, rows_ui[2].label,
                                 &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(gap_lbl, 0, rows_ui[2].y + 4);
  lv_obj_t *gm = make_button(test, "-", 40, 30, on_delay_minus, nullptr);
  lv_obj_set_pos(gm, 96, rows_ui[2].y);
  s_cfg_delay = make_label(test, "300", &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_cfg_delay, 88);
  lv_obj_set_style_text_align(s_cfg_delay, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_delay, 144, rows_ui[2].y + 2);
  make_value_editable(s_cfg_delay, PC_NUM_TEST_GAP);
  lv_obj_t *gp = make_button(test, "+", 40, 30, on_delay_plus, nullptr);
  lv_obj_set_pos(gp, 240, rows_ui[2].y);

  s_cfg_serp = make_button(test, lang.serpentine_on, 190, 30, on_serp, nullptr);
  lv_obj_set_pos(s_cfg_serp, 0, 124);
  lv_obj_set_style_text_font(lv_obj_get_child(s_cfg_serp, 0),
                             &lv_font_ss_montserrat_12, 0);

  lv_obj_t *actions = make_panel(s, 12, 250, 688, 180);
  lv_obj_t *save = make_button(actions, lang.save_to_spiffs, 180, 42, on_save,
                               nullptr);
  lv_obj_set_pos(save, 8, 8);
  lv_obj_t *reset = make_button(actions, lang.reset_defaults, 212, 42, on_reset,
                                nullptr);
  lv_obj_set_pos(reset, 196, 8);
  lv_obj_t *clear = make_button(actions, lang.clear_mapping, 160, 42, on_clear_map,
                                nullptr);
  lv_obj_set_pos(clear, 416, 8);
  s_cfg_status = make_label(actions, "", &lv_font_ss_montserrat_12, C_MUTED);
  /* The it "MODIFICHE NON SALVATE" needs ~200 px; the old right-hand slot
   * (548, 22) clipped it at the screen edge (audit: config_it). */
  lv_obj_set_pos(s_cfg_status, 300, 98);
  lv_obj_set_width(s_cfg_status, 360);
  lv_obj_t *test_head = make_label(actions, lang.commissioning_test,
                                   &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(test_head, 8, 62);
  lv_obj_t *run = make_button(actions, lang.run_test, 140, 40, on_test_start,
                              nullptr);
  lv_obj_set_pos(run, 8, 84);
  lv_obj_t *stop = make_button(actions, lang.stop_test, 120, 40, on_test_stop,
                               nullptr);
  lv_obj_set_pos(stop, 156, 84);

  lv_obj_t *drum_lbl = make_label(actions, lang.drum_circ_mm,
                                  &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(drum_lbl, 8, 140);
  lv_obj_t *drm = make_button(actions, "-", 40, 30, on_drum_minus, nullptr);
  lv_obj_set_pos(drm, 150, 132);
  s_cfg_drum = make_label(actions, lang.default_value, &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_cfg_drum, 96);
  lv_obj_set_style_text_align(s_cfg_drum, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_cfg_drum, 196, 134);
  make_value_editable(s_cfg_drum, PC_NUM_DRUM);
  lv_obj_t *drp = make_button(actions, "+", 40, 30, on_drum_plus, nullptr);
  lv_obj_set_pos(drp, 300, 132);
  /* Mixed spools are common (c30/c50/c80); typing 30.0 with 1 mm steps from
   * the 40 mm default is not practical.  Presets cover the bench spools. */
  const uint16_t drum_presets[] = {300, 500, 800};
  const char *drum_labels[] = {"30", "50", "80"};
  for (int i = 0; i < 3; ++i) {
    lv_obj_t *b = make_button(actions, drum_labels[i], 56, 30,
                              on_drum_preset,
                              (void *)(intptr_t)drum_presets[i]);
    lv_obj_set_pos(b, 356 + i * 64, 132);
  }
}

static lv_obj_t *motion_row(lv_obj_t *parent, int y, const char *label,
                            int field) {
  lv_obj_t *l = make_label(parent, label, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(l, 0, y + 4);
  lv_obj_set_width(l, 104);
  lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
  lv_obj_t *minus = make_button(parent, "-", 34, 26, on_motion_step,
                                (void *)(intptr_t)(field << 1));
  lv_obj_set_pos(minus, 106, y);
  s_motion_val[field] = make_label(parent, "0", &lv_font_ss_montserrat_14,
                                   C_TEXT);
  lv_obj_set_width(s_motion_val[field], 76);
  lv_obj_set_style_text_align(s_motion_val[field], LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_motion_val[field], 144, y + 3);
  make_value_editable(s_motion_val[field], (pc_num_field_t)field);
  lv_obj_t *plus = make_button(parent, "+", 34, 26, on_motion_step,
                               (void *)(intptr_t)((field << 1) | 1));
  lv_obj_set_pos(plus, 224, y);
  return l;
}

void build_motion(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_MOTION];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.motion_title,
                               &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  lv_obj_t *hint = make_label(head, lang.hint_motion,
                              &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *lim = make_panel(s, 12, 64, 332, 178);
  make_label(lim, lang.motion_limits, &lv_font_ss_montserrat_14, C_MUTED);
  motion_row(lim, 22, lang.drum_circ_mm, UI_MOTION_DRUM);
  motion_row(lim, 54, lang.v_max, UI_MOTION_V_MAX);
  motion_row(lim, 86, lang.a_max, UI_MOTION_A_MAX);
  motion_row(lim, 118, lang.max_steps, UI_MOTION_MAX_STEPS);

  lv_obj_t *home = make_panel(s, 356, 64, 344, 178);
  make_label(home, lang.homing_title, &lv_font_ss_montserrat_14, C_MUTED);
  motion_row(home, 18, lang.pre_down, UI_MOTION_HOME_PRE);
  motion_row(home, 46, lang.crawl, UI_MOTION_HOME_CRAWL);
  motion_row(home, 74, lang.crawl_speed, UI_MOTION_HOME_CRAWL_SPEED);
  motion_row(home, 102, lang.post_down, UI_MOTION_HOME_POST);
  motion_row(home, 130, lang.pos0, UI_MOTION_HOME_POS0);

  lv_obj_t *jog = make_panel(s, 12, 250, 688, 180);
  make_label(jog, lang.jog_title, &lv_font_ss_montserrat_14, C_MUTED);
  motion_row(jog, 28, lang.jog_margin, UI_MOTION_JOG_MARGIN);
  motion_row(jog, 58, lang.jog_dist, UI_MOTION_JOG_DIST);
  motion_row(jog, 88, lang.jog_speed, UI_MOTION_JOG_SPEED);
  motion_row(jog, 118, lang.move_ms, UI_MOTION_MOVE_MS);
  lv_obj_t *derived = make_label(jog, lang.motion_derived,
                                 &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(derived, 356, 14);
  for (int i = 0; i < 4; ++i) {
    s_motion_derived[i] = make_label(jog, "--",
                                     &lv_font_ss_montserrat_14, C_TEXT);
    lv_obj_set_pos(s_motion_derived[i], 356, 36 + i * 22);
  }
  lv_obj_t *save = make_button(jog, lang.save_to_spiffs, 150, 34, on_save,
                               nullptr);
  lv_obj_set_pos(save, 300, 132);
  /* The it label "RIPRISTINA PREDEFINITI" needs ~202 px at font 14; the
   * old 176 px slot clipped it at the card edge (audit: motion_it). */
  lv_obj_t *reset = make_button(jog, lang.reset_defaults, 212, 34, on_reset,
                                nullptr);
  lv_obj_set_pos(reset, 456, 132);
}

void build_log(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_LOG];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SERVICE);
  lv_obj_t *title = make_label(head, lang.log, &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  lv_obj_t *clear = make_button(head, lang.clear, 100, 36, on_log_clear, nullptr);
  lv_obj_align(clear, LV_ALIGN_RIGHT_MID, -12, 0);
  s_log_status = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_log_status, LV_ALIGN_LEFT_MID, 120, 0);

  s_log_text = lv_textarea_create(s);
  lv_obj_set_pos(s_log_text, 12, 64);
  lv_obj_set_size(s_log_text, 624, 380);
  lv_textarea_set_text(s_log_text, "");
  set_bg_color(s_log_text, C_PANEL, 0);
  lv_obj_set_style_bg_opa(s_log_text, LV_OPA_COVER, 0);
  set_text_color(s_log_text, C_TEXT, 0);
  lv_obj_set_style_text_font(s_log_text, &lv_font_ss_montserrat_12, 0);
  lv_obj_set_style_pad_left(s_log_text, 8, 0);
  lv_obj_set_style_pad_top(s_log_text, 8, 0);
  set_border_color(s_log_text, C_LINE, 0);
  lv_obj_set_style_border_width(s_log_text, 1, 0);
  lv_obj_clear_flag(s_log_text, LV_OBJ_FLAG_CLICKABLE);
  add_scroll_buttons(s, s_log_text, 644, 196, 48, 48, 18, true);
}

void build_can(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_CAN];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SERVICE);
  lv_obj_t *title = make_label(head, lang.can_scope, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  s_can_bus = make_label(head, lang.bus_dash, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_can_bus, LV_ALIGN_LEFT_MID, 196, 0);
  s_can_summary = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_can_summary, LV_ALIGN_LEFT_MID, 272, 0);
  lv_obj_t *clear = make_button(head, lang.clear, 100, 36, on_can_clear, nullptr);
  lv_obj_align(clear, LV_ALIGN_RIGHT_MID, -12, 0);

  /* Fixed label columns. A proportional font cannot keep space-padded
   * columns aligned, so every field has its own x and the rows are a small
   * pool of labels that is refilled from the first visible entry. */
  const lv_font_t *can_font = &lv_font_ss_montserrat_16;
  lv_obj_t *header = make_panel(s, 12, 62, 624, 32);
  lv_obj_set_style_pad_all(header, 0, 0);
  set_bg_color(header, C_PANEL2, 0);
  lv_obj_t *h_id = make_label(header, "ID", can_font, C_MUTED);
  lv_obj_set_pos(h_id, kCanIdX, 5);
  lv_obj_t *h_type = make_label(header, "TYPE", can_font, C_MUTED);
  lv_obj_set_pos(h_type, kCanTypeX, 5);
  lv_obj_t *h_cnt = make_label(header, "CNT", can_font, C_MUTED);
  lv_obj_set_width(h_cnt, kCanCntW);
  lv_obj_set_style_text_align(h_cnt, LV_TEXT_ALIGN_RIGHT, 0);
  lv_obj_set_pos(h_cnt, kCanCntX, 5);
  lv_obj_t *h_data = make_label(header, "DATA", can_font, C_MUTED);
  lv_obj_set_pos(h_data, kCanDataX, 5);

  lv_obj_t *body = lv_obj_create(s);
  lv_obj_remove_style_all(body);
  lv_obj_set_pos(body, 12, 98);
  lv_obj_set_size(body, 624, 346);
  set_bg_color(body, C_PANEL, 0);
  lv_obj_set_style_bg_opa(body, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(body, 6, 0);
  lv_obj_set_style_border_width(body, 1, 0);
  set_border_color(body, C_LINE, 0);
  lv_obj_clear_flag(body, LV_OBJ_FLAG_SCROLLABLE);

  s_can_empty = make_label(body, lang.can_no_frames, can_font, C_MUTED);
  lv_obj_align(s_can_empty, LV_ALIGN_CENTER, 0, 0);
  lv_obj_add_flag(s_can_empty, LV_OBJ_FLAG_HIDDEN);

  for (int i = 0; i < kCanRows; ++i) {
    const int y = 4 + i * kCanRowH;
    s_can_row_id[i] = make_label(body, "", can_font, C_TEXT);
    lv_obj_set_pos(s_can_row_id[i], kCanIdX, y);
    s_can_row_type[i] = make_label(body, "", can_font, C_MUTED);
    lv_obj_set_pos(s_can_row_type[i], kCanTypeX, y);
    s_can_row_cnt[i] = make_label(body, "", can_font, C_TEXT);
    lv_obj_set_width(s_can_row_cnt[i], kCanCntW);
    lv_obj_set_style_text_align(s_can_row_cnt[i], LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(s_can_row_cnt[i], kCanCntX, y);
    s_can_row_data[i] = make_label(body, "", can_font, C_TEXT);
    lv_obj_set_pos(s_can_row_data[i], kCanDataX, y);
    lv_obj_add_flag(s_can_row_id[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_can_row_type[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_can_row_cnt[i], LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_can_row_data[i], LV_OBJ_FLAG_HIDDEN);
  }
  s_can_first = 0;

  lv_obj_t *up = make_button(s, LV_SYMBOL_UP, 48, 48, on_can_page_up, nullptr);
  lv_obj_set_pos(up, 644, 196);
  lv_obj_t *down = make_button(s, LV_SYMBOL_DOWN, 48, 48, on_can_page_down,
                               nullptr);
  lv_obj_set_pos(down, 644, 262);
}

void build_upgrade(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_UPGRADE];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SERVICE);
  lv_obj_t *title = make_label(head, lang.firmware_title, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  s_upgrade_summary = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_upgrade_summary, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *controls = make_panel(s, 12, 120, 688, 84);
  lv_obj_t *query = make_button(controls, lang.query_all, 116, 40,
                                on_version_query, nullptr);
  lv_obj_set_pos(query, 8, 0);
  /* The it "AGGIORNA TUTTI OBSOLETI" needs ~220 px at font 14; the old
   * 200 px slot clipped it at the button edge (audit: upgrade_it). */
  lv_obj_t *all = make_button(controls, lang.upgrade_all_outdated, 224, 40,
                              on_upgrade_all, nullptr);
  lv_obj_set_pos(all, 132, 0);
  lv_obj_t *sel = make_button(controls, lang.upgrade_selected, 180, 40,
                              on_upgrade_start, nullptr);
  s_upgrade_selected = sel;
  set_bg_color(sel, C_ACCENT, 0);
  set_border_color(sel, C_ACCENT, 0);
  lv_obj_set_pos(sel, 364, 0);
  s_upgrade_stop = make_button(controls, lang.stop, 80, 40, on_upgrade_stop,
                               nullptr);
  lv_obj_set_pos(s_upgrade_stop, 552, 0);
  s_upgrade_status = make_label(controls, lang.state_idle, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_upgrade_status, 8, 44);
  lv_label_set_long_mode(s_upgrade_status, LV_LABEL_LONG_CLIP);
  lv_obj_set_width(s_upgrade_status, 400);
  s_upgrade_progress = lv_bar_create(controls);
  lv_obj_set_pos(s_upgrade_progress, 416, 46);
  lv_obj_set_size(s_upgrade_progress, 240, 8);
  lv_bar_set_range(s_upgrade_progress, 0, 100);
  set_bar_value(s_upgrade_progress, 0, LV_ANIM_OFF);
  set_bg_color(s_upgrade_progress, C_OFF, 0);
  set_bg_color(s_upgrade_progress, C_ACCENT, LV_PART_INDICATOR);
  lv_obj_set_style_radius(s_upgrade_progress, 4, 0);
  lv_obj_set_style_radius(s_upgrade_progress, 4, LV_PART_INDICATOR);

  /* One row for both firmware sources: the panel image on SD and the
   * GitHub release.  A panel update belongs here, with the node image,
   * not under SYSTEM. */
  lv_obj_t *src = make_panel(s, 12, 62, 688, 52);
  lv_obj_set_style_pad_all(src, 8, 0);
  lv_obj_t *pl = make_label(src, "PANEL", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(pl, 0, 10);
  s_upg_panel_update = make_button(src, lang.from_sd, 88, 28, on_panel_update,
                                   nullptr);
  lv_obj_set_pos(s_upg_panel_update, 44, 0);
  lv_obj_set_style_text_font(s_upg_panel_update, &lv_font_ss_montserrat_12, 0);
  s_upg_panel_status = make_label(src, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_upg_panel_status, 138, 6);
  lv_obj_set_width(s_upg_panel_status, 156);
  lv_label_set_long_mode(s_upg_panel_status, LV_LABEL_LONG_CLIP);

  lv_obj_t *gl = make_label(src, "GITHUB", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(gl, 304, 10);
  s_upg_github_check = make_button(src, lang.check, 64, 28, on_github_check,
                                   nullptr);
  lv_obj_set_pos(s_upg_github_check, 356, 0);
  lv_obj_set_style_text_font(s_upg_github_check, &lv_font_ss_montserrat_12, 0);
  s_upg_github_install = make_button(src, lang.install, 70, 28, on_github_install,
                                     nullptr);
  lv_obj_set_pos(s_upg_github_install, 426, 0);
  lv_obj_set_style_text_font(s_upg_github_install, &lv_font_ss_montserrat_12, 0);
  s_upg_github_status = make_label(src, lang.not_queried,
                                   &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_upg_github_status, 502, 6);
  lv_obj_set_width(s_upg_github_status, 166);
  lv_label_set_long_mode(s_upg_github_status, LV_LABEL_LONG_CLIP);

  /* 30 tiles on one page: 6 columns by 5 rows, no second page and no
   * scrolling list (firmware_release_whitepaper.md §4.10). */
  lv_obj_t *tiles = lv_obj_create(s);
  lv_obj_remove_style_all(tiles);
  lv_obj_set_pos(tiles, 12, 208);
  lv_obj_set_size(tiles, 688, 226);
  lv_obj_set_style_bg_opa(tiles, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(tiles, LV_OBJ_FLAG_SCROLLABLE);
  s_upgrade_tiles = tiles;
  s_upgrade_shown_hash = 0;
}

/* Board overview: 30 tiles, four per-axis flags. The panel drives HOME ALL
 * one axis at a time; the Fly never homes a mask by itself. */
static const char *pose_name(int index) {
  switch (index) {
    case 0: return lang.pose_all_zero;
    case 1: return lang.pose_all_mid;
    case 2: return lang.pose_all_end;
    case 3: return lang.pose_tilted_plane;
    case 4: return lang.pose_centre_peak;
    case 5: return lang.pose_sine_xy;
    default: return "";
  }
}

void on_pose_row(lv_event_t *e) {
  const int index = (int)(intptr_t)lv_event_get_user_data(e);
  if (index < 0 || index >= 6) return;
  s_pose_selected = index;
  if (s_snap != nullptr) ui_update(s_snap);
}

void on_pose_run(lv_event_t *e) {
  (void)e;
  if (s_actions.pose_run != nullptr)
    s_actions.pose_run(s_pose_selected, s_pose_transition_ms);
}

void on_pose_stop(lv_event_t *e) {
  (void)e;
  if (s_actions.pose_stop != nullptr) s_actions.pose_stop();
}

void on_pose_step(lv_event_t *e) {
  const int dir = (int)(intptr_t)lv_event_get_user_data(e);
  int v = (int)s_pose_transition_ms + dir * 100;
  if (v < 100) v = 100;
  if (v > 60000) v = 60000;
  s_pose_transition_ms = (uint16_t)v;
  if (s_snap != nullptr) ui_update(s_snap);
}

void build_pose(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_POSE];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.pose_title,
                               &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  lv_obj_t *hint = make_label(head, lang.hint_pose,
                              &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *list = make_panel(s, 12, 64, 332, 320);
  lv_obj_set_style_pad_all(list, 8, 0);
  for (int i = 0; i < 6; ++i) {
    lv_obj_t *b = make_button(list, pose_name(i), 316, 44, on_pose_row,
                              (void *)(intptr_t)i);
    s_pose_row_btn[i] = b;
    lv_obj_set_pos(b, 0, i * 50);
    lv_obj_set_style_text_font(lv_obj_get_child(b, 0),
                               &lv_font_ss_montserrat_14, 0);
  }

  lv_obj_t *right = make_panel(s, 356, 64, 344, 320);
  lv_obj_t *tr = make_label(right, lang.pose_transition,
                            &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(tr, 0, 0);
  lv_obj_t *minus = make_button(right, "-", 40, 34, on_pose_step, (void *)-1);
  lv_obj_set_pos(minus, 0, 22);
  s_pose_val = make_label(right, "4000", &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_width(s_pose_val, 120);
  lv_obj_set_style_text_align(s_pose_val, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(s_pose_val, 48, 28);
  make_value_editable(s_pose_val, PC_NUM_POSE_MS);
  lv_obj_t *plus = make_button(right, "+", 40, 34, on_pose_step, (void *)1);
  lv_obj_set_pos(plus, 176, 22);
  s_pose_run_btn = make_button(right, lang.pose_run, 160, 44, on_pose_run,
                               nullptr);
  set_bg_color(s_pose_run_btn, C_ACCENT, 0);
  set_border_color(s_pose_run_btn, C_ACCENT, 0);
  lv_obj_set_pos(s_pose_run_btn, 0, 76);
  s_pose_stop_btn = make_button(right, lang.stop, 120, 44, on_pose_stop,
                                nullptr);
  set_bg_color(s_pose_stop_btn, C_ERR, 0);
  set_border_color(s_pose_stop_btn, C_ERR, 0);
  lv_obj_set_pos(s_pose_stop_btn, 176, 76);
  s_pose_status = make_label(right, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_pose_status, 0, 140);
  lv_obj_set_width(s_pose_status, 316);
  lv_label_set_long_mode(s_pose_status, LV_LABEL_LONG_WRAP);
}

void build_home_all(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_HOME_ALL];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SETUP);
  lv_obj_t *title = make_label(head, lang.axis_home, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  s_home_summary = make_label(head, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_home_summary, LV_ALIGN_RIGHT_MID, -12, 0);

  lv_obj_t *controls = make_panel(s, 12, 62, 688, 76);
  s_home_start = make_button(controls, lang.home_all, 150, 40, on_home_all,
                             nullptr);
  lv_obj_set_pos(s_home_start, 8, 0);
  s_home_start_x2 = make_button(controls, lang.home_all_x2, 170, 40,
                                on_home_all_x2, nullptr);
  lv_obj_set_pos(s_home_start_x2, 166, 0);
  s_home_stop = make_button(controls, lang.stop, 90, 40, on_home_all_stop,
                            nullptr);
  set_bg_color(s_home_stop, C_ERR, 0);
  set_border_color(s_home_stop, C_ERR, 0);
  lv_obj_set_pos(s_home_stop, 344, 0);
  lv_obj_t *pon = make_button(controls, lang.pwr_on, 92, 40, on_motor_power,
                              (void *)(intptr_t)1);
  lv_obj_set_pos(pon, 442, 0);
  lv_obj_t *poff = make_button(controls, lang.pwr_off, 100, 40, on_motor_power,
                               (void *)(intptr_t)0);
  lv_obj_set_pos(poff, 540, 0);
  s_home_status = make_label(controls, lang.state_idle, &lv_font_ss_montserrat_12,
                             C_MUTED);
  lv_obj_set_pos(s_home_status, 8, 46);
  lv_obj_set_width(s_home_status, 640);
  lv_label_set_long_mode(s_home_status, LV_LABEL_LONG_CLIP);

  lv_obj_t *tiles = lv_obj_create(s);
  lv_obj_remove_style_all(tiles);
  lv_obj_set_pos(tiles, 12, 146);
  lv_obj_set_size(tiles, 688, 306);
  lv_obj_set_style_bg_opa(tiles, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(tiles, LV_OBJ_FLAG_SCROLLABLE);
  s_home_tiles = tiles;
  s_home_shown_hash = 0;
}

void build_wifi(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_WIFI];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_label(head, lang.network, &lv_font_ss_montserrat_20, C_TEXT);
  s_wifi_status = make_label(head, lang.off, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(s_wifi_status, LV_ALIGN_RIGHT_MID, -12, 0);
  lv_obj_set_width(s_wifi_status, 420);
  lv_obj_set_style_text_align(s_wifi_status, LV_TEXT_ALIGN_RIGHT, 0);

  lv_obj_t *mode = make_panel(s, 12, 62, 688, 64);
  make_label(mode, lang.mode, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(lv_obj_get_child(mode, 0), 0, 8);
  /* lang-08: the buttons start at x=96 so the Italian "MODALITÀ" label
   * (67 px) never runs under the OFF button (audit: wifi). */
  s_wifi_mode_off = make_button(mode, lang.off, 86, 30, on_wifi_off, nullptr);
  lv_obj_set_pos(s_wifi_mode_off, 96, 2);
  s_wifi_mode_connect = make_button(mode, lang.connect, 116, 30, on_wifi_join,
                                    nullptr);
  lv_obj_set_pos(s_wifi_mode_connect, 188, 2);
  s_wifi_mode_ap = make_button(mode, lang.ap, 76, 30, on_wifi_ap, nullptr);
  lv_obj_set_pos(s_wifi_mode_ap, 310, 2);
  lv_obj_t *mode_hint = make_label(
      mode, lang.hint_wifi_mode,
      &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(mode_hint, 402, 7);
  lv_obj_set_width(mode_hint, 250);

  lv_obj_t *list = make_panel(s, 12, 132, 300, 312);
  s_wifi_list_panel = list;
  s_wifi_list_title = make_label(list, lang.networks, &lv_font_ss_montserrat_14,
                                 C_MUTED);
  s_wifi_scan_btn = make_button(list, lang.scan, 92, 30, on_wifi_scan, nullptr);
  lv_obj_set_pos(s_wifi_scan_btn, 184, -2);
  s_wifi_list = lv_obj_create(list);
  lv_obj_remove_style_all(s_wifi_list);
  lv_obj_set_pos(s_wifi_list, 0, 32);
  lv_obj_set_size(s_wifi_list, 276, 244);
  lv_obj_set_style_bg_opa(s_wifi_list, LV_OPA_TRANSP, 0);
  lv_obj_set_style_pad_row(s_wifi_list, 4, 0);
  lv_obj_set_flex_flow(s_wifi_list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(s_wifi_list, LV_DIR_VER);
  lv_obj_set_scrollbar_mode(s_wifi_list, LV_SCROLLBAR_MODE_ON);
  set_bg_color(s_wifi_list, C_LINE, LV_PART_SCROLLBAR);
  lv_obj_set_style_bg_opa(s_wifi_list, LV_OPA_COVER, LV_PART_SCROLLBAR);
  lv_obj_set_style_width(s_wifi_list, 4, LV_PART_SCROLLBAR);
  lv_obj_set_style_radius(s_wifi_list, 2, LV_PART_SCROLLBAR);

  lv_obj_t *right = make_panel(s, 324, 132, 364, 184);
  s_wifi_connect_panel = right;
  make_label(right, lang.selected, &lv_font_ss_montserrat_12, C_MUTED);
  /* lang-08: the Italian "SELEZIONATA" label is 87 px, so the SSID starts
   * at x=100 instead of x=80 (audit: wifi_connected/wifi_off). */
  s_wifi_selected = make_label(right, "--", &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(s_wifi_selected, 100, 0);
  lv_obj_set_width(s_wifi_selected, 210);
  lv_label_set_long_mode(s_wifi_selected, LV_LABEL_LONG_CLIP);

  lv_obj_t *pass_lbl = make_label(right, lang.password, &lv_font_ss_montserrat_12,
                                  C_MUTED);
  lv_obj_set_pos(pass_lbl, 0, 30);
  s_wifi_pass = lv_textarea_create(right);
  lv_obj_set_pos(s_wifi_pass, 0, 48);
  lv_obj_set_size(s_wifi_pass, 264, 40);
  lv_textarea_set_one_line(s_wifi_pass, true);
  lv_textarea_set_password_mode(s_wifi_pass, true);
  lv_textarea_set_placeholder_text(s_wifi_pass, lang.key_wifi_password);
  /* lang-07: the placeholder is a table string; re-apply it on a switch. */
  lang_rec(s_wifi_pass, lang.key_wifi_password);
  lv_obj_add_event_cb(s_wifi_pass, on_wifi_pass_focus, LV_EVENT_FOCUSED, nullptr);
  lv_obj_add_event_cb(s_wifi_pass, on_wifi_pass_focus, LV_EVENT_CLICKED, nullptr);
  /* lang-08: the Italian "TASTIERA" label is 60 px; the 68-px button with a
   * 4-px margin each side keeps it inside the 340-px panel content width
   * (textarea 264 + 8-px gap + 68). */
  lv_obj_t *kbd = make_button(right, lang.key, 68, 40, on_wifi_pass_focus,
                              nullptr);
  lv_obj_set_pos(kbd, 272, 48);
  lv_obj_set_style_text_font(kbd, &lv_font_ss_montserrat_12, 0);
  s_wifi_connect = make_button(right, lang.connect, 170, 40, on_wifi_join, nullptr);
  lv_obj_set_pos(s_wifi_connect, 0, 102);
  s_wifi_connect_hint = make_label(
      right, lang.hint_wifi_no_selection, &lv_font_ss_montserrat_12,
      C_MUTED);
  lv_obj_set_pos(s_wifi_connect_hint, 0, 150);

  lv_obj_t *service = make_panel(s, 324, 322, 364, 122);
  s_wifi_service_panel = service;
  make_label(service, lang.service_upload, &lv_font_ss_montserrat_12, C_MUTED);
  s_wifi_service = make_button(service, lang.srv, 82, 32, on_service_toggle,
                               nullptr);
  lv_obj_set_pos(s_wifi_service, 0, 18);
  lv_obj_set_style_text_font(s_wifi_service, &lv_font_ss_montserrat_12, 0);
  s_wifi_forget = make_button(service, lang.forget, 82, 32, on_wifi_forget_btn,
                              nullptr);
  lv_obj_set_pos(s_wifi_forget, 90, 18);
  lv_obj_set_style_text_font(s_wifi_forget, &lv_font_ss_montserrat_12, 0);
  s_wifi_admin_btn = make_button(service, lang.admin, 82, 32, on_wifi_admin_focus,
                                 nullptr);
  lv_obj_set_pos(s_wifi_admin_btn, 180, 18);
  lv_obj_set_style_text_font(s_wifi_admin_btn, &lv_font_ss_montserrat_12, 0);
  s_wifi_ap_info = make_label(service, "", &lv_font_ss_montserrat_12, C_MUTED);
  /* The hint wraps inside the card: the it "COLLEGA per i download; AP per
   * il caricamento via browser." was clipped at the card edge (audit:
   * wifi_connected_it). */
  lv_obj_set_pos(s_wifi_ap_info, 0, 54);
  lv_obj_set_width(s_wifi_ap_info, 340);
  lv_label_set_long_mode(s_wifi_ap_info, LV_LABEL_LONG_WRAP);
  s_wifi_reason = make_label(service, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_wifi_reason, 0, 86);
  lv_obj_set_width(s_wifi_reason, 340);
  lv_label_set_long_mode(s_wifi_reason, LV_LABEL_LONG_WRAP);

  /* AP mode uses the full content area: join QR left, configuration centre,
   * browser QR right.  The scan/STA panels and service panel are hidden. */
  s_wifi_ap_panel = lv_obj_create(s);
  lv_obj_remove_style_all(s_wifi_ap_panel);
  lv_obj_set_pos(s_wifi_ap_panel, 12, 132);
  lv_obj_set_size(s_wifi_ap_panel, 688, 312);
  lv_obj_set_style_bg_opa(s_wifi_ap_panel, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(s_wifi_ap_panel, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(s_wifi_ap_panel, LV_OBJ_FLAG_HIDDEN);

  s_wifi_qr_card = lv_obj_create(s_wifi_ap_panel);
  lv_obj_remove_style_all(s_wifi_qr_card);
  lv_obj_set_pos(s_wifi_qr_card, 0, 0);
  lv_obj_set_size(s_wifi_qr_card, 184, 312);
  set_bg_color(s_wifi_qr_card, lv_color_white(), 0);
  lv_obj_set_style_bg_opa(s_wifi_qr_card, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(s_wifi_qr_card, 10, 0);
  lv_obj_clear_flag(s_wifi_qr_card, LV_OBJ_FLAG_SCROLLABLE);
  s_wifi_qr = lv_qrcode_create(s_wifi_qr_card);
  lv_qrcode_set_size(s_wifi_qr, 160);
  lv_qrcode_set_dark_color(s_wifi_qr, C_BG);
  lv_qrcode_set_light_color(s_wifi_qr, lv_color_white());
  lv_obj_set_pos(s_wifi_qr, 12, 8);
  lv_obj_t *join_lbl = make_label(s_wifi_qr_card, lang.join_wifi,
                                  &lv_font_ss_montserrat_14, C_BG);
  lv_obj_set_width(join_lbl, 184);
  lv_obj_set_style_text_align(join_lbl, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(join_lbl, 0, 180);
  lv_obj_t *ap_name = make_label(s_wifi_qr_card, "", &lv_font_ss_montserrat_12,
                                 C_BG);
  lv_obj_set_width(ap_name, 160);
  lv_obj_set_style_text_align(ap_name, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(ap_name, 12, 206);
  lv_label_set_long_mode(ap_name, LV_LABEL_LONG_WRAP);
  s_wifi_ap_name = ap_name;

  lv_obj_t *middle = make_panel(s_wifi_ap_panel, 196, 0, 296, 312);
  make_label(middle, lang.ap_upload, &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_t *pw = make_label(middle, lang.password, &lv_font_ss_montserrat_12,
                            C_MUTED);
  lv_obj_set_pos(pw, 0, 26);
  s_wifi_ap_key = make_label(middle, "--------", &lv_font_ss_montserrat_20,
                             C_TEXT);
  lv_obj_set_pos(s_wifi_ap_key, 0, 40);
  s_wifi_new_key_btn = make_button(middle, lang.new_key, 128, 36, on_wifi_new_key,
                                   nullptr);
  lv_obj_set_pos(s_wifi_new_key_btn, 0, 78);
  s_wifi_set_key_btn = make_button(middle, lang.set_key, 128, 36,
                                   on_wifi_set_ap_key, nullptr);
  lv_obj_set_pos(s_wifi_set_key_btn, 136, 78);
  lv_obj_t *url = make_label(middle, "http://192.168.4.1",
                             &lv_font_ss_montserrat_14, C_ACCENT);
  lv_obj_set_pos(url, 0, 126);
  lv_obj_t *help = make_label(middle,
                              lang.hint_scan,
                              &lv_font_ss_montserrat_12, C_TEXT);
  lv_obj_set_pos(help, 0, 150);
  lv_obj_set_width(help, 272);
  lv_label_set_long_mode(help, LV_LABEL_LONG_WRAP);
  s_wifi_ap_service = make_button(middle, lang.srv, 82, 36, on_service_toggle,
                                  nullptr);
  lv_obj_set_pos(s_wifi_ap_service, 0, 204);
  lv_obj_set_style_text_font(s_wifi_ap_service, &lv_font_ss_montserrat_12, 0);
  s_wifi_ap_forget = make_button(middle, lang.forget, 82, 36, on_wifi_forget_btn,
                                 nullptr);
  lv_obj_set_pos(s_wifi_ap_forget, 90, 204);
  lv_obj_set_style_text_font(s_wifi_ap_forget, &lv_font_ss_montserrat_12, 0);
  s_wifi_ap_admin = make_button(middle, lang.admin, 82, 36, on_wifi_admin_focus,
                                nullptr);
  lv_obj_set_pos(s_wifi_ap_admin, 180, 204);
  lv_obj_set_style_text_font(s_wifi_ap_admin, &lv_font_ss_montserrat_12, 0);
  s_wifi_ap_reason = make_label(middle, "", &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(s_wifi_ap_reason, 0, 252);
  lv_obj_set_width(s_wifi_ap_reason, 272);
  lv_label_set_long_mode(s_wifi_ap_reason, LV_LABEL_LONG_WRAP);

  s_wifi_url_qr_card = lv_obj_create(s_wifi_ap_panel);
  lv_obj_remove_style_all(s_wifi_url_qr_card);
  lv_obj_set_pos(s_wifi_url_qr_card, 504, 0);
  lv_obj_set_size(s_wifi_url_qr_card, 184, 312);
  set_bg_color(s_wifi_url_qr_card, lv_color_white(), 0);
  lv_obj_set_style_bg_opa(s_wifi_url_qr_card, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(s_wifi_url_qr_card, 10, 0);
  lv_obj_clear_flag(s_wifi_url_qr_card, LV_OBJ_FLAG_SCROLLABLE);
  s_wifi_url_qr = lv_qrcode_create(s_wifi_url_qr_card);
  lv_qrcode_set_size(s_wifi_url_qr, 160);
  lv_qrcode_set_dark_color(s_wifi_url_qr, C_BG);
  lv_qrcode_set_light_color(s_wifi_url_qr, lv_color_white());
  lv_obj_set_pos(s_wifi_url_qr, 12, 8);
  lv_obj_t *url_lbl = make_label(s_wifi_url_qr_card, lang.open_browser,
                                 &lv_font_ss_montserrat_14, C_BG);
  lv_obj_set_width(url_lbl, 184);
  lv_obj_set_style_text_align(url_lbl, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(url_lbl, 0, 180);
  lv_obj_t *url_hint = make_label(s_wifi_url_qr_card, "192.168.4.1",
                                  &lv_font_ss_montserrat_12, C_BG);
  lv_obj_set_width(url_hint, 184);
  lv_obj_set_style_text_align(url_hint, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_pos(url_hint, 0, 206);
  s_wifi_qr_hash = 0;
  s_wifi_url_qr_hash = 0;

  /* Full-screen entry modal.  The field and Cancel/Done buttons are above a
   * hand-built keypad so the layout is ours on the panel and in the host PNG. */
  s_wifi_modal = lv_obj_create(lv_screen_active());
  lv_obj_remove_style_all(s_wifi_modal);
  lv_obj_set_pos(s_wifi_modal, 0, 0);
  lv_obj_set_size(s_wifi_modal, kWidth, kHeight);
  set_bg_color(s_wifi_modal, C_BG, 0);
  lv_obj_set_style_bg_opa(s_wifi_modal, LV_OPA_COVER, 0);
  lv_obj_clear_flag(s_wifi_modal, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);

  s_wifi_modal_title = make_label(s_wifi_modal, lang.key_wifi_password,
                                  &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_set_pos(s_wifi_modal_title, 16, 10);

  s_wifi_modal_show_btn = make_button(s_wifi_modal, lang.show, 92, 40,
                                      on_wifi_modal_show, nullptr);
  lv_obj_set_style_text_font(s_wifi_modal_show_btn,
                             &lv_font_ss_montserrat_14, 0);
  lv_obj_set_pos(s_wifi_modal_show_btn, 470, 8);
  lv_obj_t *done = make_button(s_wifi_modal, lang.done, 92, 40, on_wifi_modal_done,
                               nullptr);
  set_bg_color(done, C_ACCENT, 0);
  set_border_color(done, C_ACCENT, 0);
  lv_obj_set_pos(done, 576, 8);
  lv_obj_t *cancel = make_button(s_wifi_modal, lang.cancel, 100, 40,
                                 on_wifi_modal_cancel, nullptr);
  lv_obj_set_pos(cancel, 684, 8);

  s_wifi_modal_ta = lv_textarea_create(s_wifi_modal);
  lv_obj_set_pos(s_wifi_modal_ta, 12, 58);
  lv_obj_set_size(s_wifi_modal_ta, 776, 56);
  lv_obj_set_style_text_font(s_wifi_modal_ta, &lv_font_ss_montserrat_20, 0);
  lv_textarea_set_one_line(s_wifi_modal_ta, true);
  lv_textarea_set_password_mode(s_wifi_modal_ta, true);
  lv_textarea_set_max_length(s_wifi_modal_ta, 63);
  lv_textarea_set_placeholder_text(s_wifi_modal_ta, lang.key_enter_password);
  /* lang-07: the placeholder is a table string; re-apply it on a switch. */
  lang_rec(s_wifi_modal_ta, lang.key_enter_password);

  s_wifi_modal_kb = lv_obj_create(s_wifi_modal);
  lv_obj_remove_style_all(s_wifi_modal_kb);
  lv_obj_set_pos(s_wifi_modal_kb, 12, 126);
  lv_obj_set_size(s_wifi_modal_kb, 776, 344);
  lv_obj_set_style_bg_opa(s_wifi_modal_kb, LV_OPA_TRANSP, 0);
  lv_obj_clear_flag(s_wifi_modal_kb, LV_OBJ_FLAG_SCROLLABLE);
  wifi_build_keypad();
  s_wifi_shown_hash = 0;
}

void build_settings(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_SETTINGS];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_back_button(head, UI_SCREEN_SERVICE);
  lv_obj_t *title = make_label(head, lang.system, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 44, 0);
  /* Language selector (lang-06): the header carries the selector on its
   * right side (the settings hint was removed to make room); the active
   * language gets the accent fill in ui_update(), like the display
   * presets.  The label sits left of the two 76-px buttons with a 12-px
   * gap; the buttons end 12 px from the panel's right inner edge. */
  s_lang_lbl = make_label(head, lang.language, &lv_font_ss_montserrat_12,
                          C_MUTED);
  lv_obj_align(s_lang_lbl, LV_ALIGN_LEFT_MID, 368, 0);
  for (int i = 0; i < LANG_COUNT; ++i) {
    const lang_t which = (lang_t)i;
    s_lang_btn[i] = make_button(head, lang_name(which), 76, 30,
                                on_language_pick,
                                (void *)(intptr_t)which);
    lv_obj_align(s_lang_btn[i], LV_ALIGN_LEFT_MID, 472 + i * 88, 0);
    center_small_button_label(s_lang_btn[i], 76, 30);
  }

  lv_obj_t *sys = make_panel(s, 12, 64, 332, 180);
  make_label(sys, lang.build, &lv_font_ss_montserrat_14, C_MUTED);
  s_set_firmware = make_kv(sys, lang.key_firmware, 30);
  s_set_boot = make_kv(sys, lang.key_boot, 52);
  s_set_uptime = make_kv(sys, lang.key_uptime, 74);
  s_set_capacity = make_kv(sys, lang.key_capacity, 96);
  s_set_ota = make_kv(sys, lang.key_last_update, 118);
  /* lang-08: the Italian "Ultimo aggiornamento" key is 141 px and would
   * run under the value column at x=116, so this row clips its key. */
  lv_obj_t *last_upd_key = lv_obj_get_child(sys, lv_obj_get_child_count(sys) - 2);
  lv_label_set_long_mode(last_upd_key, LV_LABEL_LONG_CLIP);
  lv_obj_set_width(last_upd_key, 100);
  lv_obj_set_width(s_set_ota, 190);
  lv_label_set_long_mode(s_set_ota, LV_LABEL_LONG_CLIP);
  s_set_can = make_kv(sys, "CAN", 140);

  lv_obj_t *state = make_panel(s, 356, 64, 344, 180);
  make_label(state, lang.runtime, &lv_font_ss_montserrat_14, C_MUTED);
  s_set_wifi = make_kv(state, lang.key_wifi, 30);
  s_set_ip = make_kv(state, lang.key_ip, 52);
  s_set_boards = make_kv(state, lang.key_boards, 74);
  s_set_positions = make_kv(state, lang.key_positions, 96);
  s_set_node_image = make_kv(state, lang.key_node_image, 118);
  s_set_sd = make_kv(state, lang.key_sd, 140);
  lv_obj_set_width(s_set_sd, 190);
  lv_label_set_long_mode(s_set_sd, LV_LABEL_LONG_CLIP);

  lv_obj_t *display = make_panel(s, 12, 256, 688, 188);
  make_label(display, lang.display, &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_t *display_text = make_label(display, lang.key_backlight_off_after,
                                      &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(display_text, 0, 18);
  static const uint16_t kPresets[5] = {0, 30, 60, 300, 3600};
  static const char *kPresetText[5] = {lang.off, "30 s", "60 s", "300 s",
                                       "1 h"};
  for (int i = 0; i < 5; ++i) {
    s_disp_btn[i] = make_button(display, kPresetText[i], 120, 32,
                                on_display_preset,
                                (void *)(intptr_t)kPresets[i]);
    lv_obj_set_pos(s_disp_btn[i], i * 132, 38);
  }
  lv_obj_t *rot_text = make_label(display, lang.key_rotation,
                                  &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(rot_text, 0, 81);
  s_rot_btn[0] = make_button(display, "0°", 110, 32, on_display_rotation,
                             (void *)(intptr_t)0);
  lv_obj_set_pos(s_rot_btn[0], 160, 74);
  s_rot_btn[1] = make_button(display, "180°", 110, 32, on_display_rotation,
                             (void *)(intptr_t)1);
  lv_obj_set_pos(s_rot_btn[1], 280, 74);
  lv_obj_t *display_hint = make_label(
      display,
      lang.hint_wake_touch,
      &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(display_hint, 0, 112);
  lv_obj_set_width(display_hint, 640);
  lv_label_set_long_mode(display_hint, LV_LABEL_LONG_CLIP);
  lv_obj_t *display_hint2 = make_label(
      display, lang.hint_screen_on,
      &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(display_hint2, 0, 132);
  lv_obj_set_width(display_hint2, 640);
  lv_label_set_long_mode(display_hint2, LV_LABEL_LONG_CLIP);
}

lv_obj_t *hub_card(lv_obj_t *parent, int x, int y, int w, int h,
                   const char *title, const char *desc, int target) {
  lv_obj_t *card = lv_obj_create(parent);
  lv_obj_remove_style_all(card);
  lv_obj_set_pos(card, x, y);
  lv_obj_set_size(card, w, h);
  set_bg_color(card, C_PANEL, 0);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
  set_bg_color(card, C_PANEL2, LV_STATE_PRESSED);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, LV_STATE_PRESSED);
  lv_obj_set_style_radius(card, 8, 0);
  lv_obj_set_style_border_width(card, 1, 0);
  set_border_color(card, C_LINE, 0);
  lv_obj_set_style_pad_all(card, 12, 0);
  lv_obj_set_style_shadow_width(card, 0, 0);
  lv_obj_add_flag(card, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(card, on_tab, LV_EVENT_CLICKED,
                      (void *)(intptr_t)target);

  lv_obj_t *t = make_label(card, title, &lv_font_ss_montserrat_16, C_TEXT);
  lv_obj_set_pos(t, 0, 0);
  lv_obj_t *d = make_label(card, desc, &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_set_pos(d, 0, 30);
  lv_label_set_long_mode(d, LV_LABEL_LONG_WRAP);
  lv_obj_set_width(d, w - 54);
  lv_obj_t *arrow = make_label(card, LV_SYMBOL_RIGHT, &lv_font_ss_montserrat_16,
                               C_ACCENT);
  lv_obj_align(arrow, LV_ALIGN_RIGHT_MID, -2, 0);
  return card;
}

void build_setup_hub(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_SETUP];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  make_label(head, lang.build, &lv_font_ss_montserrat_20, C_TEXT);
  lv_obj_t *hint = make_label(head, lang.hint_build,
                              &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  struct setup_item {
    const char *title;
    const char *desc;
    int target;
  };
  static const setup_item items[7] = {
      {lang.grid_layout, lang.hint_grid_size,
       UI_SCREEN_GRID},
      {lang.boards_title, lang.hint_boards, UI_SCREEN_NODES},
      {lang.align_motors, lang.hint_motor,
       UI_SCREEN_MOTOR},
      {lang.axis_home, lang.hint_axis_home, UI_SCREEN_HOME_ALL},
      {lang.test_config, lang.hint_test_config,
       UI_SCREEN_CONFIG},
      {lang.motion_title, lang.hint_motion, UI_SCREEN_MOTION},
      {lang.pose_title, lang.hint_pose, UI_SCREEN_POSE},
  };
  const int first_y = 56;
  const int row_h = 46;
  const int step = 50;
  for (int i = 0; i < 7; ++i) {
    lv_obj_t *row = lv_obj_create(s);
    lv_obj_remove_style_all(row);
    lv_obj_set_pos(row, 12, first_y + i * step);
    lv_obj_set_size(row, 688, row_h);
    set_bg_color(row, C_PANEL, 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
    set_bg_color(row, C_PANEL2, LV_STATE_PRESSED);
    lv_obj_set_style_radius(row, 8, 0);
    lv_obj_set_style_border_width(row, 1, 0);
    set_border_color(row, C_LINE, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(row, on_tab, LV_EVENT_CLICKED,
                        (void *)(intptr_t)items[i].target);

    char num[4];
    std::snprintf(num, sizeof(num), "%02d", i + 1);
    lv_obj_t *n = make_label(row, num, &lv_font_ss_montserrat_20, C_ACCENT);
    lv_obj_set_pos(n, 14, 10);
    lv_obj_t *title = make_label(row, items[i].title,
                                 &lv_font_ss_montserrat_20, C_TEXT);
    lv_obj_set_pos(title, 58, 0);
    lv_obj_t *desc = make_label(row, items[i].desc,
                                &lv_font_ss_montserrat_12, C_MUTED);
    lv_obj_set_pos(desc, 58, 26);
    lv_obj_set_width(desc, 540);
    lv_obj_t *arrow = make_label(row, LV_SYMBOL_RIGHT,
                                 &lv_font_ss_montserrat_20, C_ACCENT);
    lv_obj_align(arrow, LV_ALIGN_RIGHT_MID, -16, 0);
  }
}

void build_service_hub(void) {
  lv_obj_t *s = s_screens[UI_SCREEN_SERVICE];
  lv_obj_t *head = make_panel(s, 12, 8, 688, 48);
  lv_obj_t *title = make_label(head, lang.service, &lv_font_ss_montserrat_20,
                               C_TEXT);
  lv_obj_set_pos(title, 0, 0);
  lv_obj_t *hint = make_label(head, lang.hint_service,
                              &lv_font_ss_montserrat_12, C_MUTED);
  lv_obj_align(hint, LV_ALIGN_RIGHT_MID, -12, 0);

  struct service_item {
    const char *title;
    const char *desc;
    int target;
  };
  static const service_item items[4] = {
      {lang.firmware_title, lang.hint_upgrade,
       UI_SCREEN_UPGRADE},
      {lang.can_scope, lang.hint_can, UI_SCREEN_CAN},
      {lang.log, lang.hint_log, UI_SCREEN_LOG},
      {lang.system, lang.hint_display,
       UI_SCREEN_SETTINGS},
  };
  for (int i = 0; i < 4; ++i) {
    lv_obj_t *row = lv_obj_create(s);
    lv_obj_remove_style_all(row);
    lv_obj_set_pos(row, 12, 64 + i * 72);
    lv_obj_set_size(row, 688, 64);
    set_bg_color(row, C_PANEL, 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
    set_bg_color(row, C_PANEL2, LV_STATE_PRESSED);
    lv_obj_set_style_radius(row, 8, 0);
    lv_obj_set_style_border_width(row, 1, 0);
    set_border_color(row, C_LINE, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(row, on_tab, LV_EVENT_CLICKED,
                        (void *)(intptr_t)items[i].target);

    char num[4];
    std::snprintf(num, sizeof(num), "%02d", i + 1);
    lv_obj_t *n = make_label(row, num, &lv_font_ss_montserrat_20, C_ACCENT);
    lv_obj_set_pos(n, 14, 18);
    lv_obj_t *t = make_label(row, items[i].title, &lv_font_ss_montserrat_20,
                             C_TEXT);
    lv_obj_set_pos(t, 58, 8);
    lv_obj_t *d = make_label(row, items[i].desc, &lv_font_ss_montserrat_14,
                             C_MUTED);
    lv_obj_set_pos(d, 58, 36);
    lv_obj_set_width(d, 540);
    lv_obj_t *arrow = make_label(row, LV_SYMBOL_RIGHT,
                                 &lv_font_ss_montserrat_20, C_ACCENT);
    lv_obj_align(arrow, LV_ALIGN_RIGHT_MID, -16, 0);
  }

  lv_obj_t *status = make_panel(s, 12, 352, 688, 92);
  s_diag_can = make_label(status, "", &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(s_diag_can, 0, 6);
  s_diag_radio = make_label(status, "", &lv_font_ss_montserrat_14, C_TEXT);
  lv_obj_set_pos(s_diag_radio, 0, 30);
  s_diag_fly = make_label(status, "", &lv_font_ss_montserrat_14, C_MUTED);
  lv_obj_set_pos(s_diag_fly, 0, 54);
}

}  // namespace

void ui_prime_canvases(void) {
  if (s_snap == nullptr) return;
  draw_grid_canvas();
  draw_motor_canvas();
}

void ui_init(const ui_actions_t *actions) {
  if (actions != nullptr) s_actions = *actions;
  if (s_snap == nullptr) {
#ifdef BOARD_HAS_PSRAM
    s_snap = (ui_snapshot_t *)heap_caps_malloc(sizeof(ui_snapshot_t),
                                               MALLOC_CAP_SPIRAM);
#endif
    if (s_snap == nullptr)
      s_snap = (ui_snapshot_t *)std::malloc(sizeof(ui_snapshot_t));
  }
  std::memset(s_snap, 0, sizeof(*s_snap));

  /* lang-07: the initial build records every table-text label; after ui_init()
   * returns the record list is closed. */
  s_lang_rec_active = true;

  lv_obj_t *scr = lv_screen_active();
  set_bg_color(scr, C_BG, 0);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

  build_status_strip();
  for (int i = 0; i < UI_SCREEN_COUNT; ++i) s_screens[i] = make_screen();
  build_show();
  build_grid();
  build_nodes();
  build_motor();
  build_config();
  build_motion();
  build_log();
  build_can();
  build_upgrade();
  build_settings();
  build_wifi();
  build_setup_hub();
  build_service_hub();
  build_home_all();
  build_pose();
  if (s_num_modal == nullptr) build_num_modal();
  build_update_overlay();
  build_home_overlay();

  s_screen = UI_SCREEN_SHOW;
  s_lang_rec_active = false;
  ui_show_screen(UI_SCREEN_SHOW);
}

void ui_show_screen(int index) {
  if (index < 0) index = 0;
  if (index >= UI_SCREEN_COUNT) index = UI_SCREEN_COUNT - 1;
  s_screen = index;
  if (index == UI_SCREEN_LOG) s_log_last_ms = 0;
  if (index == UI_SCREEN_CAN) {
    s_can_last_ms = 0;
    s_can_first = 0;
  }
  for (int i = 0; i < UI_SCREEN_COUNT; ++i) {
    set_hidden(s_screens[i], i != index);
  }
  if (s_wifi_modal != nullptr)
    lv_obj_add_flag(s_wifi_modal, LV_OBJ_FLAG_HIDDEN);
  if (s_num_modal != nullptr)
    lv_obj_add_flag(s_num_modal, LV_OBJ_FLAG_HIDDEN);
  /* The rail only changes when the active section changes.  Rebuilding it
   * for every screen in the same section needlessly invalidates the rail. */
  const int section = section_for_screen(index);
  if (s_nav == nullptr || section != s_nav_section) {
    if (s_nav != nullptr) lv_obj_delete(s_nav);
    s_nav = nullptr;
    build_nav(index);
    s_nav_section = section;
  }
  if (s_update_overlay != nullptr) lv_obj_move_foreground(s_update_overlay);
  if (s_home_overlay != nullptr && s_snap != nullptr &&
      s_snap->home_required)
    lv_obj_move_foreground(s_home_overlay);
  /* The snapshot task only updates the visible screen; refresh the new one
   * now so it does not show data from the previous visit. */
  if (s_snap != nullptr) ui_update(s_snap);
  if (s_actions.screen_changed != nullptr) s_actions.screen_changed(index);
}

int ui_current_screen(void) { return s_screen; }
int ui_selected_axis(void) { return s_selected_axis; }
int ui_assign_position(void) { return s_assign_position; }

void ui_debug_open_wifi_modal(int target) { wifi_open_modal(target); }

void ui_debug_open_num_modal(int field) {
  if (field < 0 || field >= PC_NUM_FIELD_COUNT) return;
  num_open_modal((pc_num_field_t)field);
}

void ui_update(const ui_snapshot_t *snapshot) {
  if (snapshot == nullptr || s_snap == nullptr) return;
  *s_snap = *snapshot;

  if (s_selected_axis < 0) s_selected_axis = 0;
  if (s_selected_axis > 3) s_selected_axis = 3;
  const int cap = (s_snap->capacity > 0) ? (int)s_snap->capacity : UI_MAX_POSITIONS;
  if (s_assign_position < 0) s_assign_position = 0;
  if (s_assign_position >= cap) s_assign_position = cap - 1;

  /* Status strip link state. */
  set_label_text_fmt(s_link_label, lang.fmt_fw_info,
                        s_snap->firmware_version,
                        s_snap->can_running ? "CAN" : lang.can_off,
                        s_snap->can_mock ? "MOCK" : "HW",
                        (unsigned long)s_snap->boot_count,
                        (unsigned long)s_snap->uptime_s);

  /* A refused PLAY due to an unhomed motor must not be a small line next to
   * the transport buttons; show a blocking modal. */
  const bool home_warn = s_snap->home_required;
  set_hidden(s_home_overlay, !home_warn);
  if (home_warn) {
    set_label_text(s_home_msg,
                   s_snap->home_required_text[0] ? s_snap->home_required_text
                                                 : lang.motor_not_homed);
    lv_obj_move_foreground(s_home_overlay);
  }

  /* Update overlay: the network task owns the state, the main loop owns the
   * backlight.  Keep the overlay above the rail while it is active. */
  const bool updating = s_snap->panel_update_active;
  set_hidden(s_update_overlay, !updating);
  if (updating) {
    lv_obj_move_foreground(s_update_overlay);
    const bool failed = s_snap->panel_update_error;
    const bool done = !failed && std::strcmp(s_snap->panel_update_stage,
                                             "done") == 0;
    set_label_text(s_update_title,
                      failed ? lang.update_failed
                             : (done ? lang.update_complete : lang.updating_panel));
    set_text_color(s_update_title,
                                failed ? C_ERR : C_ACCENT, 0);
    char stage[80];
    if (failed) {
      std::snprintf(stage, sizeof(stage), "%s",
                    s_snap->panel_update_result[0]
                        ? s_snap->panel_update_result
                        : lang.see_the_log);
    } else if (s_snap->panel_update_progress >= 0) {
      std::snprintf(stage, sizeof(stage), "%s  %d%%",
                    s_snap->panel_update_stage[0]
                        ? s_snap->panel_update_stage
                        : lang.preparing,
                    s_snap->panel_update_progress);
    } else {
      std::snprintf(stage, sizeof(stage), "%s",
                    s_snap->panel_update_stage[0]
                        ? s_snap->panel_update_stage
                        : lang.preparing);
    }
    set_label_text(s_update_stage, stage);
    if (failed || s_snap->panel_update_progress < 0) {
      lv_obj_add_flag(s_update_bar, LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_clear_flag(s_update_bar, LV_OBJ_FLAG_HIDDEN);
      set_bar_value(s_update_bar, s_snap->panel_update_progress,
                       LV_ANIM_OFF);
    }
    set_label_text(s_update_result,
                      done ? lang.rebooting_image
                           : (failed ? s_snap->panel_update_result : ""));
    set_hidden(s_update_dismiss, !failed);
    /* The overlay covers the UI; do not spend PSRAM/CPU redrawing the hidden
     * screens while TLS is downloading the image. */
    return;
  }

  /* Only the visible screen is updated; hidden screens keep their
   * last content until ui_show_screen() calls back into ui_update(). */
  if (s_screen == UI_SCREEN_SHOW) {
  /* SHOW — now playing, transport, playlist and library.  A file that fails
   * validation is kept out of both lists and counted as skipped. */
  uint32_t source_hash = 2166136261u;
  for (int i = 0; i < s_snap->animation_count; ++i) {
    const ui_animation_t *a = &s_snap->animations[i];
    source_hash = (source_hash ^ (uint32_t)a->size_bytes) * 16777619u;
    source_hash = (source_hash ^ a->duration_ms) * 16777619u;
    source_hash = (source_hash ^ (a->valid ? 1u : 0u)) * 16777619u;
    for (const char *p = a->name; *p != '\0'; ++p)
      source_hash = (source_hash ^ (uint8_t)*p) * 16777619u;
  }
  source_hash = (source_hash ^ (uint32_t)s_snap->animation_count) * 16777619u;
  if (source_hash != s_playlist_source_hash) {
    s_playlist_source_hash = source_hash;
    for (int i = 0; i < UI_MAX_ANIMATIONS; ++i)
      s_playlist_flags[i] = i < s_snap->animation_count
                                ? s_snap->animations[i].in_playlist
                                : false;
  }

  int valid_count = 0;
  int invalid_count = 0;
  int playlist_count = 0;
  int first_playlist = -1;
  for (int i = 0; i < s_snap->animation_count; ++i) {
    const ui_animation_t *a = &s_snap->animations[i];
    if (!a->valid) {
      ++invalid_count;
      continue;
    }
    ++valid_count;
    if (s_playlist_flags[i]) {
      ++playlist_count;
      if (first_playlist < 0) first_playlist = i;
    }
  }
  /* The show player takes one file.  Requiring the selected file to be in
   * the playlist was a UI restriction with no player behind it. */
  const bool selected_valid =
      s_snap->selected_animation >= 0 &&
      s_snap->selected_animation < s_snap->animation_count &&
      s_snap->animations[s_snap->selected_animation].valid;

  const char *playing_name = s_snap->pattern_name;
  if (playing_name == nullptr || playing_name[0] == '\0' ||
      std::strcmp(playing_name, "NO ANIMATION") == 0) {
    if (first_playlist >= 0)
      playing_name = s_snap->animations[first_playlist].name;
    else if (selected_valid)
      playing_name = s_snap->animations[s_snap->selected_animation].name;
  }
  set_label_text(s_show_pattern,
                    (playing_name != nullptr && playing_name[0] != '\0')
                        ? playing_name
                        : lang.no_animation);
  set_label_text(s_show_state, s_snap->run_state);
  lv_color_t run_color = C_MUTED;
  if (std::strcmp(s_snap->run_state, "TEST RUN") == 0 ||
      std::strcmp(s_snap->run_state, "PLAYING") == 0)
    run_color = C_OK;
  else if (std::strcmp(s_snap->run_state, "PRECAUTION HOLD") == 0 ||
           std::strcmp(s_snap->run_state, "FAULT") == 0)
    run_color = C_ERR;
  else if (std::strcmp(s_snap->run_state, "PAUSED") == 0 ||
           std::strcmp(s_snap->run_state, "LOADING") == 0)
    run_color = C_WARN;
  set_text_color(s_show_state, run_color, 0);
  set_label_text_fmt(s_show_elapsed, lang.fmt_time,
                        (unsigned long)(s_snap->elapsed_ms / 60000),
                        (unsigned long)((s_snap->elapsed_ms / 1000) % 60));
  uint32_t show_ms = 0;
  if (selected_valid) {
    show_ms = s_snap->animations[s_snap->selected_animation].duration_ms;
  }
  int progress = 0;
  if (show_ms != 0 && s_snap->elapsed_ms <= show_ms) {
    progress = (int)((uint64_t)s_snap->elapsed_ms * 1000u / show_ms);
  }
  set_bar_value(s_show_progress, progress, LV_ANIM_OFF);

  const bool loading = s_snap->animation_loading;
  const bool playing = s_snap->show_playing;
  lv_obj_t *play_lbl = lv_obj_get_child(s_show_play, 0);
  if (play_lbl != nullptr) set_label_text(play_lbl, loading ? lang.status_loading : lang.play);
  /* Exactly one filled accent action: PLAY while idle/paused, PAUSE while
   * running.  PLAY never stays highlighted once the show is running. */
  const bool play_primary = selected_valid && !loading && !playing;
  set_bg_color(s_show_play, play_primary ? C_ACCENT : C_PANEL2, 0);
  set_border_color(s_show_play, play_primary ? C_ACCENT : C_LINE,
                                0);
  lv_obj_clear_state(s_show_play, LV_STATE_DISABLED);
  if (!selected_valid || loading || playing)
    lv_obj_add_state(s_show_play, LV_STATE_DISABLED);
  const bool pause_primary = selected_valid && playing;
  set_bg_color(s_show_pause, pause_primary ? C_ACCENT : C_PANEL2,
                            0);
  set_border_color(s_show_pause,
                                pause_primary ? C_ACCENT : C_LINE, 0);
  if (!selected_valid || !playing)
    lv_obj_add_state(s_show_pause, LV_STATE_DISABLED);
  else
    lv_obj_clear_state(s_show_pause, LV_STATE_DISABLED);
  if (!selected_valid) lv_obj_add_state(s_show_stop, LV_STATE_DISABLED);
  else lv_obj_clear_state(s_show_stop, LV_STATE_DISABLED);
  /* CYCLE is a toggle: the icon is the label and blue is the state. */
  set_bg_color(s_show_cycle, C_PANEL2, 0);
  set_border_color(s_show_cycle,
                                s_snap->show_cycle ? C_ACCENT : C_LINE, 0);
  lv_obj_t *cycle_lbl = lv_obj_get_child(s_show_cycle, 0);
  if (cycle_lbl != nullptr)
    set_text_color(cycle_lbl,
                                s_snap->show_cycle ? C_ACCENT : C_MUTED, 0);
  set_label_text(s_show_transport,
                    s_snap->animation_status[0] ? s_snap->animation_status
                                                : (loading ? lang.state_loading : lang.state_idle));
  set_text_color(s_show_transport, loading ? C_WARN : C_MUTED, 0);
  if (s_snap->effective_l_min_known && s_snap->effective_l_min_0p1mm > 0) {
    set_label_text_fmt(s_show_range,
                       s_snap->effective_l_min_cap_clamped
                           ? lang.fmt_max_range_cap
                           : lang.fmt_max_range,
                       (unsigned long)(s_snap->effective_l_min_0p1mm / 10u),
                       (unsigned long)(s_snap->effective_l_min_0p1mm % 10u));
    set_text_color(s_show_range,
                   s_snap->effective_l_min_cap_clamped ? C_WARN : C_MUTED, 0);
  } else {
    set_label_text(s_show_range, lang.max_range_unknown);
    set_text_color(s_show_range, C_MUTED, 0);
  }

  /* The playlist stays; only the library yields to the precaution target. */
  set_hidden(s_show_playlist_panel, false);
  set_hidden(s_show_library_panel, playing);
  set_hidden(s_show_big_stop, !playing);

  uint32_t show_hash = 2166136261u;
  show_hash = (show_hash ^ (uint32_t)s_snap->animation_count) * 16777619u;
  show_hash = (show_hash ^ (uint32_t)s_snap->selected_animation) * 16777619u;
  for (int i = 0; i < s_snap->animation_count; ++i) {
    const ui_animation_t *a = &s_snap->animations[i];
    show_hash = (show_hash ^ (uint32_t)a->size_bytes) * 16777619u;
    show_hash = (show_hash ^ a->duration_ms) * 16777619u;
    show_hash = (show_hash ^ (a->valid ? 1u : 0u)) * 16777619u;
    show_hash = (show_hash ^ (s_playlist_flags[i] ? 1u : 0u)) * 16777619u;
    for (const char *p = a->name; *p != '\0'; ++p)
      show_hash = (show_hash ^ (uint8_t)*p) * 16777619u;
  }
  if (show_hash != s_show_list_hash) {
    s_show_list_hash = show_hash;
    lv_obj_clean(s_show_list);
    if (playlist_count == 0) {
      lv_obj_t *l = make_label(s_show_list,
                               lang.playlist_empty,
                               &lv_font_ss_montserrat_12, C_MUTED);
      lv_obj_set_style_pad_all(l, 8, 0);
    }
    for (int i = 0; i < s_snap->animation_count; ++i) {
      const ui_animation_t *a = &s_snap->animations[i];
      if (!a->valid || !s_playlist_flags[i]) continue;
      const bool selected = i == s_snap->selected_animation;
      lv_obj_t *row = lv_button_create(s_show_list);
      lv_obj_set_size(row, 260, 30);
      lv_obj_set_style_radius(row, 6, 0);
      set_bg_color(row, selected ? C_PANEL2 : C_PANEL, 0);
      lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(row, 1, 0);
      set_border_color(row, selected ? C_ACCENT : C_LINE, 0);
      lv_obj_set_style_shadow_width(row, 0, 0);
      lv_obj_set_style_pad_left(row, 6, 0);
      lv_obj_set_style_pad_right(row, 4, 0);
      lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
      lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                            LV_FLEX_ALIGN_CENTER);
      lv_obj_set_style_pad_column(row, 5, 0);
      lv_obj_add_event_cb(row, on_anim_row, LV_EVENT_CLICKED,
                          (void *)(intptr_t)i);
      lv_obj_t *mark = make_label(row, selected ? LV_SYMBOL_PLAY : "",
                                  &lv_font_ss_montserrat_12,
                                  selected ? C_ACCENT : C_MUTED);
      lv_obj_set_width(mark, 12);
      lv_obj_t *name = make_label(row, a->name, &lv_font_ss_montserrat_12, C_TEXT);
      lv_obj_set_width(name, 138);
      lv_obj_t *duration = make_label(row, "", &lv_font_ss_montserrat_12, C_MUTED);
      lv_obj_set_width(duration, 46);
      lv_obj_set_style_text_align(duration, LV_TEXT_ALIGN_RIGHT, 0);
      set_label_text_fmt(duration, lang.fmt_seconds,
                            (unsigned long)(a->duration_ms / 1000u));
      lv_obj_t *remove = make_button(row, LV_SYMBOL_MINUS, 24, 22,
                                     on_anim_remove, (void *)(intptr_t)i);
      lv_obj_set_style_text_font(remove, &lv_font_ss_montserrat_14, 0);
    }

    /* The library list shares the playlist's hash: the same facts (files,
     * selection, queue flags) drive both lists, so one rebuild pass keeps
     * them consistent.  Every file is listed; a valid one carries the
     * +/− playlist button, an invalid one is flagged and not queueable. */
    lv_obj_clean(s_show_library_list);
    if (s_snap->animation_count == 0) {
      lv_obj_t *l = make_label(s_show_library_list, lang.library_none,
                               &lv_font_ss_montserrat_12, C_MUTED);
      lv_obj_set_style_pad_all(l, 8, 0);
    }
    for (int i = 0; i < s_snap->animation_count; ++i) {
      const ui_animation_t *a = &s_snap->animations[i];
      const bool selected = i == s_snap->selected_animation;
      lv_obj_t *row = lv_button_create(s_show_library_list);
      lv_obj_set_size(row, 274, 32);
      lv_obj_set_style_radius(row, 6, 0);
      set_bg_color(row, selected ? C_PANEL2 : C_PANEL, 0);
      lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(row, 1, 0);
      set_border_color(row, selected ? C_ACCENT : C_LINE, 0);
      lv_obj_set_style_shadow_width(row, 0, 0);
      lv_obj_set_style_pad_left(row, 6, 0);
      lv_obj_set_style_pad_right(row, 4, 0);
      lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
      lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                            LV_FLEX_ALIGN_CENTER);
      lv_obj_set_style_pad_column(row, 5, 0);
      lv_obj_add_event_cb(row, on_anim_row, LV_EVENT_CLICKED,
                          (void *)(intptr_t)i);
      lv_obj_t *name = make_label(row, a->name, &lv_font_ss_montserrat_12,
                                  a->valid ? C_TEXT : C_ERR);
      lv_obj_set_width(name, 128);
      lv_label_set_long_mode(name, LV_LABEL_LONG_CLIP);
      lv_obj_t *duration =
          make_label(row, "", &lv_font_ss_montserrat_12, C_MUTED);
      lv_obj_set_width(duration, 34);
      lv_obj_set_style_text_align(duration, LV_TEXT_ALIGN_RIGHT, 0);
      set_label_text_fmt(duration, lang.fmt_seconds,
                            (unsigned long)(a->duration_ms / 1000u));
      if (a->valid) {
        lv_obj_t *size = make_label(row, "", &lv_font_ss_montserrat_12,
                                    C_MUTED);
        lv_obj_set_width(size, 60);
        lv_label_set_long_mode(size, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(size, LV_TEXT_ALIGN_RIGHT, 0);
        set_label_text_fmt(size, lang.fmt_kb,
                              (unsigned long)(a->size_bytes / 1024u));
        /* Queue or retire — the button is the playlist membership.  An
         * invalid file is never a playlist entry, so it gets no button. */
        const bool queued = s_playlist_flags[i];
        lv_obj_t *toggle =
            make_button(row, queued ? LV_SYMBOL_MINUS : LV_SYMBOL_PLUS, 26,
                        26, queued ? on_anim_remove : on_anim_add,
                        (void *)(intptr_t)i);
        lv_obj_set_style_text_font(toggle, &lv_font_ss_montserrat_12, 0);
      } else {
        lv_obj_t *flag = make_label(row, lang.invalid,
                                    &lv_font_ss_montserrat_10, C_ERR);
        lv_obj_set_width(flag, 60);
        lv_label_set_long_mode(flag, LV_LABEL_LONG_CLIP);
        lv_obj_set_style_text_align(flag, LV_TEXT_ALIGN_RIGHT, 0);
      }
    }
  }
  set_label_text_fmt(s_show_anim_summary, lang.fmt_playlist_count, playlist_count);
  set_label_text_fmt(s_show_library_summary, lang.fmt_available_skipped,
                        valid_count - playlist_count, invalid_count);

  set_label_text_fmt(s_show_status, lang.fmt_can_status_2,
                        s_snap->can_running
                            ? lang.state_running : lang.state_stopped,
                        s_snap->can_mock ? "MOCK" : "HW",
                        (unsigned long)s_snap->online_boards,
                        (unsigned long)s_snap->assigned_boards,
                        (unsigned long)s_snap->assigned_positions,
                        (unsigned long)s_snap->capacity);
  set_text_color(s_show_status,
                              s_snap->bus_ok ? C_MUTED : C_ERR, 0);
  if (s_snap->precaution_hold) {
    set_label_text(s_show_hold, s_snap->hold_reason);
    lv_obj_clear_flag(s_show_hold, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_show_status, LV_OBJ_FLAG_HIDDEN);
  } else {
    lv_obj_add_flag(s_show_hold, LV_OBJ_FLAG_HIDDEN);
    /* The health line is always visible: SHOW carries no mode switch. */
    set_hidden(s_show_status, false);
  }
  const lang_t active_lang = lang_current();
  for (int i = 0; i < LANG_COUNT; ++i) {
    const bool active = (i == (int)active_lang);
    set_bg_color(s_show_lang_btn[i], active ? C_ACCENT : C_PANEL2, 0);
    set_border_color(s_show_lang_btn[i], active ? C_ACCENT : C_LINE, 0);
  }
  set_label_text(s_show_lang_lbl, lang.language);

  }
  if (s_screen == UI_SCREEN_GRID) {
  /* Grid */
  rebuild_grid(s_snap->grid_cols, s_snap->grid_rows);
  set_label_text_fmt(s_grid_summary, lang.fmt_grid_summary,
                        s_snap->grid_cols, s_snap->grid_rows,
                        (unsigned long)s_snap->assigned_positions,
                        (unsigned long)s_snap->unassigned_positions);
  if (s_grid_canvas != nullptr) {
    /* One canvas: cells are redrawn only when a colour or the size changes.
     * Entering the screen is therefore one image blit, not 120 widgets. */
    draw_grid_canvas();
  } else {
    const int grid_cap = s_snap->grid_cols * s_snap->grid_rows;
    for (int i = 0; i < grid_cap && i < UI_MAX_POSITIONS; ++i) {
      lv_obj_t *cell = s_grid_cells[i];
      if (cell == nullptr) continue;
      lv_color_t bg;
      bool assigned = false;
      grid_cell_appearance(i, &bg, &assigned);
      if (!s_grid_cell_bg_valid[i] || !lv_color_eq(s_grid_cell_bg[i], bg)) {
        s_grid_cell_bg[i] = bg;
        s_grid_cell_bg_valid[i] = true;
        set_bg_color(cell, bg, 0);
        lv_obj_t *l = lv_obj_get_child(cell, 0);
        if (l != nullptr) {
          set_text_color(l, assigned ? C_BG : C_MUTED, 0);
        }
      }
    }
  }

  }
  if (s_screen == UI_SCREEN_NODES) {
  /* Nodes list: rebuild only when the visible data or selection changes. */
  uint32_t hash = 2166136261u;
  for (int i = 0; i < s_snap->node_count; ++i) {
    const ui_node_t *n = &s_snap->nodes[i];
    hash = (hash ^ n->board_id) * 16777619u;
    hash = (hash ^ n->state) * 16777619u;
    hash = (hash ^ n->fault_flags) * 16777619u;
    hash = (hash ^ (n->online ? 1u : 0u)) * 16777619u;
    hash = (hash ^ (uint32_t)n->assigned_positions) * 16777619u;
    hash = (hash ^ (n->health_seen ? 1u : 0u)) * 16777619u;
    hash = (hash ^ (uint32_t)(n->health_age_ms / 1000u)) * 16777619u;
    hash = (hash ^ (uint32_t)(uint8_t)n->mcu_temp_c) * 16777619u;
    hash = (hash ^ n->otpw_mask) * 16777619u;
    hash = (hash ^ n->ot_mask) * 16777619u;
    hash = (hash ^ n->diag_mask) * 16777619u;
    hash = (hash ^ n->diag_suspect_mask) * 16777619u;
    hash = (hash ^ n->health_valid) * 16777619u;
    hash = (hash ^ (n->version_seen ? 1u : 0u)) * 16777619u;
    for (const char *p = n->sw_version; *p != '\0'; ++p)
      hash = (hash ^ (uint8_t)*p) * 16777619u;
  }
  hash = (hash ^ (uint32_t)s_snap->selected_node) * 16777619u;
  hash = (hash ^ (uint32_t)s_snap->missing_paired_count) * 16777619u;
  for (int i = 0; i < s_snap->missing_paired_count; ++i)
    hash = (hash ^ (uint32_t)s_snap->missing_paired_ids[i]) * 16777619u;
  if (hash != s_nodes_shown_hash) {
    s_nodes_shown_hash = hash;
    lv_obj_clean(s_nodes_list);
    if (s_snap->node_count == 0) {
      lv_obj_t *l = make_label(s_nodes_list, lang.boards_none,
                               &lv_font_ss_montserrat_16, C_MUTED);
      lv_obj_set_style_pad_all(l, 12, 0);
    }
    for (int i = 0; i < s_snap->node_count; ++i) {
      const ui_node_t *n = &s_snap->nodes[i];
      lv_obj_t *row = lv_button_create(s_nodes_list);
      lv_obj_set_size(row, 664, 48);
      lv_obj_set_style_radius(row, 6, 0);
      set_bg_color(
          row, (i == s_snap->selected_node) ? C_PANEL2 : C_PANEL, 0);
      lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(row, 1, 0);
      set_border_color(
          row, (i == s_snap->selected_node) ? C_ACCENT : C_LINE, 0);
      lv_obj_set_style_shadow_width(row, 0, 0);
      lv_obj_set_style_pad_left(row, 10, 0);
      lv_obj_set_style_pad_right(row, 10, 0);
      lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
      lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                            LV_FLEX_ALIGN_CENTER);
      lv_obj_set_style_pad_column(row, 12, 0);
      lv_obj_add_event_cb(row, on_node_row, LV_EVENT_CLICKED,
                          (void *)(intptr_t)i);
      char flash[24];
      std::snprintf(flash, sizeof(flash), "%02x%02x%02x%02x%02x%02x",
                    n->uuid[0], n->uuid[1], n->uuid[2],
                    n->uuid[3], n->uuid[4], n->uuid[5]);
      char board[24];
      if (n->board_id >= 0) {
        std::snprintf(board, sizeof(board), lang.fmt_board_d, n->board_id);
      } else {
        std::snprintf(board, sizeof(board), "%s", lang.unassigned);
      }
      char state[48];
      const char *mc_st = mc_state_text(n->state);
      if (mc_st[0])
        std::snprintf(state, sizeof(state), "%s%s - %s",
                      n->online ? lang.online : lang.offline,
                      n->status_seen ? "" : " (no status)", mc_st);
      else
        std::snprintf(state, sizeof(state), "%s%s",
                      n->online ? lang.online : lang.offline,
                      n->status_seen ? "" : " (no status)");
      char pos[24];
      std::snprintf(pos, sizeof(pos), lang.fmt_pos_short, n->assigned_positions);
      char health[40];
      lv_color_t health_color = C_MUTED;
      if (!n->health_seen) {
        std::snprintf(health, sizeof(health), "health --");
      } else if (n->health_age_ms > 3000u) {
        std::snprintf(health, sizeof(health), "%s", lang.health_stale);
        health_color = C_WARN;
      } else {
        const bool drv =
            (n->health_valid & UI_HEALTH_VALID_DRV_STATUS) != 0;
        const char *tmc =
            !drv ? "--" : (n->ot_mask ? "OT" : (n->otpw_mask ? "OTPW" : "OK"));
        std::snprintf(health, sizeof(health), "%dC TMC %s %lu.%lus",
                      (int)n->mcu_temp_c, tmc,
                      (unsigned long)(n->health_age_ms / 1000u),
                      (unsigned long)((n->health_age_ms % 1000u) / 100u));
        health_color = (drv && n->ot_mask)
                           ? C_ERR
                           : ((drv && n->otpw_mask) ? C_WARN : C_MUTED);
      }
      make_label(row, flash, &lv_font_ss_montserrat_12, C_TEXT);
      make_label(row, board, &lv_font_ss_montserrat_14,
                 n->board_id >= 0 ? C_OK : C_WARN);
      make_label(row, state, &lv_font_ss_montserrat_12, C_MUTED);
      char sw[28];
      std::snprintf(sw, sizeof(sw), "sw %s",
                    n->version_seen && n->sw_version[0] ? n->sw_version
                                                        : "--");
      make_label(row, sw, &lv_font_ss_montserrat_12,
                 n->version_seen ? C_TEXT : C_MUTED);
      make_label(row, pos, &lv_font_ss_montserrat_12, C_MUTED);
      make_label(row, health, &lv_font_ss_montserrat_12, health_color);
    }
    for (int m = 0; m < s_snap->missing_paired_count; ++m) {
      const int bid = s_snap->missing_paired_ids[m];
      lv_obj_t *row = lv_obj_create(s_nodes_list);
      lv_obj_set_size(row, 664, 48);
      lv_obj_set_style_radius(row, 6, 0);
      set_bg_color(row, C_PANEL, 0);
      lv_obj_set_style_bg_opa(row, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(row, 1, 0);
      set_border_color(row, C_ERR, 0);
      lv_obj_set_style_pad_left(row, 10, 0);
      lv_obj_set_style_pad_right(row, 10, 0);
      lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
      lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER,
                            LV_FLEX_ALIGN_CENTER);
      lv_obj_set_style_pad_column(row, 12, 0);
      char board[24];
      std::snprintf(board, sizeof(board), lang.fmt_board_d, bid);
      make_label(row, board, &lv_font_ss_montserrat_14, C_ERR);
      lv_obj_t *miss = make_label(row, lang.missing,
                                  &lv_font_ss_montserrat_12, C_ERR);
      lv_obj_set_width(miss, 180);
      lv_obj_t *forget = make_button(row, lang.forget, 110, 30,
                                     on_forget_board,
                                     (void *)(intptr_t)bid);
      lv_obj_set_style_text_font(forget, &lv_font_ss_montserrat_12, 0);
    }
  }
  set_label_text_fmt(s_nodes_summary, lang.fmt_fleet_summary,
                        (unsigned long)s_snap->discovered_boards,
                        (unsigned long)s_snap->online_boards,
                        (unsigned long)s_snap->assigned_boards);

  }
  if (s_screen == UI_SCREEN_MOTOR) {
  /* Motor */
  const ui_node_t *sel = nullptr;
  if (s_snap->selected_node >= 0 && s_snap->selected_node < s_snap->node_count) {
    sel = &s_snap->nodes[s_snap->selected_node];
  }
  for (int i = 0; i < 4; ++i) {
    char pos[16];
    if (sel != nullptr && (sel->axis_pos_valid & (uint8_t)(1u << i)) != 0) {
      const int32_t v = sel->axis_pos_0p1mm[i];
      const int32_t m = v < 0 ? -v : v;
      std::snprintf(pos, sizeof(pos), "%s%ld.%ld", v < 0 ? "-" : "",
                    (long)(m / 10), (long)(m % 10));
    } else {
      std::snprintf(pos, sizeof(pos), "--");
    }
    set_label_text(s_motor_pos[i], pos);
    char span_txt[16];
    /* A disengaged axis is de-energised — the operator turns the sphere by
     * hand — and its stored zero is retired, so the line says OFF instead
     * of a turn count until a new HOME / HOME x2 re-references the axis. */
    const bool disengaged =
        sel != nullptr && (sel->disengaged_mask & (uint8_t)(1u << i)) != 0;
    const uint16_t turns = (sel != nullptr)
                               ? sel->axis_span_turns_x100[i]
                               : 0;
    if (disengaged) {
      std::snprintf(span_txt, sizeof(span_txt), "%s", lang.off);
    } else if (turns != 0) {
      std::snprintf(span_txt, sizeof(span_txt), "%u.%02u tr",
                    (unsigned)(turns / 100u), (unsigned)(turns % 100u));
    } else {
      std::snprintf(span_txt, sizeof(span_txt), "-- tr");
    }
    set_label_text(s_motor_span[i], span_txt);
    set_text_color(s_motor_span[i],
                   disengaged ? C_ERR : (turns != 0 ? C_OK : C_MUTED), 0);
  }
  if (sel != nullptr) {
    char flash[24];
    std::snprintf(flash, sizeof(flash), "%02x%02x%02x%02x%02x%02x",
                  sel->uuid[0], sel->uuid[1], sel->uuid[2],
                  sel->uuid[3], sel->uuid[4], sel->uuid[5]);
    /* The board ID is this screen's identity: the Nodes rows and the bus
     * commands use it, while the registry index the old "#N" showed appears
     * on no other screen — and the old separate "board %d" label repeated
     * the same number beside it.  One line now carries board + link state. */
    char ident[64];
    if (sel->board_id >= 0) {
      std::snprintf(ident, sizeof(ident), lang.fmt_board_d, sel->board_id);
    } else {
      std::snprintf(ident, sizeof(ident), "%s", lang.board_unassigned);
    }
    set_label_text_fmt(s_motor_node, "%s  %s", ident,
                          sel->online ? lang.online : lang.offline);
    set_label_text(s_motor_flash, flash);
    char health[72];
    if (!sel->health_seen) {
      std::snprintf(health, sizeof(health), "%s", lang.no_health_frame);
    } else if (sel->health_age_ms > 3000u) {
      std::snprintf(health, sizeof(health), "health stale %lus",
                    (unsigned long)(sel->health_age_ms / 1000u));
    } else {
      const bool drv = (sel->health_valid & UI_HEALTH_VALID_DRV_STATUS) != 0;
      const char *tmc =
          !drv ? "--" : (sel->ot_mask ? "OT" : (sel->otpw_mask ? "OTPW" : "OK"));
      const bool ntc0 = (sel->health_valid & UI_HEALTH_VALID_NTC_T0) != 0;
      const bool ntc1 = (sel->health_valid & UI_HEALTH_VALID_NTC_BED) != 0;
      const unsigned long age_s =
          (unsigned long)(sel->health_age_ms / 1000u);
      const unsigned long age_t =
          (unsigned long)((sel->health_age_ms % 1000u) / 100u);
      char base[56];
      if (ntc0 || ntc1) {
        std::snprintf(base, sizeof(base),
                      "MCU %dC TMC %s %lu.%lus\nDIAG 0x%x NTC %d/%d",
                      (int)sel->mcu_temp_c, tmc, age_s, age_t,
                      (unsigned)sel->diag_mask,
                      ntc0 ? (int)sel->ntc_t0_c : -128,
                      ntc1 ? (int)sel->ntc_bed_c : -128);
      } else {
        std::snprintf(base, sizeof(base),
                      "MCU %dC TMC %s %lu.%lus\nDIAG 0x%x",
                      (int)sel->mcu_temp_c, tmc, age_s, age_t,
                      (unsigned)sel->diag_mask);
      }
      if (sel->diag_suspect_mask) {
        // todo/15: DIAG held high while the driver registers read clean —
        // the DIAG jumper/wiring is suspect. Reported, never an e-stop.
        std::snprintf(health, sizeof(health), "%s\nSUSPECT 0x%x", base,
                      (unsigned)sel->diag_suspect_mask);
      } else {
        std::snprintf(health, sizeof(health), "%s", base);
      }
    }
    char span[72] = "";
    if (sel->span_seen) {
      if (sel->span_status != 0) {
        std::snprintf(span, sizeof(span), "SPAN AX%u failed",
                      (unsigned)sel->span_axis);
      } else {
        const uint16_t c01 = s_snap->drum_circumference_0p1mm != 0
                                 ? s_snap->drum_circumference_0p1mm
                                 : 1257;
        const double turns = (double)sel->span_turns_x100 / 100.0;
        /* N turns × C is the endstop-to-endstop thread run: twice the
         * one-way stroke L. */
        const double run_m =
            (double)sel->span_turns_x100 * (double)c01 / 1000000.0;
        std::snprintf(span, sizeof(span),
                      "SPAN AX%u %.2f turns, %.2f m thread",
                      (unsigned)sel->span_axis, turns, run_m);
      }
    }
    set_label_text_fmt(s_motor_result,
                          "%d pos, buf %u, faults 0x%02x\n%s%s%s",
                          sel->assigned_positions, (unsigned)sel->buffer_depth,
                          (unsigned)sel->fault_flags, health,
                          span[0] != '\0' ? "\n" : "", span);
  } else {
    set_label_text(s_motor_node, lang.no_board_selected);
    set_label_text(s_motor_flash, "");
    set_label_text(s_motor_result, lang.boards_discover_first);
  }
  rebuild_motor_grid(s_snap->grid_cols, s_snap->grid_rows);
  bool axis_assigned[4] = {false, false, false, false};
  const int motor_cap = s_snap->grid_cols * s_snap->grid_rows;
  for (int i = 0; i < motor_cap && i < UI_MAX_POSITIONS; ++i) {
    const ui_cell_t *c = &s_snap->cells[i];
    if (c->assigned && c->node_index == s_snap->selected_node && c->axis < 4) {
      axis_assigned[c->axis] = true;
    }
  }
  for (int i = 0; i < 4; ++i) {
    lv_obj_t *btn = s_motor_axis_btn[i];
    const lv_color_t bg = axis_assigned[i] ? C_OK : C_PANEL2;
    const int border = (i == s_selected_axis) ? 2 : 1;
    if (s_motor_axis_valid[i] && lv_color_eq(s_motor_axis_bg[i], bg) &&
        s_motor_axis_border[i] == border) {
      continue;
    }
    s_motor_axis_valid[i] = true;
    s_motor_axis_bg[i] = bg;
    s_motor_axis_border[i] = border;
    set_bg_color(btn, bg, 0);
    lv_obj_set_style_border_width(btn, border, 0);
    set_border_color(
        btn, (i == s_selected_axis) ? C_ACCENT : C_LINE, 0);
    lv_obj_t *l = lv_obj_get_child(btn, 0);
    if (l != nullptr) {
      set_text_color(l, axis_assigned[i] ? C_BG : C_TEXT, 0);
    }
  }
  /* DIR-pin polarity toggle: the label is the confirmed state from the
   * snapshot (NORMAL / REVERT, in the active language); REVERT is
   * highlighted so the state is visible at a glance.  The highlight follows
   * the stored polarity, not the touch, so nothing stays sticky: the press
   * feedback is the LVGL pressed style and clears on release. */
  for (int i = 0; i < 4 && s_motor_dir_btn[i] != nullptr; ++i) {
    const bool inverted = s_snap->axis_dir_inverted[i] != 0;
    const lv_color_t bg = inverted ? C_ACCENT
                                   : (i == s_selected_axis ? C_PANEL2 : C_BG);
    if (!s_motor_dir_valid[i] || !lv_color_eq(s_motor_dir_bg[i], bg)) {
      s_motor_dir_valid[i] = true;
      s_motor_dir_bg[i] = bg;
      set_bg_color(s_motor_dir_btn[i], bg, 0);
    }
    lv_obj_t *l = lv_obj_get_child(s_motor_dir_btn[i], 0);
    if (l != nullptr) {
      set_text_color(l, inverted ? C_BG : C_TEXT, 0);
      set_label_text(l, inverted ? lang.dir_revert : lang.dir_normal);
    }
  }
if (s_motor_canvas != nullptr) {
draw_motor_canvas();
} else {
    for (int i = 0; i < motor_cap && i < UI_MAX_POSITIONS; ++i) {
      lv_obj_t *cell = s_motor_cells[i];
      if (cell == nullptr) continue;
      const ui_cell_t *c = &s_snap->cells[i];
      const lv_color_t bg = c->assigned ? C_OK : C_OFF;
      const int border = (i == s_assign_position) ? 2 : 1;
      if (s_motor_cell_bg_valid[i] && lv_color_eq(s_motor_cell_bg[i], bg) &&
          s_motor_cell_border[i] == border) {
        continue;
      }
      s_motor_cell_bg_valid[i] = true;
      s_motor_cell_bg[i] = bg;
      s_motor_cell_border[i] = border;
      set_bg_color(cell, bg, 0);
      lv_obj_set_style_border_width(cell, border, 0);
      set_border_color(
          cell, (i == s_assign_position) ? C_ACCENT : C_LINE, 0);
      lv_obj_t *l = lv_obj_get_child(cell, 0);
      if (l != nullptr) {
        set_text_color(l, c->assigned ? C_BG : C_MUTED, 0);
      }
    }
  }
  set_label_text_fmt(s_motor_assign_pos, "%d", s_assign_position);

  }
  if (s_screen == UI_SCREEN_CONFIG) {
  /* Config */
  set_label_text_fmt(s_cfg_cols, "%d", s_snap->grid_cols);
  set_label_text_fmt(s_cfg_rows, "%d", s_snap->grid_rows);
  set_label_text_fmt(s_cfg_drop, "%u", (unsigned)s_snap->test_drop_mm);
  set_label_text_fmt(s_cfg_speed, "%u", (unsigned)s_snap->test_speed_mm_s);
  set_label_text_fmt(s_cfg_delay, "%u", (unsigned)s_snap->test_step_delay_ms);
  if (s_snap->drum_circumference_0p1mm == 0) {
    set_label_text(s_cfg_drum, lang.default_value);
  } else {
    set_label_text_fmt(s_cfg_drum, "%u.%u",
                          (unsigned)(s_snap->drum_circumference_0p1mm / 10u),
                          (unsigned)(s_snap->drum_circumference_0p1mm % 10u));
  }
  lv_obj_t *serp_lbl = lv_obj_get_child(s_cfg_serp, 0);
  set_label_text(serp_lbl, s_snap->test_serpentine ? lang.serpentine_on
                                                      : lang.serpentine_off);
  set_text_color(serp_lbl,
                              s_snap->test_serpentine ? C_BG : C_TEXT, 0);
  set_bg_color(s_cfg_serp,
                            s_snap->test_serpentine ? C_OK : C_PANEL2, 0);
  set_label_text(s_cfg_status,
                    s_snap->config_dirty ? lang.unsaved_changes : lang.saved);
  set_text_color(s_cfg_status,
                              s_snap->config_dirty ? C_WARN : C_OK, 0);

  }
  if (s_screen == UI_SCREEN_MOTION) {
    if (s_snap->drum_circumference_0p1mm == 0) {
      set_label_text(s_motion_val[UI_MOTION_DRUM], lang.default_value);
    } else {
      set_label_text_fmt(s_motion_val[UI_MOTION_DRUM], "%u.%u",
                         (unsigned)(s_snap->drum_circumference_0p1mm / 10u),
                         (unsigned)(s_snap->drum_circumference_0p1mm % 10u));
    }
    set_label_text_fmt(s_motion_val[UI_MOTION_V_MAX], "%u",
                       (unsigned)s_snap->v_max_mm_s);
    set_label_text_fmt(s_motion_val[UI_MOTION_A_MAX], "%u.%02u",
                       (unsigned)(s_snap->a_max_0p01m_s2 / 100u),
                       (unsigned)(s_snap->a_max_0p01m_s2 % 100u));
    set_label_text_fmt(s_motion_val[UI_MOTION_MAX_STEPS], "%u",
                       (unsigned)s_snap->max_steps_s);
    set_label_text_fmt(s_motion_val[UI_MOTION_HOME_PRE], "%u",
                       (unsigned)s_snap->home_pre_down_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_HOME_CRAWL], "%u",
                       (unsigned)s_snap->home_crawl_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_HOME_CRAWL_SPEED], "%u.%u",
                       (unsigned)(s_snap->home_crawl_speed_0p1mm_s / 10u),
                       (unsigned)(s_snap->home_crawl_speed_0p1mm_s % 10u));
    set_label_text_fmt(s_motion_val[UI_MOTION_HOME_POST], "%u",
                       (unsigned)s_snap->home_post_down_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_HOME_POS0], "%u",
                       (unsigned)s_snap->home_pos0_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_JOG_MARGIN], "%u",
                       (unsigned)s_snap->jog_margin_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_JOG_DIST], "%u",
                       (unsigned)s_snap->jog_distance_mm);
    set_label_text_fmt(s_motion_val[UI_MOTION_JOG_SPEED], "%u",
                       (unsigned)s_snap->jog_speed_mm_s);
    set_label_text_fmt(s_motion_val[UI_MOTION_MOVE_MS], "%u",
                       (unsigned)s_snap->move_to_duration_ms);
    set_label_text_fmt(s_motion_derived[0], "steps/mm %lu.%02lu",
                       (unsigned long)(s_snap->motion_steps_per_mm_x100 / 100u),
                       (unsigned long)(s_snap->motion_steps_per_mm_x100 % 100u));
    set_label_text_fmt(s_motion_derived[1], "v_eff %lu mm/s  a %lu /s2",
                       (unsigned long)s_snap->motion_v_eff_mm_s,
                       (unsigned long)s_snap->motion_a_steps_s2);
    set_label_text_fmt(s_motion_derived[2], "stroke %lu st",
                       (unsigned long)s_snap->motion_stroke_steps);
    set_label_text(s_motion_derived[3], lang.saved);
  }
  if (s_screen == UI_SCREEN_CAN) {
  /* CAN scope */
  if (!s_snap->can_running) {
    set_label_text(s_can_bus, lang.status_stopped);
    set_text_color(s_can_bus, C_MUTED, 0);
  } else if (s_snap->can_bus_off) {
    set_label_text(s_can_bus, lang.bus_off);
    set_text_color(s_can_bus, C_ERR, 0);
  } else {
    set_label_text(s_can_bus, lang.bus_ok);
    set_text_color(s_can_bus, C_OK, 0);
  }
  set_label_text_fmt(s_can_summary,
                        "rx %lu/s  %lu ids  tx %lu sent  %lu rej  %lu drop",
                        (unsigned long)s_snap->can_rate_1s,
                        (unsigned long)s_snap->can_unique_ids,
                        (unsigned long)s_snap->can_tx_frames,
                        (unsigned long)s_snap->can_tx_failed,
                        (unsigned long)s_snap->can_rx_dropped);
  uint32_t can_hash = 2166136261u;
  for (int i = 0; i < s_snap->can_entry_count; ++i) {
    const ui_can_entry_t *e = &s_snap->can_entries[i];
    can_hash = (can_hash ^ e->identifier) * 16777619u;
    can_hash = (can_hash ^ e->frame_count) * 16777619u;
    can_hash = (can_hash ^ e->interval_ms) * 16777619u;
    for (int b = 0; b < e->data_len; ++b) {
      can_hash = (can_hash ^ e->data[b]) * 16777619u;
    }
  }
  can_hash = (can_hash ^ s_snap->can_rate_1s) * 16777619u;
  can_hash = (can_hash ^ s_snap->can_dropped) * 16777619u;
  if (s_screen == UI_SCREEN_CAN && can_hash != s_can_shown_hash) {
    const uint32_t can_now = lv_tick_get();
    if (s_can_last_ms == 0 || (uint32_t)(can_now - s_can_last_ms) >= 1000u) {
      s_can_shown_hash = can_hash;
      s_can_last_ms = can_now;
      can_refresh_rows();
    }
  }

  }
  if (s_screen == UI_SCREEN_UPGRADE) {
  /* Upgrade — one page of 30 tiles, 6 columns by 5 rows. */
  int versioned = 0;
  int done = 0;
  uint32_t up_hash = 2166136261u;
  up_hash = (up_hash ^ s_snap->upgrade_image_build) * 16777619u;
  up_hash = (up_hash ^ (uint32_t)s_snap->upgrade_done) * 16777619u;
  up_hash = (up_hash ^ (uint32_t)s_snap->upgrade_yellow_board) * 16777619u;
  /* Selection is only visible on this screen; rebuild when it moves. */
  up_hash = (up_hash ^ (uint32_t)s_snap->selected_node) * 16777619u;
  for (const char *p = s_snap->upgrade_image_version; *p != '\0'; ++p)
    up_hash = (up_hash ^ (uint8_t)*p) * 16777619u;
  for (int i = 0; i < s_snap->node_count; ++i) {
    const ui_node_t *n = &s_snap->nodes[i];
    if (n->version_seen) versioned++;
    if (n->upgrade_state == UI_UPG_DONE) done++;
    up_hash = (up_hash ^ n->board_id) * 16777619u;
    up_hash = (up_hash ^ n->upgrade_state) * 16777619u;
    up_hash = (up_hash ^ n->upgrade_color) * 16777619u;
    up_hash = (up_hash ^ n->upgrade_progress) * 16777619u;
    /* The tile text carries the reported version and the reason, so they
     * must be in the hash or a version reply leaves the page stale. */
    up_hash = (up_hash ^ (n->version_seen ? 1u : 0u)) * 16777619u;
    up_hash = (up_hash ^ n->current_build) * 16777619u;
    for (const char *p = n->sw_version; *p != '\0'; ++p)
      up_hash = (up_hash ^ (uint8_t)*p) * 16777619u;
    for (const char *p = n->upgrade_result; *p != '\0'; ++p)
      up_hash = (up_hash ^ (uint8_t)*p) * 16777619u;
  }
  if (up_hash != s_upgrade_shown_hash) {
    s_upgrade_shown_hash = up_hash;
    lv_obj_clean(s_upgrade_tiles);
    const int cols = 6;
    const int tw = 107, th = 42, gap = 3;
    const int x0 = (688 - (cols * tw + (cols - 1) * gap)) / 2;
    for (int slot = 0; slot < 30; ++slot) {
      const ui_node_t *n =
          (slot < s_snap->node_count) ? &s_snap->nodes[slot] : nullptr;
      const int col = slot % cols;
      const int row = slot / cols;
      lv_obj_t *tile = lv_obj_create(s_upgrade_tiles);
      lv_obj_remove_style_all(tile);
      lv_obj_set_pos(tile, x0 + col * (tw + gap), row * (th + gap));
      lv_obj_set_size(tile, tw, th);
      lv_obj_set_style_radius(tile, 6, 0);
      lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(tile, 1, 0);
      lv_obj_set_style_pad_all(tile, 0, 0);
      lv_obj_set_style_shadow_width(tile, 0, 0);
      lv_color_t bg = C_PANEL2;
      lv_color_t border = C_LINE;
      lv_color_t fg = C_TEXT;
      const char *phase = "";
      if (n != nullptr) {
        switch (n->upgrade_color) {
          case UI_UPG_COLOR_RED:
            /* Fleet core calls an outdated board "red".  On the panel red
             * means fault, so keep it neutral.  It is only "queued" while an
             * upgrade is actually running; at rest it is "outdated". */
            bg = C_PANEL2; border = C_LINE; fg = C_TEXT;
            phase = s_snap->upgrade_active ? lang.queued : lang.outdated;
            break;
          case UI_UPG_COLOR_YELLOW:
            bg = C_WARN; border = C_WARN; fg = C_BG;
            switch (n->upgrade_state) {
              case UI_UPG_ENTERING: phase = "enter"; break;
              case UI_UPG_CONNECTING: phase = "connect"; break;
              case UI_UPG_WRITING: phase = "write"; break;
              case UI_UPG_VERIFYING: phase = "verify"; break;
              case UI_UPG_REBOOTING: phase = "reboot"; break;
              default: phase = "wait"; break;
            }
            break;
          case UI_UPG_COLOR_GREEN:
            bg = C_OK; border = C_OK; fg = C_BG; phase = "done"; break;
          case UI_UPG_COLOR_FAILED:
            bg = C_ERR; border = C_ERR; fg = lv_color_white();
            phase = "failed"; break;
          case UI_UPG_COLOR_DIM:
          default:
            bg = C_OFF; border = C_LINE; fg = C_MUTED;
            /* The reason is useful: "version unknown" means the node did
             * not answer the VERSION query, so the fleet cannot decide. */
            if (n->upgrade_result[0] &&
                std::strcmp(n->upgrade_result, "version unknown") != 0)
              phase = n->upgrade_result;
            else if (n->version_seen)
              phase = lang.not_queued;
            else
              phase = lang.no_version;
            break;
        }
        lv_obj_add_event_cb(tile, on_upgrade_row, LV_EVENT_CLICKED,
                            (void *)(intptr_t)slot);
      } else {
        bg = C_OFF; fg = C_MUTED;
      }
      set_bg_color(tile, bg, 0);
      set_border_color(tile, border, 0);
      /* The tile is the board selector: mark the selected one with the
       * accent ring so a tap on the list has a visible effect. */
      const bool is_selected =
          (n != nullptr && slot == s_snap->selected_node);
      if (is_selected) {
        set_border_color(tile, C_ACCENT, 0);
        lv_obj_set_style_border_width(tile, 3, 0);
      }
      char id[8];
      if (n != nullptr && n->board_id >= 0)
        std::snprintf(id, sizeof(id), "%02d", n->board_id);
      else
        std::snprintf(id, sizeof(id), "--");
      lv_obj_t *idlabel = make_label(tile, id, &lv_font_ss_montserrat_12, fg);
      lv_obj_set_pos(idlabel, 6, 3);
      lv_obj_set_width(idlabel, 18);
      lv_label_set_long_mode(idlabel, LV_LABEL_LONG_CLIP);
      if (n != nullptr) {
        const char *ver = (n->version_seen && n->sw_version[0])
                              ? n->sw_version
                              : "--";
        lv_obj_t *verlabel = make_label(tile, ver, &lv_font_ss_montserrat_12, fg);
        lv_obj_set_pos(verlabel, 28, 3);
        lv_obj_set_width(verlabel, 73);
        lv_obj_set_style_text_align(verlabel, LV_TEXT_ALIGN_RIGHT, 0);
        lv_label_set_long_mode(verlabel, LV_LABEL_LONG_CLIP);
      }
      char phase_txt[20];
      if (n != nullptr && n->upgrade_state == UI_UPG_WRITING &&
          n->upgrade_color == UI_UPG_COLOR_YELLOW) {
        std::snprintf(phase_txt, sizeof(phase_txt), "write %u%%",
                      (unsigned)n->upgrade_progress);
        phase = phase_txt;
      }
      lv_obj_t *pl = make_label(tile, phase, &lv_font_ss_montserrat_10, fg);
      lv_obj_set_pos(pl, 6, 24);
      lv_obj_set_width(pl, 95);
      lv_label_set_long_mode(pl, LV_LABEL_LONG_CLIP);
    }
  }
  char head[128];
  if (s_snap->upgrade_image_build != 0) {
    std::snprintf(head, sizeof(head), "NODE %s  %lu  %s  %d/30  %s",
                  s_snap->upgrade_image_version[0]
                      ? s_snap->upgrade_image_version
                      : "--",
                  (unsigned long)s_snap->upgrade_image_build,
                  s_snap->upgrade_source[0] ? s_snap->upgrade_source : lang.key_sd,
                  s_snap->upgrade_done, s_snap->upgrade_status);
  } else {
    std::snprintf(head, sizeof(head),
                  "no image selected   %d/30   %s",
                  s_snap->upgrade_done,
                  s_snap->upgrade_status[0] ? s_snap->upgrade_status : lang.state_idle);
  }
  set_label_text(s_upgrade_summary, head);
  set_label_text(s_upgrade_status,
                    s_snap->upgrade_status[0] ? s_snap->upgrade_status : lang.state_idle);
  set_text_color(s_upgrade_status,
                              s_snap->upgrade_active ? C_WARN : C_MUTED, 0);
  set_bar_value(s_upgrade_progress, s_snap->upgrade_progress, LV_ANIM_OFF);
  const char *gh = s_snap->github_status[0] ? s_snap->github_status
                                            : lang.not_queried;
  lv_color_t gh_color = C_MUTED;
  if (!s_snap->wifi_connected) {
    gh = lang.connect_to_check;
  } else if (std::strncmp(gh, "newer", 5) == 0 ||
             std::strncmp(gh, "node", 4) == 0) {
    gh_color = C_WARN;
  } else if (std::strncmp(gh, "same", 4) == 0 ||
             std::strncmp(gh, "older", 5) == 0) {
    gh_color = C_OK;
  } else if (std::strncmp(gh, "error", 5) == 0) {
    gh_color = C_ERR;
  }
  set_label_text(s_upg_github_status, gh);
  set_text_color(s_upg_github_status, gh_color, 0);
  if (s_snap->wifi_connected) {
    lv_obj_clear_state(s_upg_github_check, LV_STATE_DISABLED);
    if (s_snap->github_update_available)
      lv_obj_clear_state(s_upg_github_install, LV_STATE_DISABLED);
    else
      lv_obj_add_state(s_upg_github_install, LV_STATE_DISABLED);
  } else {
    lv_obj_add_state(s_upg_github_check, LV_STATE_DISABLED);
    lv_obj_add_state(s_upg_github_install, LV_STATE_DISABLED);
  }
  if (s_upgrade_stop != nullptr) {
    if (s_snap->upgrade_active) lv_obj_clear_state(s_upgrade_stop, LV_STATE_DISABLED);
    else lv_obj_add_state(s_upgrade_stop, LV_STATE_DISABLED);
  }
  if (s_upgrade_selected != nullptr) {
    if (s_snap->node_count > 0 && !s_snap->upgrade_active)
      lv_obj_clear_state(s_upgrade_selected, LV_STATE_DISABLED);
    else
      lv_obj_add_state(s_upgrade_selected, LV_STATE_DISABLED);
  }

  /* Panel image source, next to the node image: one firmware screen owns
   * both.  The SD path needs no network; the GitHub path needs CONNECTED. */
  const bool panel_ready = s_snap->panel_image_ready;
  if (panel_ready) lv_obj_clear_state(s_upg_panel_update, LV_STATE_DISABLED);
  else lv_obj_add_state(s_upg_panel_update, LV_STATE_DISABLED);
  const char *panel_text = s_snap->panel_status;
  if (!panel_ready) {
    panel_text = lang.no_image_on_sd;
  } else if (panel_text[0] == '\0' || std::strcmp(panel_text, "idle") == 0) {
    panel_text = lang.ready_to_load;
  }
  set_label_text(s_upg_panel_status, panel_text);
  lv_color_t panel_color = panel_ready ? C_OK : C_MUTED;
  if (std::strncmp(panel_text, "error", 5) == 0 ||
      std::strstr(panel_text, "failed") != nullptr)
    panel_color = C_ERR;
  set_text_color(s_upg_panel_status, panel_color, 0);

  }
  if (s_screen == UI_SCREEN_HOME_ALL) {
  /* Board overview: 30 tiles with four per-axis flags.  Green = homed,
   * red = failed, yellow = homing, blue = assigned but not homed, gray =
   * never homed and not assigned.  Homing does not require a grid position,
   * so a homed axis is green even when it is not assigned yet. */
  uint32_t h = 2166136261u;
  h = (h ^ (uint32_t)s_snap->home_all_active) * 16777619u;
  h = (h ^ (uint32_t)s_snap->home_all_axis) * 16777619u;
  h = (h ^ (uint32_t)s_snap->home_all_mode) * 16777619u;
  h = (h ^ (uint32_t)s_home_selected) * 16777619u;
  for (int i = 0; i < s_snap->node_count; ++i) {
    const ui_node_t *n = &s_snap->nodes[i];
    h = (h ^ (uint32_t)n->board_id) * 16777619u;
    h = (h ^ (uint32_t)n->online) * 16777619u;
    h = (h ^ n->axis_assigned) * 16777619u;
    h = (h ^ n->axis_failed) * 16777619u;
    h = (h ^ n->axis_active) * 16777619u;
    h = (h ^ n->homed_mask) * 16777619u;
    h = (h ^ n->state) * 16777619u;
  }
  if (h != s_home_shown_hash) {
    s_home_shown_hash = h;
    lv_obj_clean(s_home_tiles);
    const int cols = 6, tw = 107, th = 56, gap = 4;
    const int x0 = (688 - (cols * tw + (cols - 1) * gap)) / 2;
    for (int slot = 0; slot < 30; ++slot) {
      const ui_node_t *n =
          (slot < s_snap->node_count) ? &s_snap->nodes[slot] : nullptr;
      const int col = slot % cols;
      const int row = slot / cols;
      lv_obj_t *tile = lv_obj_create(s_home_tiles);
      lv_obj_remove_style_all(tile);
      lv_obj_set_pos(tile, x0 + col * (tw + gap), row * (th + gap));
      lv_obj_set_size(tile, tw, th);
      lv_obj_set_style_radius(tile, 6, 0);
      set_bg_color(tile, C_PANEL, 0);
      lv_obj_set_style_bg_opa(tile, LV_OPA_COVER, 0);
      lv_obj_set_style_border_width(tile, 1, 0);
      const bool selected = (slot == s_home_selected);
      set_border_color(tile, selected ? C_ACCENT : C_LINE, 0);
      lv_obj_set_style_border_width(tile, selected ? 2 : 1, 0);
      lv_obj_set_style_pad_all(tile, 0, 0);
      lv_obj_add_flag(tile, LV_OBJ_FLAG_CLICKABLE);
      lv_obj_add_event_cb(tile, on_home_tile, LV_EVENT_CLICKED,
                          (void *)(intptr_t)slot);
      lv_obj_set_style_shadow_width(tile, 0, 0);
      if (n == nullptr) {
        lv_obj_t *l = make_label(tile, "--", &lv_font_ss_montserrat_12, C_MUTED);
        lv_obj_set_pos(l, 6, 2);
        continue;
      }
      char id[8];
      if (n->board_id >= 0)
        std::snprintf(id, sizeof(id), "%02d", n->board_id);
      else
        std::snprintf(id, sizeof(id), "--");
      lv_obj_t *idl = make_label(tile, id, &lv_font_ss_montserrat_12,
                                 n->online ? C_TEXT : C_MUTED);
      lv_obj_set_pos(idl, 6, 2);
      for (int a = 0; a < 4; ++a) {
        lv_color_t bg = C_OFF;
        lv_color_t fg = C_MUTED;
        switch (pc_home_tile_state(n->axis_failed, n->homed_mask,
                                   n->axis_assigned, n->axis_active, a)) {
          case PC_HOME_TILE_FAILED:
            bg = C_ERR;
            fg = lv_color_white();
            break;
          case PC_HOME_TILE_HOMING:
            bg = C_WARN;
            fg = C_BG;
            break;
          case PC_HOME_TILE_HOMED:
            bg = C_OK;
            fg = C_BG;
            break;
          case PC_HOME_TILE_ASSIGNED:
            bg = C_ACCENT;
            fg = C_BG;
            break;
          case PC_HOME_TILE_OFF:
          default:
            break;
        }
        lv_obj_t *sq = lv_obj_create(tile);
        lv_obj_remove_style_all(sq);
        lv_obj_set_pos(sq, 6 + a * 25, 28);
        lv_obj_set_size(sq, 22, 22);
        lv_obj_set_style_radius(sq, 4, 0);
        set_bg_color(sq, bg, 0);
        lv_obj_set_style_bg_opa(sq, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(sq, 0, 0);
        char ax[4];
        std::snprintf(ax, sizeof(ax), "%d", a);
        lv_obj_t *al = make_label(sq, ax, &lv_font_ss_montserrat_12, fg);
        lv_obj_center(al);
      }
    }
  }
  char st[64];
  int power_board = -1;
  if (s_home_selected >= 0 && s_home_selected < s_snap->node_count) {
    const ui_node_t *n = &s_snap->nodes[s_home_selected];
    if (n->used && n->board_id >= 0) power_board = n->board_id;
  }
  if (s_snap->home_all_active) {
    std::snprintf(st, sizeof(st), lang.fmt_axis_power,
                  s_snap->home_all_mode ? lang.level_double : lang.level_normal,
                  (unsigned)(s_snap->home_all_axis + 1),
                  power_board >= 0 ? lang.scope_board : lang.scope_all);
  } else if (power_board >= 0) {
    std::snprintf(st, sizeof(st), lang.fmt_idle_power_board,
                  power_board);
  } else {
    std::snprintf(st, sizeof(st), "%s", lang.fmt_idle_power_all);
  }
  set_label_text(s_home_status, st);
  set_text_color(s_home_status,
                              s_snap->home_all_active ? C_WARN : C_MUTED, 0);
  char sum[48];
  std::snprintf(sum, sizeof(sum), lang.fmt_board_count, s_snap->node_count);
  set_label_text(s_home_summary, sum);
  if (s_home_start != nullptr) {
    if (s_snap->home_all_active) {
      lv_obj_add_state(s_home_start, LV_STATE_DISABLED);
      lv_obj_add_state(s_home_start_x2, LV_STATE_DISABLED);
      lv_obj_clear_state(s_home_stop, LV_STATE_DISABLED);
    } else {
      lv_obj_clear_state(s_home_start, LV_STATE_DISABLED);
      lv_obj_clear_state(s_home_start_x2, LV_STATE_DISABLED);
      lv_obj_add_state(s_home_stop, LV_STATE_DISABLED);
    }
  }

  }
  if (s_screen == UI_SCREEN_POSE) {
    for (int i = 0; i < 6; ++i) {
      const bool selected = (i == s_pose_selected);
      if (s_pose_row_btn[i] != nullptr) {
        set_bg_color(s_pose_row_btn[i], selected ? C_ACCENT : C_PANEL2, 0);
        set_border_color(s_pose_row_btn[i], selected ? C_ACCENT : C_LINE, 0);
      }
    }
    set_label_text_fmt(s_pose_val, "%u", (unsigned)s_pose_transition_ms);
    set_label_text(s_pose_status,
                   s_snap->pose_status[0] ? s_snap->pose_status : "");
    set_text_color(s_pose_status, C_MUTED, 0);
  }
  if (s_screen == UI_SCREEN_WIFI) {
  /* Network screen */
  uint32_t wifi_hash = 2166136261u;
  for (const char *p = s_snap->wifi_state; *p != '\0'; ++p)
    wifi_hash = (wifi_hash ^ (uint8_t)*p) * 16777619u;
  wifi_hash = (wifi_hash ^ (uint32_t)s_snap->wifi_scan_count) * 16777619u;
  wifi_hash = (wifi_hash ^ (uint32_t)s_wifi_selected_index) * 16777619u;
  for (int i = 0; i < s_snap->wifi_scan_count; ++i)
    for (const char *p = s_snap->wifi_scan_ssid[i]; *p != '\0'; ++p)
      wifi_hash = (wifi_hash ^ (uint8_t)*p) * 16777619u;
  if (s_wifi_selected_index >= s_snap->wifi_scan_count)
    s_wifi_selected_index = -1;
  if (wifi_hash != s_wifi_shown_hash) {
    s_wifi_shown_hash = wifi_hash;
    lv_obj_clean(s_wifi_list);
    for (int i = 0; i < s_snap->wifi_scan_count && i < UI_MAX_WIFI_SCAN; ++i) {
      char row[56];
      std::snprintf(row, sizeof(row), "%s  %s  %d dBm",
                    s_snap->wifi_scan_ssid[i],
                    s_snap->wifi_scan_auth[i][0] ? s_snap->wifi_scan_auth[i]
                                                 : "--",
                    (int)s_snap->wifi_scan_rssi[i]);
      lv_obj_t *b = make_button(s_wifi_list, row, 264, 44, on_wifi_row,
                                (void *)(intptr_t)i);
      lv_obj_set_style_text_font(b, &lv_font_ss_montserrat_14, 0);
    }
  }
  const bool wifi_connected = s_snap->wifi_connected;
  const bool wifi_ap = std::strcmp(s_snap->wifi_state, "AP_SETUP") == 0;
  const bool wifi_off = std::strcmp(s_snap->wifi_state, "OFF") == 0;
  const bool wifi_connecting =
      std::strcmp(s_snap->wifi_state, "CONNECTING") == 0;
  const bool scanning = s_snap->wifi_scanning;

  if (s_wifi_selected_index >= 0 &&
      s_wifi_selected_index < s_snap->wifi_scan_count) {
    set_label_text(s_wifi_selected,
                      s_snap->wifi_scan_ssid[s_wifi_selected_index]);
  } else if (!wifi_ap && s_snap->wifi_has_credentials &&
             s_snap->wifi_ssid[0] != '\0') {
    set_label_text(s_wifi_selected, s_snap->wifi_ssid);
  } else {
    set_label_text(s_wifi_selected, "--");
  }
  if (!s_snap->wifi_has_credentials) s_wifi_sta_seeded = false;
  if (!wifi_ap && !s_wifi_sta_seeded && s_snap->wifi_has_credentials) {
    lv_textarea_set_text(s_wifi_pass, s_snap->wifi_password);
    s_wifi_sta_seeded = true;
  }

  /* AP mode uses the whole content area: join QR, configuration, browser QR. */
  if (wifi_ap) {
    set_hidden(s_wifi_ap_panel, false);
    set_hidden(s_wifi_list_panel, true);
    set_hidden(s_wifi_connect_panel, true);
    set_hidden(s_wifi_service_panel, true);
    char payload[192];
    const char *ssid = s_snap->wifi_ap_ssid[0] ? s_snap->wifi_ap_ssid : "";
    const char *pass = s_snap->wifi_ap_password[0] ? s_snap->wifi_ap_password
                                                   : "";
    std::snprintf(payload, sizeof(payload), "WIFI:T:WPA;S:%s;P:%s;H:false;;",
                  ssid, pass);
    uint32_t qr_hash = 2166136261u;
    for (const char *p = payload; *p != '\0'; ++p)
      qr_hash = (qr_hash ^ (uint8_t)*p) * 16777619u;
    if (qr_hash != s_wifi_qr_hash && s_wifi_qr != nullptr) {
      s_wifi_qr_hash = qr_hash;
      lv_qrcode_update(s_wifi_qr, payload, (uint32_t)std::strlen(payload));
    }
    const char *url = "http://192.168.4.1";
    uint32_t url_hash = 2166136261u;
    for (const char *p = url; *p != '\0'; ++p)
      url_hash = (url_hash ^ (uint8_t)*p) * 16777619u;
    if (url_hash != s_wifi_url_qr_hash && s_wifi_url_qr != nullptr) {
      s_wifi_url_qr_hash = url_hash;
      lv_qrcode_update(s_wifi_url_qr, url, (uint32_t)std::strlen(url));
    }
    set_label_text(s_wifi_ap_key,
                      s_snap->wifi_ap_password[0]
                          ? s_snap->wifi_ap_password
                          : "--------");
    set_label_text(s_wifi_ap_name, ssid[0] ? ssid : "SuspendedSpheres");
    set_label_text(s_wifi_ap_reason,
                      s_snap->wifi_reason[0] ? s_snap->wifi_reason : "");
    set_bg_color(
        s_wifi_ap_service, s_snap->service_on ? C_OK : C_PANEL2, 0);
    lv_obj_clear_state(s_wifi_ap_forget, LV_STATE_DISABLED);
    lv_obj_clear_state(s_wifi_ap_admin, LV_STATE_DISABLED);
    if (!s_snap->wifi_has_credentials)
      lv_obj_add_state(s_wifi_ap_forget, LV_STATE_DISABLED);
  } else {
    set_hidden(s_wifi_ap_panel, true);
    set_hidden(s_wifi_list_panel, false);
    set_hidden(s_wifi_connect_panel, false);
    set_hidden(s_wifi_service_panel, false);
  }
  const char *pass_text = lv_textarea_get_text(s_wifi_pass);
  const bool has_new_pair =
      s_wifi_selected_index >= 0 && pass_text != nullptr && pass_text[0] != '\0';
  const bool can_connect = s_snap->wifi_has_credentials || has_new_pair;

  auto set_disabled = [](lv_obj_t *o, bool disabled) {
    if (o == nullptr) return;
    if (disabled) lv_obj_add_state(o, LV_STATE_DISABLED);
    else lv_obj_clear_state(o, LV_STATE_DISABLED);
  };
  auto set_active = [](lv_obj_t *o, bool active) {
    if (o == nullptr) return;
    set_bg_color(o, active ? C_ACCENT : C_PANEL2, 0);
  };

  set_active(s_wifi_mode_off, wifi_off);
  set_active(s_wifi_mode_connect, wifi_connecting || wifi_connected);
  set_active(s_wifi_mode_ap, wifi_ap);
  set_disabled(s_wifi_mode_connect, !can_connect);
  set_disabled(s_wifi_scan_btn, scanning || wifi_connecting);
  set_disabled(s_wifi_connect, !can_connect || scanning || wifi_connecting);
  set_disabled(s_wifi_service, !(wifi_connected || wifi_ap));
  set_disabled(s_wifi_forget, !s_snap->wifi_has_credentials);
  set_disabled(s_wifi_admin_btn, !wifi_ap);

  lv_obj_t *sl = lv_obj_get_child(s_wifi_scan_btn, 0);
  if (sl != nullptr) set_label_text(sl, scanning ? lang.scanning : lang.scan);
  set_bg_color(s_wifi_service,
                            s_snap->service_on ? C_OK : C_PANEL2, 0);

  set_label_text_fmt(s_wifi_status, "%s  %s  service %s",
                        s_snap->wifi_state[0] ? s_snap->wifi_state : lang.off,
                        s_snap->wifi_ip[0] ? s_snap->wifi_ip : "--",
                        s_snap->service_on ? "on" : "off");
  lv_color_t wifi_color = C_MUTED;
  if (wifi_connected) wifi_color = C_OK;
  else if (wifi_ap) wifi_color = C_WARN;
  else if (wifi_connecting) wifi_color = C_WARN;
  set_text_color(s_wifi_status, wifi_color, 0);

  set_label_text(
      s_wifi_ap_info,
      wifi_connected
          ? lang.hint_connect_ap
          : (wifi_off ? lang.hint_wifi_off_2
                      : lang.hint_ap_upload));
  lv_obj_t *connect_lbl = lv_obj_get_child(s_wifi_mode_connect, 0);
  if (connect_lbl != nullptr)
    set_label_text(connect_lbl, wifi_connecting ? lang.connecting : lang.connect);
  if (s_wifi_connect_hint != nullptr) {
    if (wifi_connecting) {
      set_label_text(s_wifi_connect_hint,
                        lang.hint_connecting);
      set_text_color(s_wifi_connect_hint, C_WARN, 0);
    } else if (wifi_connected) {
      set_label_text(s_wifi_connect_hint, lang.msg_connected);
      set_text_color(s_wifi_connect_hint, C_OK, 0);
    } else {
      set_label_text(s_wifi_connect_hint,
                        lang.hint_wifi_no_selection);
      set_text_color(s_wifi_connect_hint, C_MUTED, 0);
    }
  }
  set_label_text(s_wifi_reason,
                    s_snap->wifi_reason[0]
                        ? s_snap->wifi_reason
                        : (wifi_off ? lang.hint_wifi_off
                                    : ""));

  }
  if (s_screen == UI_SCREEN_SETTINGS) {
  /* System */
  const bool wifi_present = s_snap->wifi_present;
  const char *wifi_state =
      s_snap->wifi_state[0] ? s_snap->wifi_state : lang.off;
  set_label_text(s_set_wifi, wifi_present ? wifi_state : lang.not_compiled);
  lv_color_t state_color = C_MUTED;
  if (std::strcmp(wifi_state, "CONNECTED") == 0) state_color = C_OK;
  else if (std::strcmp(wifi_state, "FAILED") == 0) state_color = C_ERR;
  else if (wifi_present && std::strcmp(wifi_state, "OFF") != 0)
    state_color = C_WARN;
  set_text_color(s_set_wifi, state_color, 0);
  set_label_text(s_set_ip, s_snap->wifi_ip[0] ? s_snap->wifi_ip : "--");
  set_label_text_fmt(s_set_boards, lang.fmt_online,
                        (unsigned long)s_snap->online_boards,
                        (unsigned long)s_snap->discovered_boards);
  set_label_text_fmt(s_set_positions, lang.fmt_assigned,
                        (unsigned long)s_snap->assigned_positions,
                        (unsigned long)s_snap->capacity);
  if (s_snap->sd_present) {
    set_label_text_fmt(s_set_sd, lang.fmt_storage,
                          s_snap->sd_fly_images, s_snap->sd_panel_images,
                          (unsigned long)(s_snap->sd_free_mb / 1024u));
    set_text_color(s_set_sd, C_TEXT, 0);
  } else {
    set_label_text(s_set_sd, lang.no_card);
    set_text_color(s_set_sd, C_MUTED, 0);
  }
  if (s_snap->upgrade_image_version[0]) {
    set_label_text_fmt(s_set_node_image, "%s  %s",
                          s_snap->upgrade_image_version,
                          s_snap->upgrade_source[0] ? s_snap->upgrade_source
                                                    : lang.key_sd);
  } else {
    set_label_text(s_set_node_image, "--");
  }
  set_label_text_fmt(s_set_can, "%s %s",
                        s_snap->can_running ? lang.state_running : lang.state_stopped,
                        s_snap->can_mock ? "MOCK" : "HW");
  set_label_text(s_set_firmware, s_snap->firmware_version);
  set_label_text_fmt(s_set_boot, "%lu", (unsigned long)s_snap->boot_count);
  set_label_text_fmt(s_set_uptime, lang.fmt_seconds, (unsigned long)s_snap->uptime_s);
  set_label_text_fmt(s_set_capacity, lang.fmt_positions,
                        (unsigned long)s_snap->capacity);
  set_label_text(s_set_ota,
                    s_snap->ota_last_result[0] ? s_snap->ota_last_result
                                               : "--");
  lv_color_t ota_color = C_MUTED;
  if (s_snap->ota_last_result[0]) {
    if (std::strncmp(s_snap->ota_last_result, "rollback", 8) == 0)
      ota_color = C_ERR;
    else if (std::strncmp(s_snap->ota_last_result, "validated", 9) == 0)
      ota_color = C_OK;
    else
      ota_color = C_WARN;
  }
  set_text_color(s_set_ota, ota_color, 0);

  /* Display timeout is a five-way choice, not a hidden cycle: show which
   * value is active instead of only its text. */
  static const uint16_t kDisplayValues[5] = {0, 30, 60, 300, 3600};
  for (int i = 0; i < 5; ++i) {
    const bool active = (s_snap->display_timeout_s == kDisplayValues[i]);
    set_bg_color(s_disp_btn[i], active ? C_ACCENT : C_PANEL2, 0);
    set_border_color(s_disp_btn[i], active ? C_ACCENT : C_LINE, 0);
  }
  for (int i = 0; i < 2; ++i) {
    const bool active = s_snap->display_rot180 == (i == 1);
    set_bg_color(s_rot_btn[i], active ? C_ACCENT : C_PANEL2, 0);
    set_border_color(s_rot_btn[i], active ? C_ACCENT : C_LINE, 0);
  }

  /* LANGUAGE selector (lang-06): accent the active language. */
  const lang_t active_lang = lang_current();
  for (int i = 0; i < LANG_COUNT; ++i) {
    const bool active = (i == (int)active_lang);
    set_bg_color(s_lang_btn[i], active ? C_ACCENT : C_PANEL2, 0);
    set_border_color(s_lang_btn[i], active ? C_ACCENT : C_LINE,
                                  0);
  }
  set_label_text(s_lang_lbl, lang.language);

  /* SERVICE hub footer: the three facts that decide what to do next. */
  set_label_text_fmt(s_diag_can, lang.fmt_can_status_2,
                        s_snap->can_running ? lang.state_running : lang.state_stopped,
                        s_snap->can_mock ? "MOCK" : "HW",
                        (unsigned long)s_snap->online_boards,
                        (unsigned long)s_snap->discovered_boards,
                        (unsigned long)s_snap->assigned_positions,
                        (unsigned long)s_snap->capacity);
  set_label_text_fmt(s_diag_radio, lang.fmt_wifi_panel,
                        wifi_state,
                        s_snap->wifi_ip[0] ? s_snap->wifi_ip : "--",
                        s_snap->firmware_version);
  set_text_color(
      s_diag_radio,
      s_snap->wifi_connected ? C_OK
                             : (std::strcmp(wifi_state, "OFF") == 0 ? C_MUTED
                                                                    : C_WARN),
      0);
  if (s_snap->upgrade_image_version[0]) {
    set_label_text_fmt(s_diag_fly, lang.fmt_fly_image,
                          s_snap->upgrade_image_version,
                          (unsigned long)s_snap->upgrade_image_build,
                          s_snap->upgrade_source[0] ? s_snap->upgrade_source
                                                    : lang.key_sd);
  } else {
    set_label_text(s_diag_fly, lang.fmt_fly_image_none);
  }

  }
  if (s_screen == UI_SCREEN_LOG) {
  /* Log */
  uint32_t log_hash = 2166136261u;
  for (const char *p = s_snap->log_text; *p != '\0'; ++p) {
    log_hash = (log_hash ^ (uint8_t)*p) * 16777619u;
  }
  const uint32_t now = lv_tick_get();
  if (log_hash != s_log_hash &&
      (s_log_last_ms == 0 || (uint32_t)(now - s_log_last_ms) >= 500u)) {
    s_log_hash = log_hash;
    s_log_last_ms = now;
    lv_textarea_set_text(s_log_text, s_snap->log_text);
  }
  set_label_text_fmt(s_log_status, lang.fmt_boot_info,
                        (unsigned long)s_snap->boot_count,
                        (unsigned)s_snap->last_watchpoint,
                        s_snap->firmware_version);
  }
}
