/*
 * ui_model — the only data that crosses between firmware logic and LVGL.
 *
 * ui/ must compile on the Mac host harness without Arduino or ESP-IDF, so it
 * includes only this header and lvgl.h. Firmware fills a snapshot and wires
 * the action callbacks; the host harness fills a mock snapshot and runs the
 * same screen code.
 */

#ifndef UI_MODEL_H
#define UI_MODEL_H

#include <stdbool.h>
#include <stdint.h>

#include "lang.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_MAX_NODES      30
#define UI_MAX_POSITIONS  120
#define UI_GRID_MAX_COLS  12
#define UI_GRID_MAX_ROWS  12
#define UI_LOG_BYTES      4096
#define UI_MAX_CAN_IDS    256
#define UI_MAX_ANIMATIONS 32
#define UI_MAX_WIFI_SCAN  12
#define UI_ANIM_NAME_LEN  40

/* Mirrors MC_HEALTH_VALID_* in motion_core.h. The UI model stays free of
 * the shared core header so the host harness compiles without it. */
#define UI_HEALTH_VALID_MCU        0x01u
#define UI_HEALTH_VALID_NTC_T0     0x02u
#define UI_HEALTH_VALID_NTC_BED    0x04u
#define UI_HEALTH_VALID_DRV_STATUS 0x08u

/* Mirrors fleet_core fl_color_t and fl_state_t without including the core. */
#define UI_UPG_COLOR_RED     0u
#define UI_UPG_COLOR_YELLOW  1u
#define UI_UPG_COLOR_GREEN   2u
#define UI_UPG_COLOR_DIM     3u
#define UI_UPG_COLOR_FAILED  4u

#define UI_UPG_IDLE       0u
#define UI_UPG_QUEUED     1u
#define UI_UPG_ENTERING   2u
#define UI_UPG_CONNECTING 3u
#define UI_UPG_WRITING    4u
#define UI_UPG_VERIFYING  5u
#define UI_UPG_REBOOTING  6u
#define UI_UPG_DONE       7u
#define UI_UPG_FAILED     8u
#define UI_UPG_SKIPPED    9u

typedef struct {
  bool used;
  uint8_t uuid[6];
  int board_id;       /* -1 unassigned */
  bool online;
  bool status_seen;
  uint8_t state;      /* mc_status state */
  uint8_t fault_flags;
  uint8_t buffer_depth;
  bool health_seen;
  uint32_t health_age_ms;
  int8_t mcu_temp_c;
  uint8_t otpw_mask;
  uint8_t ot_mask;
  uint8_t diag_mask;
  uint8_t diag_suspect_mask;  /* DIAG held high, registers clean (todo/15) */
  int8_t ntc_t0_c;
  int8_t ntc_bed_c;
  uint8_t health_valid;
  uint8_t health_seq;
  uint8_t homed_mask;   /* bits 0…3 */
  uint8_t axis_assigned; /* bits 0…3: grid position assigned to this axis */
  uint8_t axis_failed;   /* bits 0…3: last HOME ALL failed */
  uint8_t axis_active;   /* 0xFF none, else 0…3 homing now */
  /* Bits 0…3: the panel commanded DISENGAGE for this axis (driver
   * de-energised, stored zero retired); cleared when the axis is
   * re-energised (HOME, HOME x2, jog, move-to, board PWR ON). */
  uint8_t disengaged_mask;
  bool version_seen;
  char sw_version[24];
  uint8_t version_flags;   /* bit 0 dirty */
  uint32_t current_build;  /* 0 unknown */
  uint32_t version_age_ms;
  int assigned_positions;
  bool span_seen;
  uint8_t span_axis;
  uint8_t span_status;
  uint16_t span_turns_x100;
  uint32_t span_age_ms;
  /* Position from the endstop (type 15 payout folded with the global
   * geometry), 0.1 mm.  axis_pos_valid bits 0…3. */
  bool position_seen;
  uint8_t axis_pos_valid;
  int32_t axis_pos_0p1mm[4];
  /* Stored endstop-to-endstop span per local axis, turns × 100 (0 = none).
   * Read from the persisted span store, not from the last SPAN_REPORT. */
  uint16_t axis_span_turns_x100[4];
  uint8_t upgrade_state;   /* fleet_core fl_state_t */
  uint8_t upgrade_color;   /* fleet_core fl_color_t */
  uint8_t upgrade_progress;
  char upgrade_result[28];
} ui_node_t;

typedef struct {
  bool assigned;
  int node_index;     /* -1 when unassigned */
  uint8_t axis;
} ui_cell_t;

typedef struct {
  char name[UI_ANIM_NAME_LEN];
  uint32_t size_bytes;
  uint32_t duration_ms;
  bool valid;
  bool in_playlist;
} ui_animation_t;

typedef struct {
  uint32_t identifier;
  uint8_t type;
  uint8_t data_len;
  uint8_t data[8];
  uint32_t frame_count;
  uint32_t changed_count;
  uint32_t interval_ms;
  uint32_t interval_min_ms;
  uint32_t interval_max_ms;
} ui_can_entry_t;

typedef struct {
  /* Link and show state */
  bool can_running;
  bool can_mock;
  bool bus_ok;
  bool precaution_hold;
  bool show_playing;
  bool show_cycle;
  int playlist_count;   /* todo/20 D3: animations queued for the playlist */
  int playlist_pos;     /* 1-based position of the current item; 0 = none */
  char hold_reason[64];
  char run_state[24];
  char pattern_name[40];
  uint32_t pattern_ms;
  uint32_t elapsed_ms;
  uint32_t uptime_s;

  /* Commissioning summary */
  uint32_t discovered_boards;
  uint32_t assigned_boards;
  uint32_t online_boards;
  uint32_t discovered_steppers;
  uint32_t assigned_positions;
  uint32_t unassigned_positions;
  uint32_t unassigned_steppers;
  uint32_t capacity;
  uint32_t can_rx_frames;
  uint32_t can_tx_frames;
  uint32_t can_errors;
  uint32_t can_tx_failed;
  uint32_t can_rx_dropped;
  bool can_bus_off;

  /* CAN scope: per-identifier rows and counters */
  int can_entry_count;
  ui_can_entry_t can_entries[UI_MAX_CAN_IDS];
  uint32_t can_rate_1s;
  uint32_t can_dropped;
  uint32_t can_unique_ids;

  /* Nodes */
  int node_count;
  ui_node_t nodes[UI_MAX_NODES];
  int selected_node;

  /* Grid */
  int grid_cols;
  int grid_rows;
  ui_cell_t cells[UI_MAX_POSITIONS];

  /* Configuration */
  uint16_t test_drop_mm;
  uint16_t test_speed_mm_s;
  uint16_t test_step_delay_ms;
  bool test_serpentine;
  uint16_t drum_circumference_0p1mm;   /* 0 = firmware default */
  /* Motion configuration (v6) and the derived readout from the same rule
   * the node uses. */
  uint16_t v_max_mm_s;
  uint16_t a_max_0p01m_s2;
  uint16_t max_steps_s;
  uint16_t home_pre_down_mm;
  uint16_t home_crawl_mm;
  uint16_t home_crawl_speed_0p1mm_s;
  uint16_t home_post_down_mm;
  uint16_t home_pos0_mm;
  uint16_t jog_margin_mm;
  uint16_t jog_distance_mm;
  uint16_t jog_speed_mm_s;
  uint16_t move_to_duration_ms;
  /* Effective max range L_min shown on SHOW and pushed in geometry. */
  uint32_t effective_l_min_0p1mm;
  bool effective_l_min_known;
  bool effective_l_min_cap_clamped;
  uint32_t motion_steps_per_mm_x100;
  uint32_t motion_v_eff_mm_s;
  uint32_t motion_a_steps_s2;
  uint32_t motion_stroke_steps;
  bool test_run_active;
  int test_run_remaining;
  bool config_dirty;

  /* Animation library and selection */
  int animation_count;
  ui_animation_t animations[UI_MAX_ANIMATIONS];
  int selected_animation;
  bool animation_loading;
  char animation_source[24];
  char animation_status[64];
  bool home_required;
  char home_required_text[72];

  /* Panel-orchestrated HOME ALL */
  bool home_all_active;
  uint8_t home_all_axis;   /* 0…3, 0xFF idle */
  uint8_t home_all_mode;   /* 0 normal, 1 double-home span */

  /* Static pose screen (todo 43 amendment). */
  int pose_selected;
  uint16_t pose_transition_ms;
  char pose_status[64];

  /* Paired known boards missing from CAN (todo 28). */
  int missing_paired_count;
  uint8_t missing_paired_ids[UI_MAX_NODES];

  /* Node software upgrade */
  bool upgrade_active;
  uint8_t upgrade_progress;  /* 0…100 */
  char upgrade_status[64];
  char upgrade_image_version[24];
  uint32_t upgrade_image_build;
  char upgrade_source[8];
  int upgrade_done;
  int upgrade_total;
  int upgrade_yellow_board;   /* -1 when none */

  /* Network and service information (read-only on the panel) */
  bool wifi_present;
  bool wifi_connected;
  char wifi_ssid[33];
  char wifi_password[65];
  char wifi_ip[16];
  int16_t wifi_rssi;
  char wifi_state[16];
  char wifi_reason[64];
  char wifi_ap_ssid[32];
  char wifi_ap_password[16];
  bool wifi_has_credentials;
  bool wifi_scanning;
  int wifi_scan_count;
  char wifi_scan_ssid[UI_MAX_WIFI_SCAN][33];
  int8_t wifi_scan_rssi[UI_MAX_WIFI_SCAN];
  char wifi_scan_auth[UI_MAX_WIFI_SCAN][8];
  bool service_on;
  char github_status[64];
  bool github_update_available;
  bool panel_update_active;
  bool panel_update_error;
  int panel_update_progress;      /* -1 when unknown */
  char panel_update_stage[48];
  char panel_update_result[72];
  char ota_last_result[64];
  bool sd_present;
  int sd_fly_images;
  int sd_panel_images;
  uint32_t sd_free_mb;

  /* Display */
  uint16_t display_timeout_s;
  bool display_rot180;

  /* Diagnostics */
  uint32_t boot_count;
  uint16_t last_watchpoint;
  char firmware_version[24];
  char panel_status[64];
  bool panel_image_ready;
  char log_text[UI_LOG_BYTES];

  /* Per-axis DIR-pin polarity: 0 = normal, 1 = inverted.  The MOTOR screen
   * shows this as a Normal/Revert toggle; an inverted motor is driven with
   * the DIR pin inverted (FastAccelStepper setDirectionPin polarity). */
  uint8_t axis_dir_inverted[4];
} ui_snapshot_t;

enum {
  UI_MOTION_DRUM = 0,
  UI_MOTION_V_MAX,
  UI_MOTION_A_MAX,
  UI_MOTION_MAX_STEPS,
  UI_MOTION_HOME_PRE,
  UI_MOTION_HOME_CRAWL,
  UI_MOTION_HOME_CRAWL_SPEED,
  UI_MOTION_HOME_POST,
  UI_MOTION_HOME_POS0,
  UI_MOTION_JOG_MARGIN,
  UI_MOTION_JOG_DIST,
  UI_MOTION_JOG_SPEED,
  UI_MOTION_MOVE_MS,
  UI_MOTION_FIELD_COUNT
};

typedef struct {
  void (*node_select)(int index);
  void (*forget_board)(int board_id);
  void (*motor_action)(int action, int axis);  /* 0 home, 1 up, 2 down,
                                                * 3 stop, 4 double home,
                                                * 5 toggle DIR-pin polarity
                                                *   (Normal <-> Revert)
                                                * 6 clear the axis turn
                                                *   count (thread exchange)
                                                * 7 disengage the axis
                                                *   (de-energise + retire
                                                *   the stored zero)
                                                * 10 all-motors UP,
                                                * 11 all-motors DOWN,
                                                * 12 stop all motors of
                                                *   the selected board */
  void (*assign_position)(int position, int axis);
  void (*unassign_position)(int position);
  void (*grid_select)(int position);
  void (*config_grid)(int cols, int rows);
  void (*config_test)(int drop_mm, int speed_mm_s, int delay_ms, int serpentine);
  void (*config_drum)(uint16_t circumference_0p1mm);
  void (*config_motion)(int field, int value);
  void (*config_save)(void);
  void (*config_reset)(void);
  void (*config_clear_map)(void);
  void (*test_run_start)(void);
  void (*test_run_stop)(void);
  void (*log_clear)(void);
  void (*can_start)(void);
  void (*can_stop)(void);
  void (*can_clear)(void);
  void (*animation_refresh)(void);
  void (*animation_select)(int index);
  void (*animation_add)(int index);
  void (*animation_remove)(int index);
  void (*animation_load)(void);
  void (*home_warning_dismiss)(void);
  void (*animation_pause)(void);
  void (*animation_stop)(void);
  void (*animation_stop_immediate)(void);
  void (*animation_cycle)(bool on);
  void (*home_all)(int mode);   /* 0 normal, 1 double-home span */
  void (*home_all_stop)(void);
  void (*pose_run)(int index, int transition_ms);
  void (*pose_stop)(void);
  /* enable != 0 powers the drivers; board_id < 0 = every board. */
  void (*motor_power)(int enable, int board_id);
  void (*version_query_all)(void);
  void (*upgrade_selected)(void);
  void (*upgrade_all_outdated)(void);
  void (*upgrade_stop)(void);
  void (*panel_update)(void);
  void (*wifi_setup)(void);
  void (*wifi_ap)(void);
  void (*wifi_off)(void);
  void (*wifi_retry)(void);
  void (*wifi_new_ap_key)(void);
  void (*wifi_set_ap_key)(const char *key);
  void (*wifi_forget)(void);
  void (*wifi_scan)(void);
  void (*service_toggle)(void);
  void (*github_check)(void);
  void (*github_install)(void);
  void (*wifi_connect)(const char *ssid, const char *password);
  void (*wifi_set_admin)(const char *password);
  void (*display_timeout_cycle)(void);
  void (*display_timeout_set)(uint16_t seconds);
  void (*display_rotation_set)(int on);  /* 0 = 0°, nonzero = 180° */
  void (*language_set)(lang_t which);  /* lang-06; may be NULL (host) */
  void (*panel_update_dismiss)(void);
  void (*screen_changed)(int index);  /* bench timing hook; may be NULL */
  void (*mock_inject)(void);  /* host harness only; may be NULL */
} ui_actions_t;

#ifdef __cplusplus
}
#endif

#endif /* UI_MODEL_H */
