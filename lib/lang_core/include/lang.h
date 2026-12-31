/* lang.h — panel UI language selection (doc/esp32gui_language_support.md).
 *
 * One struct holds every user-visible string as a named const char pointer;
 * two instances (lang_en, lang_it) carry the languages.  `lang` is the
 * selected instance, so a call site reads lang.home_required instead of a
 * literal and a switch is a single struct copy — no lookup, no allocation.
 */

#ifndef LANG_H
#define LANG_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LANG_EN = 0,
    LANG_IT = 1,
    LANG_COUNT
} lang_t;

typedef struct {
    const char *system;
    const char *service;
    const char *build;
    const char *log;
    const char *firmware_title;
    const char *can_scope;
    const char *network;
    const char *grid;
    const char *grid_layout;
    const char *boards_title;
    const char *align_motors;
    const char *axis_home;
    const char *test_config;
    const char *suspended_spheres;
    const char *display;
    const char *runtime;
    const char *now_playing;
    const char *no_animation;
    const char *playlist;
    const char *library;
    const char *play;
    const char *pause;
    const char *stop;
    const char *status_loading;
    const char *immediate_stop;
    const char *status_idle;
    const char *status_playing;
    const char *paused;
    const char *test_run;
    const char *precaution_hold;
    const char *status_fault;
    const char *refresh;
    const char *commissioning_test_run;
    const char *commissioning_test;
    const char *playlist_empty;
    const char *playlist_all_added;
    const char *library_none;
    const char *boards_none;
    const char *missing;
    const char *fmt_max_range;
    const char *fmt_max_range_cap;
    const char *max_range_unknown;
    const char *boards_discover_first;
    const char *can_no_frames;
    const char *home_required;
    const char *updating_panel;
    const char *update_complete;
    const char *update_failed;
    const char *preparing;
    const char *see_the_log;
    const char *dismiss;
    const char *hint_no_power_off;
    const char *motor_not_homed;
    const char *rebooting_image;
    const char *fmt_board_not_homed;
    const char *done;
    const char *cancel;
    const char *show;
    const char *hide;
    const char *home;
    const char *home_x2;
    const char *home_all;
    const char *home_all_x2;
    const char *clear_span;
    const char *up;
    const char *down;
    const char *assign;
    const char *unassign;
    const char *assign_to_grid_position;
    const char *position;
    const char *query_all;
    const char *upgrade_all_outdated;
    const char *upgrade_selected;
    const char *check;
    const char *install;
    const char *from_sd;
    const char *clear;
    const char *save_to_spiffs;
    const char *reset_defaults;
    const char *clear_mapping;
    const char *run_test;
    const char *stop_test;
    const char *serpentine_on;
    const char *serpentine_off;
    const char *scan;
    const char *scanning;
    const char *connect;
    const char *connecting;
    const char *wifi_connected;
    const char *off;
    const char *language;   /* the Settings LANGUAGE selector label */
    const char *ap;
    const char *srv;
    const char *forget;
    const char *admin;
    const char *new_key;
    const char *set_key;
    const char *key;
    const char *pwr_on;
    const char *pwr_off;
    const char *disengage;
    const char *presets;
    const char *grid_size;
    const char *columns;
    const char *rows;
    const char *drop_mm;
    const char *speed_mm_s;
    const char *gap_ms;
    const char *drum_circ_mm;
    const char *default_value;
    const char *hint_grid_readonly;
    const char *hint_saved_spiffs;
    const char *hint_build_flow;
    const char *hint_build;
    const char *hint_service;
    const char *hint_settings;
    const char *hint_upgrade;
    const char *hint_can;
    const char *hint_log;
    const char *hint_display;
    const char *hint_grid_size;
    const char *hint_boards;
    const char *hint_motor;
    const char *hint_axis_home;
    const char *hint_test_config;
    const char *hint_wifi_mode;
    const char *hint_wifi_no_selection;
    const char *hint_connecting;
    const char *msg_connected;
    const char *hint_wifi_off;
    const char *hint_wake_touch;
    const char *hint_screen_on;
    const char *hint_scan;
    const char *hint_connect_ap;
    const char *hint_wifi_off_2;
    const char *hint_ap_upload;
    const char *key_firmware;
    const char *key_boot;
    const char *key_uptime;
    const char *key_capacity;
    const char *key_last_update;
    const char *key_wifi;
    const char *key_ip;
    const char *key_boards;
    const char *key_positions;
    const char *key_node_image;
    const char *key_sd;
    const char *key_backlight_off_after;
    const char *key_rotation;
    const char *key_wifi_password;
    const char *key_admin_password;
    const char *key_ap_password;
    const char *key_enter_password;
    const char *selected;
    const char *password;
    const char *networks;
    const char *mode;
    const char *service_upload;
    const char *join_wifi;
    const char *ap_upload;
    const char *open_browser;
    const char *online;
    const char *offline;
    const char *state_running;
    const char *state_stopped;
    const char *status_stopped;
    const char *bus_ok;
    const char *bus_off;
    const char *bus_dash;
    const char *can_off;
    const char *invalid;
    const char *saved;
    const char *unsaved_changes;
    const char *not_compiled;
    const char *not_queried;
    const char *connect_to_check;
    const char *no_card;
    const char *no_image_on_sd;
    const char *ready_to_load;
    const char *state_idle;
    const char *state_loading;
    const char *queued;
    const char *outdated;
    const char *not_queued;
    const char *no_version;
    const char *state_homing;
    const char *state_primed;
    const char *state_playing;
    const char *state_holding;
    const char *state_fault;
    const char *wait_driver;
    const char *unassigned;
    const char *no_board;
    const char *no_board_selected;
    const char *board_unassigned;
    const char *fmt_board_d;
    const char *no_health_frame;
    const char *health_stale;
    const char *no_image_selected;
    const char *thermal_none;
    const char *fmt_max_dc_all_boards;
    const char *fmt_seconds;
    const char *fmt_kb;
    const char *fmt_positions;
    const char *fmt_online;
    const char *fmt_assigned;
    const char *fmt_playlist_count;
    const char *fmt_available_skipped;
    const char *fmt_board_count;
    const char *fmt_grid_summary;
    const char *fmt_pos_short;
    const char *fmt_storage;
    const char *fmt_fleet_summary;
    const char *fmt_can_status;
    const char *fmt_can_status_2;
    const char *fmt_boot_info;
    const char *fmt_fw_info;
    const char *fmt_wifi_panel;
    const char *fmt_fly_image_none;
    const char *fmt_fly_image;
    const char *fmt_axis_power;
    const char *fmt_idle_power_all;
    const char *fmt_idle_power_board;
    const char *level_normal;
    const char *level_double;
    const char *scope_all;
    const char *scope_board;
    const char *fmt_time;
    /* ALIGN MOTORS DIR-pin polarity toggle: the label of each axis button
     * is the confirmed state, so the two states name the toggle. */
    const char *dir_normal;
    const char *dir_revert;
    const char *motion_title;
    const char *motion_limits;
    const char *homing_title;
    const char *jog_title;
    const char *v_max;
    const char *a_max;
    const char *max_steps;
    const char *pre_down;
    const char *crawl;
    const char *crawl_speed;
    const char *post_down;
    const char *pos0;
    const char *jog_margin;
    const char *jog_dist;
    const char *jog_speed;
    const char *move_ms;
    const char *motion_derived;
    const char *hint_motion;
    const char *all_up;
    const char *all_down;
    const char *edit_value;
    const char *pose_title;
    const char *pose_transition;
    const char *pose_run;
    const char *hint_pose;
    const char *pose_all_zero;
    const char *pose_all_mid;
    const char *pose_all_end;
    const char *pose_tilted_plane;
    const char *pose_centre_peak;
    const char *pose_sine_xy;
} lang_strings_t;

/* The two languages. */
extern const lang_strings_t lang_en;
extern const lang_strings_t lang_it;

/* The active strings: a copy of lang_en or lang_it.  Read a field directly,
 * e.g. make_label(parent, lang.home_required, ...). */
extern lang_strings_t lang;

/* The active language.  Defaults to English. */
lang_t lang_current(void);

/* Select the active language and copy its strings into `lang`.  Returns the
 * language now active; an unknown value is rejected and nothing changes. */
lang_t lang_set(lang_t which);

/* Short stable name for Preferences ("en"/"it"). */
const char *lang_name(lang_t which);

/* Inverse of lang_name(): returns the language whose name is `name`, or
 * LANG_EN when the name is NULL, unknown or empty. */
lang_t lang_from_name(const char *name);

/* lang-07: the same string in the other language, matched by content.  Used
 * by the visible-only switch to re-apply a label whose text is a table
 * string.  Returns NULL when `text` is not a table string (dynamic text,
 * symbols, numbers), so the caller leaves it untouched. */
const char *lang_other(const char *text);

/* Index of the (en, it) pair whose either side equals `text`, or -1 when
 * text is not a table string.  A label recorded at build time keeps its pair
 * index, so the visible-only switch can re-apply it in whichever language is
 * current — resolving from a stored pair instead of toggling relative to the
 * creation-time text (which made EN->IT work once and IT->EN a no-op). */
int lang_pair_index(const char *text);

/* The string of pair `index` in language `which`, or NULL when the index is
 * out of range. */
const char *lang_pair_text(int index, lang_t which);

#ifdef __cplusplus
}
#endif

#endif /* LANG_H */
