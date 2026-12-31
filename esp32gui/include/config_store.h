/*
 * config_store — persistent commissioning configuration on SPIFFS.
 *
 * The map is keyed by the 6-byte Katapult/Klipper UUID, not the 8-byte QSPI
 * flash id (firmware_release_whitepaper.md §4.3).  Version 3 adds the drum
 * calibration (a global circumference plus a per-position override); a
 * version-2 file is migrated with those fields defaulted.  Version 5 stores
 * the per-axis DIR-pin polarity (0 = normal, 1 = inverted); a version-4 file
 * carries the old direction code and is remapped on load.  A version-1 file
 * is loaded as "version unknown": the grid and test parameters survive, but
 * no UUID is invented for an old row, and the operator re-assigns positions.
 */

#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "panel_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SS_MAX_BOARDS       30
#define SS_AXES_PER_BOARD   4
#define SS_UUID_LEN         6
#define SS_MAX_POSITIONS    120
#define SS_GRID_MAX_COLS    12
#define SS_GRID_MAX_ROWS    12

#define SS_CONFIG_FILE      "/config.bin"
#define SS_CONFIG_TMP_FILE  "/config.tmp"
#define SS_CONFIG_MAGIC     PC_CONFIG_MAGIC
#define SS_CONFIG_VERSION   PC_CONFIG_VERSION

typedef pc_position_t ss_position_map_t;
typedef pc_board_t ss_board_map_t;
typedef pc_config_v2_t ss_config_t;

/* Mount SPIFFS, load /config.bin, or write defaults when absent/invalid. */
bool config_store_init(void);

const ss_config_t *config_store_get(void);

bool config_store_set_grid(uint8_t cols, uint8_t rows);
bool config_store_set_test_params(uint16_t drop_mm, uint16_t speed_mm_s,
                                  uint16_t step_delay_ms, bool serpentine);
bool config_store_set_brightness(uint8_t percent);

/* Per-axis DIR-pin polarity: false = normal, true = inverted.  An inverted
 * motor is driven by FastAccelStepper with setDirectionPin(dir, false); the
 * panel stores this and pushes it to the node as PARAM/DIRPOL on assign,
 * reconnect and polarity change. */
bool config_store_set_axis_inverted(uint8_t axis, bool inverted);
bool config_store_axis_inverted(uint8_t axis);

/* Drum calibration: circumference in 0.1 mm (0 = firmware default).  The
 * per-position override falls back to the global value. */
bool config_store_set_drum_circumference(uint16_t circumference_0p1mm);
bool config_store_set_drum_override(uint8_t position,
                                    uint16_t circumference_0p1mm);
uint16_t config_store_drum_circumference(uint8_t position);

/* Motion installation fields (config v6).  Each setter validates its range
 * through panel_core and sets the dirty flag; the caller pushes them to the
 * nodes. */
bool config_store_set_motion_limits(uint16_t v_max_mm_s,
                                    uint16_t a_max_0p01m_s2,
                                    uint16_t max_steps_s);
bool config_store_set_homing(uint16_t pre_down_mm, uint16_t crawl_mm,
                             uint16_t crawl_speed_0p1mm_s,
                             uint16_t post_down_mm, uint16_t pos0_mm);
bool config_store_set_jog(uint16_t margin_mm, uint16_t distance_mm,
                          uint16_t speed_mm_s, uint16_t move_ms);

/* Assign one position, removing the same (uuid, axis) and the position's
 * previous owner so the map stays one-to-one. */
bool config_store_assign_position(uint8_t position, const uint8_t uuid[6],
                                  uint8_t axis);
bool config_store_unassign_position(uint8_t position);
void config_store_clear_positions(void);

int config_store_find_position(const uint8_t uuid[6], uint8_t axis);
int config_store_assigned_count(void);
int config_store_capacity(void);

/* (uuid -> board_id) persistence. get returns -1 when unknown. */
int config_store_get_board_id(const uint8_t uuid[6]);
bool config_store_set_board_id(const uint8_t uuid[6], int board_id);
/* The last confirmed version answer, keyed by UUID. */
bool config_store_set_board_version(const uint8_t uuid[6], int board_id,
                                    uint32_t build, uint8_t flags,
                                    const char *result);
const ss_board_map_t *config_store_get_board(const uint8_t uuid[6]);
int config_store_free_board_id(void);
void config_store_clear_boards(void);
/* Remove one paired board record and its grid positions (todo 28). */
bool config_store_remove_board(int board_id);

bool config_store_dirty(void);
bool config_store_save(void);

/* Restore compiled defaults and save immediately. */
bool config_store_reset_defaults(void);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_STORE_H */
