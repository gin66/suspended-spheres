#ifndef PANEL_CORE_H
#define PANEL_CORE_H

/*
 * panel_core — host-tested panel policy that has no LVGL, no TWAI, no
 * SPIFFS and no ESP-IDF.  The firmware builds its config store, version
 * query and upgrade selection on these functions.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "release_core.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PC_UUID_LEN       6
#define PC_MAX_BOARDS     30
#define PC_MAX_POSITIONS  120
#define PC_GRID_MAX_COLS  12
#define PC_GRID_MAX_ROWS  12

#define PC_CONFIG_MAGIC    0x53534346u  /* "SSCF" */
/* v5 = v4 with the per-axis direction field reinterpreted as a DIR-pin
 * polarity: 0 = normal, 1 = inverted.  The old v4 codes (0 = firmware
 * default, 1 = +, 2 = -) are migrated on load, never accepted in place. */
#define PC_CONFIG_VERSION  6u
/* Per-axis DIR-pin polarity, indexed by axis. */
#define PC_MAX_AXES        4

#pragma pack(push, 1)
typedef struct {
    bool     assigned;
    uint8_t  uuid[PC_UUID_LEN];
    uint8_t  axis;              /* 0..3 */
} pc_position_t;

/* Persistent per-UUID record.  board_id keeps the motor fields put; the
 * build/flags/result are the last confirmed upgrade answer. */
typedef struct {
    uint8_t  uuid[PC_UUID_LEN];
    int8_t   board_id;          /* -1 when unused */
    uint32_t last_build;        /* 0 = version unknown */
    uint8_t  version_flags;     /* bit 0 dirty */
    char     last_result[24];
} pc_board_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t  grid_cols;
    uint8_t  grid_rows;
    uint16_t test_drop_mm;
    uint16_t test_speed_mm_s;
    uint16_t test_step_delay_ms;
    uint8_t  test_serpentine;
    uint8_t  brightness;
    pc_position_t positions[PC_MAX_POSITIONS];
    pc_board_t boards[PC_MAX_BOARDS];
    /* Drum calibration: 0.1 mm circumference.  0 means "use the firmware
     * default" for the global value, or "inherit the global value" for an
     * override.  Indexed by grid position. */
    uint16_t drum_circumference_0p1mm;
    uint16_t drum_override_0p1mm[PC_MAX_POSITIONS];
    /* Per-axis DIR-pin polarity: 0 = normal, 1 = inverted.  An inverted
     * motor is driven by FastAccelStepper with setDirectionPin(dir, false);
     * this is the one direction fact, pushed to the node as PARAM/DIRPOL. */
    uint8_t axis_dir_inverted[PC_MAX_AXES];
    /* Motion installation facts (v6): linear envelope, motor-class step
     * ceiling, homing distances and jog/move-to defaults.  The drum is the
     * per-axis circumference above; the node derives steps/mm and the
     * limits from drum + microsteps + these values. */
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
    uint32_t crc;
} pc_config_v2_t;
#pragma pack(pop)

/* Legacy record sizes for migration: v5 ends after the polarity field,
 * v4 has the same size, v3 ends after the drum overrides, and v2 ends
 * before the drum fields.  All carry the crc as the last four bytes. */
#define PC_CONFIG_V5_LEGACY_SIZE \
    (offsetof(pc_config_v2_t, v_max_mm_s) + sizeof(uint32_t))
#define PC_CONFIG_V4_LEGACY_SIZE PC_CONFIG_V5_LEGACY_SIZE
#define PC_CONFIG_V3_LEGACY_SIZE \
    (offsetof(pc_config_v2_t, axis_dir_inverted) + sizeof(uint32_t))
#define PC_CONFIG_V2_LEGACY_SIZE \
    (offsetof(pc_config_v2_t, drum_circumference_0p1mm) + sizeof(uint32_t))

uint32_t pc_crc32(const void *data, size_t len);

/* Serialise the version-2 record with its CRC.  Unpack rejects a version-1
 * blob (the panel loads that as "version unknown" and does not invent UUIDs
 * for old rows; the operator re-assigns). */
int pc_config_v2_pack(const pc_config_v2_t *cfg, uint8_t *out, size_t cap);
int pc_config_v2_unpack(const uint8_t *blob, size_t len, pc_config_v2_t *out);

/* Migrate a version-2 blob (no drum fields), a version-3 blob (drum fields,
 * no polarity field) or a version-4 blob (polarity field as the old
 * direction code 0/1/2) to the current version.  The common prefix is copied
 * and missing fields default (drum "not set", every axis normal).  A
 * version-4 direction code is remapped, never accepted in place: 1 (+)
 * becomes inverted, 2 (-) and 0 (unset) become normal.  Axis index does
 * not choose a direction. */
int pc_config_v2_migrate_legacy(const uint8_t *blob, size_t len,
                                pc_config_v2_t *out);

/* Stored DIR-pin polarity for one axis: 0 = normal, 1 = inverted. */
uint8_t pc_config_v2_axis_inverted(const pc_config_v2_t *cfg, uint8_t axis);

/* Drum circumference in 0.1 mm: 0 is the firmware default; otherwise accept a
 * mechanical range of 20 mm … 400 mm. */
bool pc_drum_circumference_valid(uint16_t circumference_0p1mm);

/* Motion installation-field validation ranges. */
bool pc_v_max_valid(uint16_t v_max_mm_s);
bool pc_a_max_valid(uint16_t a_max_0p01m_s2);
bool pc_max_steps_valid(uint16_t max_steps_s);
bool pc_home_distance_valid(uint16_t mm, bool zero_ok);
bool pc_jog_distance_valid(uint16_t mm);
bool pc_move_duration_valid(uint16_t ms);

/* Pre-play span gate (todo/18): every assigned local motor of a board must
 * carry the span the last double-home stored (turns_x100 > 0).  Without a
 * stored span the node cannot clamp the show band and the pattern would run
 * into the endstop.  positions[a] is the grid slot of local motor a
 * (0xFF = unassigned); spans[a] the stored span in 0.01 turns. */
bool pc_play_spans_complete(const uint8_t positions[4],
                            const uint16_t spans_x100[4]);

/* The per-axis range (0.1 mm) the geometry push carries for one axis: the
 * usable stroke from that axis's stored double-home span, or 0 = "no
 * range" (FR-MOT-017).  The global span setting is the authoring scale and
 * is never a stroke: an axis with no stored span, an unknown circumference
 * or a span too short for the margins pushes 0, never the global span.
 * Margins are 0.1 mm, like the circumference and the result. */
int32_t pc_axis_range_0p1mm(uint16_t turns_x100, uint16_t circ_0p1mm,
                            uint16_t top_margin_0p1mm,
                            uint16_t bottom_margin_0p1mm);

void pc_config_v2_defaults(pc_config_v2_t *cfg);
int  pc_config_v2_find_position(const pc_config_v2_t *cfg,
                                const uint8_t uuid[PC_UUID_LEN], uint8_t axis);
int  pc_config_v2_get_board_id(const pc_config_v2_t *cfg,
                               const uint8_t uuid[PC_UUID_LEN]);
/* Lowest board id in 0…PC_MAX_BOARDS-1 that is neither in cfg->boards nor
 * marked in `taken` (the live node table). -1 when the bus is full. */
int  pc_config_v2_next_free_board_id(const pc_config_v2_t *cfg,
                                     const bool taken[PC_MAX_BOARDS]);
bool pc_config_v2_set_board(pc_config_v2_t *cfg,
                            const uint8_t uuid[PC_UUID_LEN], int board_id,
                            uint32_t build, uint8_t flags,
                            const char *result);

/* ------------------------------------------------------------------ */
/*  QUERY ALL retry                                                    */
/* ------------------------------------------------------------------ */

#define PC_QUERY_ATTEMPTS 3
#define PC_QUERY_WAIT_MS  2000u

typedef struct {
    int      missing[PC_MAX_BOARDS];
    int      missing_count;
    int      attempt;          /* 1..PC_QUERY_ATTEMPTS */
    uint32_t deadline_ms;
    bool     done;
} pc_vquery_t;

/* Start after the caller cleared version_valid and sent the first query.
 * board_ids are the rows that have a board ID. */
void pc_vquery_start(pc_vquery_t *q, const int *board_ids, int count,
                     uint32_t now_ms);
/* Record an answer; that board is no longer missing. */
void pc_vquery_response(pc_vquery_t *q, int board_id);
/* Advance time.  Returns 1 when the caller must resend VERSION_REQ to the
 * remaining board_ids, 0 while waiting, -1 when the query is finished. */
int  pc_vquery_poll(pc_vquery_t *q, uint32_t now_ms);
int  pc_vquery_missing_count(const pc_vquery_t *q);
bool pc_vquery_is_missing(const pc_vquery_t *q, int board_id);

/* ------------------------------------------------------------------ */
/*  SD listing and panel OTA policy                                    */
/* ------------------------------------------------------------------ */

#define PC_MAX_IMAGES 16

typedef struct {
    rc_manifest_t entries[PC_MAX_IMAGES];
    int count;
} pc_image_list_t;

/* Add a manifest only when the SHA-256 of the file bytes matches.  A broken
 * hash is ignored (not stored); a factory manifest is kept for the service
 * screen and rejected by the OTA selector. */
int  pc_image_list_add(pc_image_list_t *list, const rc_manifest_t *m,
                       const char *file_sha256);
const rc_manifest_t *pc_image_select_panel(const pc_image_list_t *list);
const rc_manifest_t *pc_image_select_fly(const pc_image_list_t *list);
const rc_manifest_t *pc_image_find_factory(const pc_image_list_t *list);

typedef enum {
    PC_OTA_OK = 0,
    PC_OTA_BUSY,
    PC_OTA_BAD_MANIFEST,
    PC_OTA_BAD_PARTITION,
    PC_OTA_TOO_LARGE,
    PC_OTA_HASH_MISMATCH,
    PC_OTA_WRITE_FAILED
} pc_ota_result_t;

typedef struct {
    bool show_running;
    bool queue_active;
    bool server_on;           /* browser upload (phase R9) */
    uint32_t max_size;
    const char *running_partition_sha256;  /* may be NULL in a host test */
} pc_ota_request_t;

/* The write callback returns 0 on success.  mark_valid is called only when
 * the write, hash and self-test all pass. */
typedef int (*pc_ota_write_fn)(void *ctx, const uint8_t *data, size_t len);
typedef int (*pc_ota_mark_valid_fn)(void *ctx);

typedef struct {
    pc_ota_write_fn write;
    pc_ota_mark_valid_fn mark_valid;
    void *ctx;
} pc_ota_callbacks_t;

pc_ota_result_t pc_ota_check(const pc_ota_request_t *req,
                             const rc_manifest_t *m, uint32_t body_size);
pc_ota_result_t pc_ota_run(const pc_ota_request_t *req,
                           const rc_manifest_t *m,
                           const uint8_t *data, size_t len, bool self_test_ok,
                           const pc_ota_callbacks_t *cb);

#ifdef __cplusplus
}
#endif

#endif /* PANEL_CORE_H */
