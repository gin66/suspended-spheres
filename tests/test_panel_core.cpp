/* test_panel_core.cpp — firmware_release_tdd.md R6 (G1–G2). */

#include "assert.h"
#include "panel_core.h"
#include "fly_node.h"
#include "motion_core.h"
#include "test_list.h"

#include <string.h>

/* G1 — version 2 packs and unpacks; a version 1 blob does not pass and
 * does not yield a board build. */
static int test_g1_config_v2(void) {
    pc_config_v2_t cfg, out;
    pc_config_v2_defaults(&cfg);
    const uint8_t u0[PC_UUID_LEN] = {1, 2, 3, 4, 5, 6};
    const uint8_t u1[PC_UUID_LEN] = {7, 8, 9, 10, 11, 12};
    cfg.grid_cols = 10;
    cfg.grid_rows = 12;
    cfg.positions[3].assigned = true;
    memcpy(cfg.positions[3].uuid, u0, PC_UUID_LEN);
    cfg.positions[3].axis = 2;
    cfg.drum_circumference_0p1mm = 1257;
    cfg.drum_override_0p1mm[3] = 628;
    ASSERT(pc_config_v2_set_board(&cfg, u0, 4, 1794839525u, 0, "build 1794839525"));
    ASSERT(pc_config_v2_set_board(&cfg, u1, 5, 100u, 1, "dirty"));

    uint8_t blob[4096];
    ASSERT(sizeof(pc_config_v2_t) <= sizeof(blob));
    ASSERT(pc_config_v2_pack(&cfg, blob, sizeof(blob)) == 0);
    ASSERT(pc_config_v2_unpack(blob, sizeof(pc_config_v2_t), &out) == 0);
    ASSERT(out.grid_cols == 10 && out.grid_rows == 12);
    ASSERT(out.drum_circumference_0p1mm == 1257);
    ASSERT(out.drum_override_0p1mm[3] == 628);
    ASSERT(pc_config_v2_find_position(&out, u0, 2) == 3);
    ASSERT(pc_config_v2_get_board_id(&out, u0) == 4);
    ASSERT(pc_config_v2_get_board_id(&out, u1) == 5);
    ASSERT(out.boards[0].last_build == 1794839525u ||
           out.boards[1].last_build == 1794839525u);
    ASSERT(strcmp(out.boards[0].last_result, "dirty") == 0 ||
           strcmp(out.boards[1].last_result, "dirty") == 0);

    /* a version-1 file must not pass the version-2 check */
    pc_config_v2_t v1 = cfg;
    v1.version = 1;
    uint8_t v1blob[sizeof(pc_config_v2_t)];
    memcpy(v1blob, &v1, sizeof(v1blob));
    pc_config_v2_t bad;
    memset(&bad, 0xFF, sizeof(bad));
    ASSERT(pc_config_v2_unpack(v1blob, sizeof(v1blob), &bad) < 0);
    ASSERT(bad.boards[0].last_build == 0xFFFFFFFFu);  /* untouched */
    return 0;
}

/* G2 — QUERY ALL clears version_valid, waits and retries only the missing
 * ids, three times.  Time is supplied, never slept. */
static int test_g2_version_query(void) {
    const int ids[3] = {0, 1, 2};
    pc_vquery_t q;
    pc_vquery_start(&q, ids, 3, 1000);
    ASSERT(q.missing_count == 3);
    ASSERT(q.attempt == 1);
    ASSERT(q.deadline_ms == 1000 + PC_QUERY_WAIT_MS);

    pc_vquery_response(&q, 0);
    ASSERT(q.missing_count == 2);
    ASSERT(!pc_vquery_is_missing(&q, 0));
    ASSERT(pc_vquery_is_missing(&q, 1));

    ASSERT(pc_vquery_poll(&q, 1000 + PC_QUERY_WAIT_MS - 1) == 0);
    ASSERT(pc_vquery_poll(&q, 1000 + PC_QUERY_WAIT_MS) == 1);
    ASSERT(q.attempt == 2);
    ASSERT(q.missing_count == 2);

    pc_vquery_response(&q, 1);
    ASSERT(q.missing_count == 1);
    ASSERT(pc_vquery_is_missing(&q, 2));
    ASSERT(pc_vquery_poll(&q, 1000 + 2 * PC_QUERY_WAIT_MS) == 1);
    ASSERT(q.attempt == 3);
    ASSERT(pc_vquery_poll(&q, 1000 + 3 * PC_QUERY_WAIT_MS) == -1);
    ASSERT(q.done);
    ASSERT(q.missing_count == 1);
    ASSERT(pc_vquery_is_missing(&q, 2));
    return 0;
}

/* G3 — a version-2 record migrates to the current version with drum
 * calibration defaulted, and a corrupted legacy crc is rejected. */
static int test_g3_config_migrate(void) {
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    cfg.grid_cols = 10;
    cfg.grid_rows = 12;
    const uint8_t u0[PC_UUID_LEN] = {1, 2, 3, 4, 5, 6};
    cfg.positions[3].assigned = true;
    memcpy(cfg.positions[3].uuid, u0, PC_UUID_LEN);
    cfg.positions[3].axis = 2;
    ASSERT(pc_config_v2_set_board(&cfg, u0, 4, 123u, 0, "ok"));

    uint8_t legacy[PC_CONFIG_V2_LEGACY_SIZE];
    const size_t data_len = sizeof(legacy) - 4;
    memcpy(legacy, &cfg, data_len);
    const uint16_t v2 = 2;
    memcpy(legacy + 4, &v2, sizeof(v2));
    const uint32_t crc = pc_crc32(legacy, data_len);
    memcpy(legacy + data_len, &crc, sizeof(crc));

    pc_config_v2_t out;
    ASSERT(pc_config_v2_migrate_legacy(legacy, sizeof(legacy), &out) == 0);
    ASSERT(out.version == PC_CONFIG_VERSION);
    ASSERT(out.grid_cols == 10 && out.grid_rows == 12);
    ASSERT(pc_config_v2_find_position(&out, u0, 2) == 3);
    ASSERT(pc_config_v2_get_board_id(&out, u0) == 4);
    ASSERT(out.drum_circumference_0p1mm == 0);
    ASSERT(out.drum_override_0p1mm[3] == 0);

    legacy[data_len - 1] ^= 0x01;
    ASSERT(pc_config_v2_migrate_legacy(legacy, sizeof(legacy), &out) < 0);
    return 0;
}

/* G4 — per-axis DIR-pin polarity: axis_dir_inverted round-trips through
 * pack/unpack, a legacy blob migrates with the old wiring polarity, a
 * version-4 blob's direction codes are remapped, and the accessor clamps
 * an out-of-range value. */
static int test_g4_axis_direction(void) {
    pc_config_v2_t cfg, out;
    pc_config_v2_defaults(&cfg);
    cfg.grid_cols = 10;
    cfg.grid_rows = 12;
    cfg.axis_dir_inverted[0] = 1;  /* inverted */
    cfg.axis_dir_inverted[1] = 0;  /* normal */
    cfg.axis_dir_inverted[2] = 1;
    cfg.axis_dir_inverted[3] = 0;

    uint8_t blob[sizeof(pc_config_v2_t)];
    ASSERT(pc_config_v2_pack(&cfg, blob, sizeof(blob)) == 0);
    ASSERT(pc_config_v2_unpack(blob, sizeof(blob), &out) == 0);
    ASSERT(out.axis_dir_inverted[0] == 1);
    ASSERT(out.axis_dir_inverted[1] == 0);
    ASSERT(out.axis_dir_inverted[2] == 1);
    ASSERT(out.axis_dir_inverted[3] == 0);
    ASSERT(pc_config_v2_axis_inverted(&out, 0) == 1);
    ASSERT(pc_config_v2_axis_inverted(&out, 1) == 0);
    ASSERT(pc_config_v2_axis_inverted(&out, 2) == 1);
    ASSERT(pc_config_v2_axis_inverted(&out, 9) == 0);  /* out of range */

    /* The old direction code 2 (anything but 0/1) is rejected on unpack —
     * a v4 file migrates, it is never accepted in place. */
    pc_config_v2_t bad = cfg;
    bad.axis_dir_inverted[0] = 2;
    uint8_t badblob[sizeof(pc_config_v2_t)];
    ASSERT(pc_config_v2_pack(&bad, badblob, sizeof(badblob)) == 0);
    pc_config_v2_t rejected;
    ASSERT(pc_config_v2_unpack(badblob, sizeof(badblob), &rejected) < 0);

    /* A v2/v3 legacy blob carries no polarity field. Every axis migrates
     * as normal. Axis index does not choose a direction. */
    uint8_t legacy[PC_CONFIG_V2_LEGACY_SIZE];
    const size_t data_len = sizeof(legacy) - 4;
    memcpy(legacy, &cfg, data_len);
    const uint16_t v2 = 2;
    memcpy(legacy + 4, &v2, sizeof(v2));
    const uint32_t crc = pc_crc32(legacy, data_len);
    memcpy(legacy + data_len, &crc, sizeof(crc));
    pc_config_v2_t migrated;
    ASSERT(pc_config_v2_migrate_legacy(legacy, sizeof(legacy), &migrated) == 0);
    ASSERT(migrated.axis_dir_inverted[0] == 0);
    ASSERT(migrated.axis_dir_inverted[1] == 0);
    ASSERT(migrated.axis_dir_inverted[2] == 0);
    ASSERT(migrated.axis_dir_inverted[3] == 0);
    return 0;
}

/* G4b — a version-4 blob stored the old direction code per axis
 * (0 = unset, 1 = +, 2 = -).  Migration remaps it: + becomes inverted
 * (that choice made positive counts move toward the top), - and unset
 * become normal.  Axis index is not consulted. */
static int test_g4b_v4_direction_migration(void) {
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    cfg.grid_cols = 10;
    cfg.grid_rows = 12;
    cfg.axis_dir_inverted[0] = 0;  /* old code: firmware default */
    cfg.axis_dir_inverted[1] = 1;  /* old code: + */
    cfg.axis_dir_inverted[2] = 2;  /* old code: - */
    cfg.axis_dir_inverted[3] = 1;

    /* A v4 blob is the v4 layout (no motion fields): its crc sits right
     * after the polarity field. */
    uint8_t blob[PC_CONFIG_V4_LEGACY_SIZE];
    memset(blob, 0, sizeof(blob));
    memcpy(blob, &cfg, sizeof(blob) - 4);
    uint16_t v4 = 4;
    memcpy(blob + 4, &v4, sizeof(v4));
    const uint32_t crc = pc_crc32(blob, sizeof(blob) - 4);
    memcpy(blob + sizeof(blob) - 4, &crc, sizeof(crc));

    pc_config_v2_t out;
    ASSERT(pc_config_v2_migrate_legacy(blob, sizeof(blob), &out) == 0);
    ASSERT(out.version == PC_CONFIG_VERSION);
    ASSERT(out.axis_dir_inverted[0] == 0);  /* unset -> normal */
    ASSERT(out.axis_dir_inverted[1] == 1);  /* + -> inverted */
    ASSERT(out.axis_dir_inverted[2] == 0);  /* - -> normal */
    ASSERT(out.axis_dir_inverted[3] == 1);  /* + -> inverted */

    /* A version beyond the current one is refused, never guessed. */
    uint16_t v9 = 9;
    memcpy(blob + 4, &v9, sizeof(v9));
    const uint32_t crc9 = pc_crc32(blob, sizeof(blob) - 4);
    memcpy(blob + sizeof(blob) - 4, &crc9, sizeof(crc9));
    pc_config_v2_t refused;
    ASSERT(pc_config_v2_migrate_legacy(blob, sizeof(blob), &refused) < 0);
    return 0;
}

static int test_g5_play_spans(void) {
    /* All motors unassigned: nothing to gate. */
    const uint8_t none[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    const uint16_t zero[4] = {0, 0, 0, 0};
    ASSERT(pc_play_spans_complete(none, zero));

    /* An assigned motor without a stored span blocks play: the node could
     * not clamp and the pattern would run into the endstop. */
    const uint8_t pos[4] = {0, 1, 0xFF, 0xFF};
    ASSERT(!pc_play_spans_complete(pos, zero));
    const uint16_t partial[4] = {100, 0, 0, 0};
    ASSERT(!pc_play_spans_complete(pos, partial));
    const uint16_t full[4] = {100, 200, 0, 0};
    ASSERT(pc_play_spans_complete(pos, full));

    /* Null arrays are a refusal, not a crash. */
    ASSERT(!pc_play_spans_complete(0, zero));
    ASSERT(!pc_play_spans_complete(pos, 0));
    return 0;
}

/* G4c — version 5 (polarity, no motion fields) migrates with the motion
 * fields defaulted and the polarity preserved. */
static int test_g4c_v5_migration(void) {
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    cfg.axis_dir_inverted[1] = 1;
    cfg.drum_circumference_0p1mm = 800;
    uint8_t blob[PC_CONFIG_V5_LEGACY_SIZE];
    memset(blob, 0, sizeof(blob));
    memcpy(blob, &cfg, sizeof(blob) - 4);
    uint16_t v5 = 5;
    memcpy(blob + 4, &v5, sizeof(v5));
    const uint32_t crc = pc_crc32(blob, sizeof(blob) - 4);
    memcpy(blob + sizeof(blob) - 4, &crc, sizeof(crc));
    pc_config_v2_t out;
    ASSERT(pc_config_v2_migrate_legacy(blob, sizeof(blob), &out) == 0);
    ASSERT(out.version == PC_CONFIG_VERSION);
    ASSERT(out.drum_circumference_0p1mm == 800);
    ASSERT(out.axis_dir_inverted[1] == 1);
    ASSERT(out.v_max_mm_s == 300);
    ASSERT(out.a_max_0p01m_s2 == 150);
    ASSERT(out.max_steps_s == 51800);
    ASSERT(out.home_pre_down_mm == 50);
    ASSERT(out.home_pos0_mm == 60);
    ASSERT(out.jog_distance_mm == 10);
    ASSERT(out.move_to_duration_ms == 2000);
    /* v6 round-trip keeps the new fields. */
    pc_config_v2_t set;
    pc_config_v2_defaults(&set);
    set.v_max_mm_s = 400;
    set.a_max_0p01m_s2 = 200;
    set.max_steps_s = 60000;
    uint8_t b2[sizeof(pc_config_v2_t)];
    ASSERT(pc_config_v2_pack(&set, b2, sizeof(b2)) == 0);
    pc_config_v2_t back;
    ASSERT(pc_config_v2_unpack(b2, sizeof(b2), &back) == 0);
    ASSERT(back.v_max_mm_s == 400 && back.a_max_0p01m_s2 == 200 &&
           back.max_steps_s == 60000);
    return 0;
}

static int reg_g1 = add_test("R6-G1", test_g1_config_v2);
static int reg_g2 = add_test("R6-G2", test_g2_version_query);
static int reg_g3 = add_test("R6-G3", test_g3_config_migrate);
static int reg_g4 = add_test("R6-G4", test_g4_axis_direction);
static int reg_g4b = add_test("R6-G4b", test_g4b_v4_direction_migration);
static int test_g4d_motion_validation(void) {
    ASSERT(pc_v_max_valid(300));
    ASSERT(!pc_v_max_valid(0) && !pc_v_max_valid(1301));
    ASSERT(pc_a_max_valid(150) && pc_a_max_valid(200));
    ASSERT(!pc_a_max_valid(0) && !pc_a_max_valid(1001));
    ASSERT(pc_max_steps_valid(51800));
    ASSERT(!pc_max_steps_valid(999) && !pc_max_steps_valid(65001));
    ASSERT(pc_home_distance_valid(0, true));
    ASSERT(!pc_home_distance_valid(0, false));
    ASSERT(!pc_home_distance_valid(501, true));
    ASSERT(pc_jog_distance_valid(1) && !pc_jog_distance_valid(0));
    ASSERT(pc_move_duration_valid(2000) && !pc_move_duration_valid(99));
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    ASSERT(cfg.v_max_mm_s == 300 && cfg.a_max_0p01m_s2 == 150 &&
           cfg.max_steps_s == 51800 && cfg.home_pre_down_mm == 50 &&
           cfg.home_crawl_speed_0p1mm_s == 11 && cfg.home_pos0_mm == 60);
    return 0;
}
static int reg_g4d = add_test("R6-G4d motion config validation",
                              test_g4d_motion_validation);
static int reg_g4c = add_test("R6-G4c", test_g4c_v5_migration);
static int reg_g5 = add_test("R6-G5", test_g5_play_spans);

/* G6 — the geometry push carries 0 = "no range" for an axis with no stored
 * span.  The global span setting is the authoring scale and is never a
 * stroke: a tree that deletes the panel's stored count and then pushes the
 * global span as this axis's stroke fails here (FR-MOT-017; NFR-MAINT-002
 * thread exchange). */
static int test_g6_axis_range(void) {
    /* No stored span -> no range, never a global fallback. */
    ASSERT(pc_axis_range_0p1mm(0, 1257, 100, 200) == 0);
    /* Unknown circumference -> no range. */
    ASSERT(pc_axis_range_0p1mm(3684, 0, 100, 200) == 0);
    /* Stored span: 36.84 turns * 125.7 mm / 2 = 2315.3 mm one-way, minus
     * the 10 mm top and 20 mm bottom margins. */
    ASSERT(pc_axis_range_0p1mm(3684, 1257, 100, 200) == 23153 - 300);
    /* A stored span too short for the margins -> no range. */
    ASSERT(pc_axis_range_0p1mm(20, 1257, 100, 200) == 0);
    return 0;
}
static int reg_g6 = add_test("R6-G6", test_g6_axis_range);

/* T67 — bench touch command parser and simulated press/release state. */
static int test_panel_touch_sim(void) {
    pc_touch_cmd_t c;
    ASSERT(pc_touch_parse("100 200 50", &c));
    ASSERT(c.kind == PC_TOUCH_CMD_PRESS && c.x == 100 && c.y == 200 &&
           c.duration_ms == 50);
    ASSERT(pc_touch_parse("799 479 60000", &c));
    ASSERT(pc_touch_parse("release", &c) && c.kind == PC_TOUCH_CMD_RELEASE);
    ASSERT(pc_touch_parse("cancel", &c) && c.kind == PC_TOUCH_CMD_CANCEL);
    ASSERT(!pc_touch_parse("", &c));
    ASSERT(!pc_touch_parse("800 0 10", &c));
    ASSERT(!pc_touch_parse("0 480 10", &c));
    ASSERT(!pc_touch_parse("0 0 0", &c));
    ASSERT(!pc_touch_parse("0 0 60001", &c));
    ASSERT(!pc_touch_parse("1 2", &c));
    ASSERT(!pc_touch_parse("1 2 3 4", &c));
    ASSERT(!pc_touch_parse("x 2 3", &c));

    pc_touch_sim_t sim;
    pc_touch_sim_init(&sim);
    ASSERT(pc_touch_parse("10 20 50", &c));
    ASSERT(pc_touch_sim_apply(&sim, &c, 1000));
    int x = -1, y = -1;
    ASSERT(pc_touch_sim_read(&sim, 1000, &x, &y));
    ASSERT(x == 10 && y == 20);
    ASSERT(pc_touch_sim_read(&sim, 1049, &x, &y));
    /* Duration expiry releases and latches the release event once. */
    ASSERT(!pc_touch_sim_read(&sim, 1050, &x, &y));
    ASSERT(pc_touch_sim_take_release(&sim));
    ASSERT(!pc_touch_sim_take_release(&sim));
    ASSERT(!pc_touch_sim_read(&sim, 1060, &x, &y));

    /* Explicit release and cancel recover a stuck press. */
    ASSERT(pc_touch_sim_apply(&sim, &c, 2000));
    ASSERT(pc_touch_parse("release", &c));
    ASSERT(pc_touch_sim_apply(&sim, &c, 2010));
    ASSERT(!pc_touch_sim_read(&sim, 2011, &x, &y));
    ASSERT(pc_touch_sim_take_release(&sim));
    ASSERT(!pc_touch_sim_apply(&sim, &c, 2012));

    ASSERT(pc_touch_parse("5 6 1000", &c));
    ASSERT(pc_touch_sim_apply(&sim, &c, 3000));
    ASSERT(pc_touch_parse("cancel", &c));
    ASSERT(pc_touch_sim_apply(&sim, &c, 3010));
    ASSERT(!pc_touch_sim_read(&sim, 3011, &x, &y));
    ASSERT(pc_touch_sim_take_release(&sim));
    return 0;
}

/* T66 — numeric keypad parse, range validation and field apply. */
static int test_panel_numeric_fields(void) {
    int v = -1;
    ASSERT(pc_num_field_decimals(PC_NUM_DRUM) == 1);
    ASSERT(pc_num_field_decimals(PC_NUM_A_MAX) == 2);
    ASSERT(pc_num_field_decimals(PC_NUM_V_MAX) == 0);
    ASSERT(pc_num_field_decimals(PC_NUM_HOME_CRAWL_SPEED) == 1);

    ASSERT(pc_num_parse(PC_NUM_DRUM, "80.0", &v) && v == 800);
    ASSERT(pc_num_parse(PC_NUM_DRUM, "80", &v) && v == 800);
    ASSERT(pc_num_parse(PC_NUM_DRUM, "125.7", &v) && v == 1257);
    ASSERT(!pc_num_parse(PC_NUM_DRUM, "19.9", &v));
    ASSERT(!pc_num_parse(PC_NUM_DRUM, "400.1", &v));
    ASSERT(!pc_num_parse(PC_NUM_DRUM, "80.00", &v));
    ASSERT(!pc_num_parse(PC_NUM_DRUM, "  ", &v));
    ASSERT(!pc_num_parse(PC_NUM_DRUM, "-5", &v));
    ASSERT(pc_num_parse(PC_NUM_A_MAX, "1.50", &v) && v == 150);
    ASSERT(pc_num_parse(PC_NUM_A_MAX, "1.5", &v) && v == 150);
    ASSERT(!pc_num_parse(PC_NUM_A_MAX, "1.555", &v));
    ASSERT(pc_num_parse(PC_NUM_HOME_CRAWL_SPEED, "1.1", &v) && v == 11);
    ASSERT(pc_num_parse(PC_NUM_V_MAX, "300", &v) && v == 300);
    ASSERT(!pc_num_parse(PC_NUM_V_MAX, "9", &v));
    ASSERT(!pc_num_parse(PC_NUM_TEST_DROP, "2001", &v));
    ASSERT(pc_num_parse(PC_NUM_TEST_DROP, "120", &v) && v == 120);
    ASSERT(pc_num_parse(PC_NUM_POSE_MS, "4000", &v) && v == 4000);
    ASSERT(!pc_num_parse(PC_NUM_POSE_MS, "50", &v));

    /* DONE refuses invalid input and leaves the value unchanged. */
    int out = 1257;
    ASSERT(!pc_num_commit(1257, PC_NUM_DRUM, "999.9", &out));
    ASSERT(out == 1257);
    ASSERT(pc_num_commit(1257, PC_NUM_DRUM, "80.0", &out));
    ASSERT(out == 800);
    int out2 = 150;
    ASSERT(!pc_num_commit(150, PC_NUM_A_MAX, "0.0", &out2));
    ASSERT(out2 == 150);
    ASSERT(pc_num_commit(150, PC_NUM_A_MAX, "2.25", &out2));
    ASSERT(out2 == 225);

    char txt[16];
    pc_num_format(PC_NUM_DRUM, 800, txt, sizeof(txt));
    ASSERT(strcmp(txt, "80.0") == 0);
    pc_num_format(PC_NUM_A_MAX, 150, txt, sizeof(txt));
    ASSERT(strcmp(txt, "1.50") == 0);
    pc_num_format(PC_NUM_V_MAX, 300, txt, sizeof(txt));
    ASSERT(strcmp(txt, "300") == 0);
    return 0;
}

/* T43 — all-motors jog: policy mask, production command frame reaches every
 * used axis, and STOP with the same mask stops all of them. */
static int test_panel_all_motor_jog(void) {
    pc_all_jog_facts_t f = {};
    f.used_mask = 0x0F;
    f.homed_mask = 0x0F;
    f.span_ok_mask = 0x0F;
    f.state = MC_STATUS_IDLE;
    uint8_t mask = pc_all_jog_mask(&f);
    ASSERT(mask == 0x0F);

    f.used_mask = 0x05;
    ASSERT(pc_all_jog_mask(&f) == 0x05);
    f.used_mask = 0x0F;

    /* Any used motor without a stored range refuses the whole command. */
    f.span_ok_mask = 0x0E;
    ASSERT(pc_all_jog_mask(&f) == 0);
    f.span_ok_mask = 0x0F;
    f.homed_mask = 0x0D;
    ASSERT(pc_all_jog_mask(&f) == 0);
    f.homed_mask = 0x0F;
    f.state = MC_STATUS_HOMING;
    ASSERT(pc_all_jog_mask(&f) == 0);
    f.state = MC_STATUS_FAULT;
    ASSERT(pc_all_jog_mask(&f) == 0);
    f.state = MC_STATUS_WAIT_DRIVER;
    ASSERT(pc_all_jog_mask(&f) == 0);
    f.state = MC_STATUS_IDLE;
    f.used_mask = 0;
    ASSERT(pc_all_jog_mask(&f) == 0);

    /* Production frame + node planner: UP with the mask reaches all four
     * axes; STOP with the same mask cancels all four. */
    f.used_mask = 0x0F;
    mask = pc_all_jog_mask(&f);
    mc_command_t cmd = {};
    cmd.action = MC_CMD_UP;
    cmd.axis_mask = mask;
    cmd.distance_mm = 10;
    cmd.speed_mm_s = 20;
    uint8_t payload[8];
    ASSERT(mc_pack_command(&cmd, payload) == 0);
    mc_command_t back = {};
    ASSERT(mc_unpack_command(payload, 8, &back) == 0);
    ASSERT(back.axis_mask == 0x0F);

    fly_node::AxisFacts af[MC_AXIS_COUNT] = {};
    for (int i = 0; i < 4; ++i) {
        af[i].driver_ready = true;
        af[i].homed = true;
        af[i].steps_per_mm_q16 = 256 * 1000;
        af[i].current_steps = 10000;
        af[i].span_steps = 30000;
    }
    fly_node::AxisPlan plan[MC_AXIS_COUNT] = {};
    const uint8_t n = fly_node::plan_jog(true, back.axis_mask, 10, 20, af,
                                         plan);
    ASSERT(n == 4);
    for (int i = 0; i < 4; ++i) ASSERT(plan[i].axis == (uint8_t)i);
    const fly_node::StopPlan sp = fly_node::plan_stop(back.axis_mask);
    ASSERT(sp.axis_mask == 0x0F);

    /* Missing span in the planner is refused (no motion). */
    af[3].span_steps = 0;
    ASSERT(fly_node::plan_jog(true, 0x0F, 10, 20, af, plan) == 0);
    return 0;
}

/* T39 — a failed HOME ALL axis clears from node facts (HEALTH homed_mask /
 * SPAN_REPORT) and the AXIS HOME tile colour follows the live state. */
static int test_panel_axis_home_realtime(void) {
    /* AX0 and AX1 failed in HOME ALL. */
    uint8_t failed = 0x03;
    /* HEALTH reports AX0 homed: the stale failure clears, AX1 stays failed. */
    failed = pc_axis_failed_from_homed(failed, 0x01);
    ASSERT(failed == 0x02);
    ASSERT(pc_home_tile_state(failed, 0x01, 0x03, 0xFF, 0) ==
           PC_HOME_TILE_HOMED);
    ASSERT(pc_home_tile_state(failed, 0x01, 0x03, 0xFF, 1) ==
           PC_HOME_TILE_FAILED);

    /* A successful serial SPAN_REPORT on AX1 clears its failed bit too. */
    failed = pc_axis_failed_from_span(failed, 1, 0);
    ASSERT(failed == 0);
    ASSERT(pc_home_tile_state(failed, 0x01, 0x03, 0xFF, 1) ==
           PC_HOME_TILE_ASSIGNED);
    failed = pc_axis_failed_from_homed(failed, 0x03);
    ASSERT(pc_home_tile_state(failed, 0x03, 0x03, 0xFF, 1) ==
           PC_HOME_TILE_HOMED);

    /* A failed SPAN_REPORT sets the bit again. */
    failed = pc_axis_failed_from_span(failed, 0, 1);
    ASSERT(failed == 0x01);
    ASSERT(pc_home_tile_state(failed, 0x03, 0x03, 0xFF, 0) ==
           PC_HOME_TILE_FAILED);
    /* Homing in progress and unassigned/unhomed states map as before. */
    ASSERT(pc_home_tile_state(0, 0, 0x01, 0, 0) == PC_HOME_TILE_HOMING);
    ASSERT(pc_home_tile_state(0, 0, 0x01, 0xFF, 0) == PC_HOME_TILE_ASSIGNED);
    ASSERT(pc_home_tile_state(0, 0, 0, 0xFF, 0) == PC_HOME_TILE_OFF);
    return 0;
}

static int reg_axis_home = add_test("T39 axis home colours follow node facts",
                                    test_panel_axis_home_realtime);

/* T28 — paired known board missing detection window and removal. */
static int test_panel_paired_missing(void) {
    pc_paired_watch_t w;
    pc_paired_watch_init(&w);
    /* Unpaired board absence is not an error. */
    ASSERT(!pc_paired_watch_update(&w, false, false, 1000));
    ASSERT(!pc_paired_watch_update(&w, false, false, 9000));
    /* Paired but absent: not immediately, only after the 2 s window. */
    ASSERT(!pc_paired_watch_update(&w, true, false, 10000));
    ASSERT(!pc_paired_watch_update(&w, true, false, 11999));
    ASSERT(pc_paired_watch_update(&w, true, false, 12000));
    ASSERT(w.missing);
    /* It returns and clears. */
    ASSERT(!pc_paired_watch_update(&w, true, true, 12100));
    ASSERT(!w.missing);
    ASSERT(!pc_paired_watch_update(&w, true, false, 13000));
    ASSERT(pc_paired_watch_update(&w, true, false, 15000));
    /* Deleting the paired record clears the error. */
    ASSERT(!pc_paired_watch_update(&w, false, false, 15100));
    ASSERT(!w.missing);

    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    const uint8_t u0[PC_UUID_LEN] = {1, 2, 3, 4, 5, 6};
    const uint8_t u1[PC_UUID_LEN] = {7, 8, 9, 10, 11, 12};
    ASSERT(pc_config_v2_set_board(&cfg, u0, 4, 123, 0, "ok"));
    ASSERT(pc_config_v2_set_board(&cfg, u1, 5, 123, 0, "ok"));
    cfg.positions[3].assigned = true;
    memcpy(cfg.positions[3].uuid, u0, PC_UUID_LEN);
    cfg.positions[3].axis = 2;
    cfg.positions[9].assigned = true;
    memcpy(cfg.positions[9].uuid, u1, PC_UUID_LEN);
    cfg.positions[9].axis = 1;
    ASSERT(pc_config_v2_remove_board(&cfg, 4));
    ASSERT(!pc_config_v2_remove_board(&cfg, 4));
    ASSERT(pc_config_v2_get_board_id(&cfg, u0) == -1);
    ASSERT(pc_config_v2_get_board_id(&cfg, u1) == 5);
    ASSERT(!cfg.positions[3].assigned);
    ASSERT(cfg.positions[9].assigned);
    return 0;
}

/* T42 — effective L_min: min(operator cap, shortest usable stroke over
 * commissioned axes with a measured span); cap above the minimum clamps. */
static int test_panel_effective_l_min(void) {
    const int32_t usable[2] = {14500, 23000};
    bool clamped = false;
    ASSERT(pc_effective_l_min_0p1mm(2000, usable, 2, &clamped) == 14500);
    ASSERT(clamped);
    clamped = true;
    ASSERT(pc_effective_l_min_0p1mm(1450, usable, 2, &clamped) == 14500);
    ASSERT(!clamped);  /* equal to the minimum is allowed, not clamped */
    clamped = true;
    ASSERT(pc_effective_l_min_0p1mm(1000, usable, 2, &clamped) == 10000);
    ASSERT(!clamped);
    const int32_t longer[1] = {23000};
    ASSERT(pc_effective_l_min_0p1mm(2000, longer, 1, &clamped) == 20000);
    ASSERT(!clamped);
    const int32_t with_unknown[2] = {14500, 0};
    ASSERT(pc_effective_l_min_0p1mm(2000, with_unknown, 2, &clamped) == 0);
    ASSERT(!clamped);
    ASSERT(pc_effective_l_min_0p1mm(2000, usable, 0, &clamped) == 0);
    ASSERT(pc_effective_l_min_0p1mm(2000, nullptr, 2, &clamped) == 0);
    return 0;
}

static int reg_effective_lmin = add_test("T42 effective L_min cap and minimum",
                                         test_panel_effective_l_min);

static int reg_paired_missing = add_test("T28 paired board missing window and removal",
                                         test_panel_paired_missing);

static int reg_touch = add_test("T67 touch simulator parser and state",
                                test_panel_touch_sim);
static int reg_numeric = add_test("T66 numeric keypad parse/validate/apply",
                                  test_panel_numeric_fields);
static int reg_all_jog = add_test("T43 all-motors jog mask and stop",
                                  test_panel_all_motor_jog);
