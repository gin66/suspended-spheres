/* test_commission.cpp — §9 items M1–M7 of motion_streaming_tdd.md.
 *
 * The host side runs the production panel config (lib/panel_core): the
 * (uuid, axis) -> position map, the uuid -> board_id map and the board-ID
 * allocator. The board side runs the production node classifier
 * (lib/can_core): ASK/DISC, ASSIGN and REIDENTIFY. There is no host double.
 */

#include "assert.h"
#include "can_core.h"
#include "motion_core.h"
#include "panel_core.h"
#include "test_list.h"

#include <string.h>

#include <fstream>
#include <string>

#ifndef ESP32GUI_COMMISSION_CPP
#define ESP32GUI_COMMISSION_CPP "esp32gui/src/commission.cpp"
#endif

static void make_uuid(uint8_t out[PC_UUID_LEN], int seed) {
    for (int i = 0; i < PC_UUID_LEN; ++i)
        out[i] = (uint8_t)(seed * 17 + i * 3 + 1);
}

static can_core::State state_with(int board_id) {
    can_core::State s;
    s.board_id = board_id;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s.position_field[i] = -1;
    return s;
}

/* M1 — the production panel config maps (uuid, axis) -> position and
 * uuid -> board_id, exact for 30 boards and 120 positions. */
static int test_m1_host_table(void) {
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    ASSERT(cfg.grid_cols * cfg.grid_rows >= PC_MAX_POSITIONS);

    uint8_t uuid[PC_MAX_BOARDS][PC_UUID_LEN];
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        make_uuid(uuid[i], i);
        ASSERT(pc_config_v2_set_board(&cfg, uuid[i], i, 0, 0, ""));
        ASSERT(pc_config_v2_get_board_id(&cfg, uuid[i]) == i);
    }

    for (int i = 0; i < PC_MAX_POSITIONS; ++i) {
        cfg.positions[i].assigned = true;
        memcpy(cfg.positions[i].uuid, uuid[i / MC_AXES_PER_NODE],
               PC_UUID_LEN);
        cfg.positions[i].axis = (uint8_t)(i % MC_AXES_PER_NODE);
    }
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        for (uint8_t axis = 0; axis < MC_AXES_PER_NODE; ++axis) {
            ASSERT(pc_config_v2_find_position(&cfg, uuid[i], axis) ==
                   i * MC_AXES_PER_NODE + axis);
        }
    }
    ASSERT(pc_config_v2_find_position(&cfg, uuid[0], MC_AXES_PER_NODE) == -1);
    return 0;
}

/* M2 — a repeated UUID keeps its board ID; the production allocator never
 * hands out an ID that is already in the live table or the config. */
static int test_m2_no_duplicate_board(void) {
    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    uint8_t a[PC_UUID_LEN], b[PC_UUID_LEN];
    make_uuid(a, 1);
    make_uuid(b, 2);

    bool taken[PC_MAX_BOARDS] = {false};
    ASSERT(pc_config_v2_next_free_board_id(&cfg, taken) == 0);
    ASSERT(pc_config_v2_set_board(&cfg, a, 0, 0, 0, ""));
    ASSERT(pc_config_v2_get_board_id(&cfg, a) == 0);
    ASSERT(pc_config_v2_next_free_board_id(&cfg, taken) == 1);

    /* A board already live with ID 2 must be skipped even before the config
     * is written. */
    taken[2] = true;
    ASSERT(pc_config_v2_next_free_board_id(&cfg, taken) == 1);
    ASSERT(pc_config_v2_set_board(&cfg, b, 1, 0, 0, ""));
    ASSERT(pc_config_v2_get_board_id(&cfg, b) == 1);
    ASSERT(pc_config_v2_get_board_id(&cfg, a) == 0);
    return 0;
}

/* M3 — an unidentified board answers ASK with one DISC request; an
 * identified board is silent (production can_core classifier). */
static int test_m3_ask_disc(void) {
    uint8_t uuid[PC_UUID_LEN];
    make_uuid(uuid, 3);
    uint8_t data[8] = {0};
    mc_pack_ask(data);
    const uint16_t ask = (uint16_t)mc_id_make(0, MC_TYPE_ASK);

    can_core::Decision d =
        can_core::classify(ask, 8, data, state_with(-1), uuid);
    ASSERT(d.action == can_core::Action::RequestDisc);
    d = can_core::classify(ask, 8, data, state_with(3), uuid);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

/* M4 — the advertise delay is uuid[0] % 10 ms and DISC is field 0, type 8. */
static int test_m4_backoff(void) {
    uint8_t f1[PC_UUID_LEN], f2[PC_UUID_LEN];
    make_uuid(f1, 4);
    make_uuid(f2, 5);
    f1[0] = 7;
    f2[0] = 10;
    uint8_t data[8] = {0};
    mc_pack_ask(data);
    const uint16_t ask = (uint16_t)mc_id_make(0, MC_TYPE_ASK);

    can_core::Decision d =
        can_core::classify(ask, 8, data, state_with(-1), f1);
    ASSERT(d.action == can_core::Action::RequestDisc);
    ASSERT(d.stagger_ms == 7);
    d = can_core::classify(ask, 8, data, state_with(-1), f2);
    ASSERT(d.stagger_ms == 0);
    ASSERT(mc_id_field(mc_id_make(0, 8)) == 0);
    ASSERT(mc_id_type(mc_id_make(0, 8)) == 8);
    return 0;
}

/* M5 — ASSIGN becomes the board ID only when the payload matches this
 * board's UUID; the next ASK draws no DISC. */
static int test_m5_assign(void) {
    uint8_t own[PC_UUID_LEN], other[PC_UUID_LEN];
    make_uuid(own, 6);
    make_uuid(other, 7);
    uint8_t payload[8] = {0};
    ASSERT(mc_pack_uuid(own, payload) == 0);
    const uint16_t assign = (uint16_t)mc_id_make(4, MC_TYPE_ASSIGN);

    can_core::State s = state_with(-1);
    can_core::Decision d = can_core::classify(assign, 8, payload, s, other);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(d.board_id == -1);

    d = can_core::classify(assign, 8, payload, s, own);
    ASSERT(d.action == can_core::Action::Assigned);
    ASSERT(d.board_id == 4);
    s.board_id = d.board_id;

    uint8_t ask_data[8] = {0};
    mc_pack_ask(ask_data);
    d = can_core::classify((uint16_t)mc_id_make(0, MC_TYPE_ASK), 8, ask_data,
                           s, own);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

/* M6 — REIDENTIFY clears the RAM ID; the next ASK produces DISC and the
 * panel reassigns the board ID already stored for that UUID. The position
 * map is unchanged. */
static int test_m6_reassign_after_clear(void) {
    uint8_t uuid[PC_UUID_LEN];
    make_uuid(uuid, 8);

    pc_config_v2_t cfg;
    pc_config_v2_defaults(&cfg);
    ASSERT(pc_config_v2_set_board(&cfg, uuid, 5, 0, 0, ""));
    cfg.positions[20].assigned = true;
    memcpy(cfg.positions[20].uuid, uuid, PC_UUID_LEN);
    cfg.positions[20].axis = 0;
    cfg.positions[23].assigned = true;
    memcpy(cfg.positions[23].uuid, uuid, PC_UUID_LEN);
    cfg.positions[23].axis = 3;

    can_core::State s = state_with(5);
    uint8_t cmd[8] = {0};
    cmd[0] = MC_CMD_REIDENTIFY;
    can_core::Decision d = can_core::classify(
        (uint16_t)mc_id_make(MC_BOARD_ALL, MC_TYPE_COMMAND), 8, cmd, s,
        uuid);
    ASSERT(d.action == can_core::Action::Reidentify);
    ASSERT(d.board_id == -1);
    s.board_id = d.board_id;

    uint8_t ask[8] = {0};
    mc_pack_ask(ask);
    d = can_core::classify((uint16_t)mc_id_make(0, MC_TYPE_ASK), 8, ask, s,
                           uuid);
    ASSERT(d.action == can_core::Action::RequestDisc);

    const int stored = pc_config_v2_get_board_id(&cfg, uuid);
    ASSERT(stored == 5);
    ASSERT(pc_config_v2_find_position(&cfg, uuid, 0) == 20);
    ASSERT(pc_config_v2_find_position(&cfg, uuid, 3) == 23);

    uint8_t payload[8] = {0};
    ASSERT(mc_pack_uuid(uuid, payload) == 0);
    d = can_core::classify((uint16_t)mc_id_make(stored, MC_TYPE_ASSIGN), 8,
                           payload, s, uuid);
    ASSERT(d.action == can_core::Action::Assigned);
    ASSERT(d.board_id == stored);
    return 0;
}

/* M7 — periodic ASK: identified boards stay silent, an unidentified board
 * answers, and an ASK with no DISC ends the startup loop. All decisions come
 * from the production classifier. */
static int test_m7_periodic_ask(void) {
    uint8_t f1[PC_UUID_LEN], f2[PC_UUID_LEN];
    make_uuid(f1, 9);
    make_uuid(f2, 10);
    can_core::State boards[2] = {state_with(0), state_with(1)};
    uint8_t ask[8] = {0};
    mc_pack_ask(ask);
    const uint16_t ask_id = (uint16_t)mc_id_make(0, MC_TYPE_ASK);

    for (int round = 0; round < 3; ++round) {
        int emitted = 0;
        for (int i = 0; i < 2; ++i) {
            can_core::Decision d =
                can_core::classify(ask_id, 8, ask, boards[i],
                                   i == 0 ? f1 : f2);
            if (d.action == can_core::Action::RequestDisc) ++emitted;
        }
        ASSERT(emitted == 0);
    }

    boards[1].board_id = -1;
    int emitted = 0;
    for (int i = 0; i < 2; ++i) {
        can_core::Decision d = can_core::classify(
            ask_id, 8, ask, boards[i], i == 0 ? f1 : f2);
        if (d.action == can_core::Action::RequestDisc) ++emitted;
    }
    ASSERT(emitted == 1);

    uint8_t payload[8] = {0};
    ASSERT(mc_pack_uuid(f2, payload) == 0);
    can_core::Decision d = can_core::classify(
        (uint16_t)mc_id_make(1, MC_TYPE_ASSIGN), 8, payload, boards[1], f2);
    ASSERT(d.action == can_core::Action::Assigned);
    boards[1].board_id = d.board_id;
    d = can_core::classify(ask_id, 8, ask, boards[1], f2);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

/* M8 — ASSIGN/reconnect and the pre-play sync push the persisted geometry
 * (top margin, L_min, bottom margin and per-axis L_i) to the node.  The
 * node's power-on l_axis is 0 (no range); without this frame the play gate
 * sees panel NVS spans while the node has no band hold. */
static std::string commission_slice(const std::string &src,
                                    const char *begin, const char *end) {
    const size_t a = src.find(begin);
    if (a == std::string::npos) return std::string();
    const size_t b = src.find(end, a);
    if (b == std::string::npos) return std::string();
    return src.substr(a, b - a);
}

static int test_m8_geometry_pushed_on_assign(void) {
    std::ifstream f(ESP32GUI_COMMISSION_CPP, std::ios::binary);
    ASSERT(f.good());
    const std::string src((std::istreambuf_iterator<char>(f)),
                          std::istreambuf_iterator<char>());
    const std::string disc =
        commission_slice(src, "void handle_disc(", "\nvoid handle_status(");
    ASSERT(!disc.empty());
    ASSERT(disc.find("commission_send_geometry(assign_board)") !=
           std::string::npos);
    const std::string preplay =
        commission_slice(src, "bool commission_send_posmap(",
                         "\nbool commission_positions_for_board(");
    ASSERT(!preplay.empty());
    ASSERT(preplay.find("commission_send_geometry(board_id)") !=
           std::string::npos);
    const std::string sync =
        commission_slice(src, "void commission_sync_posmaps(", "\nvoid commission_init(");
    ASSERT(!sync.empty());
    ASSERT(sync.find("commission_send_geometry(ids[i])") != std::string::npos);
    return 0;
}

static int reg_m8 = add_test("M8 geometry pushed on assign and pre-play",
                             test_m8_geometry_pushed_on_assign);
static int reg_m1 = add_test("M1", test_m1_host_table);
static int reg_m2 = add_test("M2", test_m2_no_duplicate_board);
static int reg_m3 = add_test("M3", test_m3_ask_disc);
static int reg_m4 = add_test("M4", test_m4_backoff);
static int reg_m5 = add_test("M5", test_m5_assign);
static int reg_m6 = add_test("M6", test_m6_reassign_after_clear);
static int reg_m7 = add_test("M7", test_m7_periodic_ask);
