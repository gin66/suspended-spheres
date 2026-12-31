/* test_can_core.cpp — node CAN receive policy (lib/can_core). Pure host
 * tests: identifier classification, POSMAP/DISC/VERSION handling, posmap and
 * drum helpers, and the wrap-correct due() predicate. */

#include "assert.h"
#include "can_core.h"
#include "motion_core.h"
#include "test_list.h"

namespace {

can_core::State state_with(int board, int16_t f0 = -1, int16_t f1 = -1,
                           int16_t f2 = -1, int16_t f3 = -1) {
    can_core::State s;
    s.board_id = board;
    s.position_field[0] = f0;
    s.position_field[1] = f1;
    s.position_field[2] = f2;
    s.position_field[3] = f3;
    return s;
}

void make_uuid(uint8_t uuid[MC_UUID_LEN], uint8_t seed) {
    for (int i = 0; i < MC_UUID_LEN; ++i) uuid[i] = (uint8_t)(seed + i);
}

void assign_payload(uint8_t buf[8], const uint8_t uuid[MC_UUID_LEN]) {
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    for (int i = 0; i < MC_UUID_LEN; ++i) buf[i] = uuid[i];
}

}  // namespace

static int test_owns_motion_field(void) {
    const can_core::State s = state_with(0, -1, 9, -1, -1);
    ASSERT(can_core::owns_motion_field(s, 9));
    ASSERT(!can_core::owns_motion_field(s, 8));
    ASSERT(!can_core::owns_motion_field(state_with(0), 0));
    return 0;
}

static int test_posmap_fields(void) {
    mc_posmap_t m = {};
    m.position[0] = 5;
    m.position[1] = MC_POS_UNASSIGNED;
    m.position[2] = 7;
    m.position[3] = MC_POS_UNASSIGNED;
    m.seq = 3;
    int16_t f[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    can_core::posmap_fields(m, f);
    ASSERT(f[0] == mc_position_field(5));
    ASSERT(f[1] == -1);
    ASSERT(f[2] == mc_position_field(7));
    ASSERT(f[3] == -1);
    can_core::posmap_fields(m, nullptr);  // null guard
    return 0;
}

/* CC2b — the moved identity/map policy: motor and position lookup, board id,
 * geometry, re-identify latch, and POSMAP install. */
static int test_identity_policy(void) {
    can_core::State s = state_with(4, -1, 9, 7, -1);
    ASSERT(can_core::assigned_board_id(s) == 4);
    ASSERT(can_core::motor_for_field(s, 9) == 1);
    ASSERT(can_core::motor_for_field(s, 7) == 2);
    ASSERT(can_core::motor_for_field(s, 8) == -1);
    ASSERT(can_core::position_for_axis(s, 1) == MC_POS_UNASSIGNED);
    ASSERT(can_core::position_for_axis(s, 4) == -1);

    mc_posmap_t m = {};
    m.position[0] = 5;
    m.position[1] = 6;
    m.position[2] = MC_POS_UNASSIGNED;
    m.position[3] = MC_POS_UNASSIGNED;
    m.seq = 9;
    can_core::set_posmap(s, m);
    ASSERT(can_core::motor_for_field(s, mc_position_field(5)) == 0);
    ASSERT(can_core::position_for_axis(s, 0) == 5);
    ASSERT(can_core::position_for_axis(s, 2) == MC_POS_UNASSIGNED);

    ASSERT(can_core::geometry(s).top_margin_0p1mm == 100);
    uint8_t g[8] = {MC_PARAM_GEOMETRY, 50, 0, 0xF4, 0x01, 150, 0, 0};
    ASSERT(can_core::apply_geometry(s, g));
    ASSERT(can_core::geometry(s).top_margin_0p1mm == 50);

    ASSERT(!s.reidentify_requested);
    ASSERT(!can_core::take_reidentify_request(s));
    s.reidentify_requested = true;
    ASSERT(can_core::take_reidentify_request(s));
    ASSERT(!can_core::take_reidentify_request(s));
    return 0;
}

static int test_drum(void) {
    ASSERT(can_core::drum_steps_per_mm_q16(0) == MC_STEPS_PER_MM_Q16);
    ASSERT(can_core::drum_steps_per_mm_q16(5000) == MC_STEPS_PER_MM_Q16);
    ASSERT(can_core::drum_steps_per_mm_q16(800) ==
           mc_steps_per_mm_q16_from_circumference_0p1mm(800));
    return 0;
}

static int test_due(void) {
    ASSERT(can_core::due(100, 100));
    ASSERT(can_core::due(101, 100));
    ASSERT(!can_core::due(99, 100));
    // Wrap-correct across 2^32.
    ASSERT(can_core::due(5, 0xFFFFFFF0u));
    ASSERT(!can_core::due(0xFFFFFFF0u, 5));
    return 0;
}

static int test_classify_invalid(void) {
    const can_core::State s = state_with(0);
    const uint8_t data[8] = {};
    can_core::Decision d = can_core::classify(0x800, 8, data, s, nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(!d.queue);
    return 0;
}

static int test_classify_motion(void) {
    const uint8_t data[8] = {};
    const int id = mc_id_make(9, 0);
    can_core::Decision d =
        can_core::classify((uint16_t)id, 8, data, state_with(0, 9), nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(d.queue);
    d = can_core::classify((uint16_t)id, 8, data, state_with(0, 8), nullptr);
    ASSERT(!d.queue);
    return 0;
}

static int test_classify_ask(void) {
    const uint8_t data[8] = {};
    uint8_t uuid[MC_UUID_LEN];
    make_uuid(uuid, 11);  // uuid[0] = 11 -> stagger 1
    const int id = mc_id_make(0, MC_TYPE_ASK);
    can_core::Decision d = can_core::classify(
        (uint16_t)id, 8, data, state_with(-1), uuid);
    ASSERT(d.action == can_core::Action::RequestDisc);
    ASSERT(d.stagger_ms == 1);
    ASSERT(d.queue);
    // Already identified: ASK is ignored but still queued (not prefiltered).
    d = can_core::classify((uint16_t)id, 8, data, state_with(4), uuid);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(d.queue);
    // No uuid: stagger 0.
    d = can_core::classify((uint16_t)id, 8, data, state_with(-1), nullptr);
    ASSERT(d.action == can_core::Action::RequestDisc);
    ASSERT(d.stagger_ms == 0);
    return 0;
}

static int test_classify_assign(void) {
    uint8_t uuid[MC_UUID_LEN];
    make_uuid(uuid, 3);
    uint8_t payload[8];
    assign_payload(payload, uuid);
    const int id = mc_id_make(7, MC_TYPE_ASSIGN);
    can_core::State s = state_with(-1);
    can_core::Decision d =
        can_core::classify((uint16_t)id, 8, payload, s, uuid);
    ASSERT(d.action == can_core::Action::Assigned);
    ASSERT(d.board_id == 7);
    ASSERT(d.queue);
    // Wrong uuid: no action.
    uint8_t other[MC_UUID_LEN];
    make_uuid(other, 4);
    d = can_core::classify((uint16_t)id, 8, payload, s, other);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(d.queue);
    // No uuid: never assign.
    d = can_core::classify((uint16_t)id, 8, payload, s, nullptr);
    ASSERT(d.action == can_core::Action::None);
    // Null payload is rejected by mc_assign_board.
    d = can_core::classify((uint16_t)id, 8, nullptr, s, uuid);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

static int test_classify_version(void) {
    const uint8_t data[8] = {};
    const int id = mc_id_make(MC_BOARD_ALL, MC_TYPE_VERSION_REQ);
    can_core::Decision d =
        can_core::classify((uint16_t)id, 8, data, state_with(13), nullptr);
    ASSERT(d.action == can_core::Action::ScheduleVersion);
    ASSERT(d.stagger_ms == 3);  // 13 % 10
    ASSERT(d.queue);
    // Not identified: no response.
    d = can_core::classify((uint16_t)id, 8, data, state_with(-1), nullptr);
    ASSERT(d.action == can_core::Action::None);
    // Addressed to another board.
    const int one = mc_id_make(5, MC_TYPE_VERSION_REQ);
    d = can_core::classify((uint16_t)one, 8, data, state_with(6), nullptr);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

static int test_classify_param(void) {
    uint8_t data[8] = {};
    const int id = mc_id_make(MC_BOARD_ALL, MC_TYPE_PARAM);
    data[0] = MC_PARAM_POSMAP;
    can_core::Decision d =
        can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyPosmap);
    ASSERT(!d.queue);  // PARAM is filtered from the main loop

    data[0] = MC_PARAM_DRUM;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyDrum);
    ASSERT(!d.queue);

    // Short frame or a different sub-command: no action, still filtered.
    d = can_core::classify((uint16_t)id, 7, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(!d.queue);
    data[0] = 13;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::None);

    data[0] = MC_PARAM_MOTION;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyMotion);
    data[0] = MC_PARAM_HOME_A;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyHomeA);
    data[0] = MC_PARAM_HOME_B;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyHomeB);
    data[0] = MC_PARAM_JOG;
    d = can_core::classify((uint16_t)id, 8, data, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::CopyJog);
    // Addressed to another board.
    const int one = mc_id_make(5, MC_TYPE_PARAM);
    data[0] = MC_PARAM_POSMAP;
    d = can_core::classify((uint16_t)one, 8, data, state_with(6), nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(!d.queue);
    // A null payload cannot carry a sub-command.
    d = can_core::classify((uint16_t)id, 8, nullptr, state_with(2), nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(!d.queue);
    return 0;
}

static int test_classify_reidentify(void) {
    uint8_t data[8] = {};
    data[0] = MC_CMD_REIDENTIFY;
    const int id = mc_id_make(MC_BOARD_ALL, MC_TYPE_COMMAND);
    can_core::Decision d =
        can_core::classify((uint16_t)id, 8, data, state_with(4), nullptr);
    ASSERT(d.action == can_core::Action::Reidentify);
    ASSERT(d.board_id == -1);
    ASSERT(d.queue);  // COMMAND is not prefiltered
    // Null data cannot carry the sub-command.
    d = can_core::classify((uint16_t)id, 8, nullptr, state_with(4), nullptr);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

static int test_classify_prefilter(void) {
    const uint8_t data[8] = {};
    const int miss = mc_id_make(3, MC_TYPE_MISS);
    can_core::Decision d =
        can_core::classify((uint16_t)miss, 8, data, state_with(3), nullptr);
    ASSERT(d.action == can_core::Action::None);
    ASSERT(!d.queue);
    const int span = mc_id_make(3, MC_TYPE_SPAN_REPORT);
    d = can_core::classify((uint16_t)span, 8, data, state_with(3), nullptr);
    ASSERT(!d.queue);
    return 0;
}

/* CC13 — both directions of every field/frame-length/payload guard so the
 * classifier is branch-complete. */
static int test_classify_all_branches(void) {
    uint8_t data[8] = {};
    const can_core::State s5 = state_with(5);

    // VERSION_REQ addressed to this board (not the broadcast).
    const int v5 = mc_id_make(5, MC_TYPE_VERSION_REQ);
    can_core::Decision d =
        can_core::classify((uint16_t)v5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::ScheduleVersion);

    const int p5 = mc_id_make(5, MC_TYPE_PARAM);
    const int p6 = mc_id_make(6, MC_TYPE_PARAM);

    // POSMAP addressed to this board; then a short frame and a null payload.
    data[0] = MC_PARAM_POSMAP;
    d = can_core::classify((uint16_t)p5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyPosmap);
    d = can_core::classify((uint16_t)p5, 7, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    d = can_core::classify((uint16_t)p5, 8, nullptr, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);

    // DRUM addressed to this board, a short frame, a null payload, and a
    // frame for another board.
    data[0] = MC_PARAM_DRUM;
    d = can_core::classify((uint16_t)p5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyDrum);
    d = can_core::classify((uint16_t)p5, 7, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    d = can_core::classify((uint16_t)p5, 8, nullptr, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    d = can_core::classify((uint16_t)p6, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);

    // GEOMETRY and the low-nibble GEOMETRY_L form, addressed to this board.
    data[0] = MC_PARAM_GEOMETRY;
    d = can_core::classify((uint16_t)p5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyGeometry);
    data[0] = MC_PARAM_GEOMETRY_L;
    d = can_core::classify((uint16_t)p5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyGeometryL);
    // Broadcast field, then another board: both sides of the field check.
    const int p_all = mc_id_make(MC_BOARD_ALL, MC_TYPE_PARAM);
    data[0] = MC_PARAM_GEOMETRY;
    d = can_core::classify((uint16_t)p_all, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyGeometry);
    d = can_core::classify((uint16_t)p6, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    data[0] = MC_PARAM_GEOMETRY_L;
    d = can_core::classify((uint16_t)p_all, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopyGeometryL);
    d = can_core::classify((uint16_t)p6, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);

    // REIDENTIFY addressed to this board, a short frame, a different
    // sub-command, and another board.
    const int c5 = mc_id_make(5, MC_TYPE_COMMAND);
    const int c6 = mc_id_make(6, MC_TYPE_COMMAND);
    data[0] = MC_CMD_REIDENTIFY;
    d = can_core::classify((uint16_t)c5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::Reidentify);
    d = can_core::classify((uint16_t)c5, 7, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    data[0] = MC_CMD_STOP;
    d = can_core::classify((uint16_t)c5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    data[0] = MC_CMD_REIDENTIFY;
    d = can_core::classify((uint16_t)c6, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

/* CC14 — PARAM/SPAN_CLEAR (thread exchange, NFR-MAINT-002): retire one
 * axis's RAM span count.  Applied on the CAN path like DIRPOL, never
 * queued to the main loop. */
static int test_classify_span_clear(void) {
    uint8_t data[8] = {};
    data[0] = MC_PARAM_SPAN_CLEAR;
    data[1] = 2;
    const can_core::State s5 = state_with(5);
    const int p5 = mc_id_make(5, MC_TYPE_PARAM);
    const int p6 = mc_id_make(6, MC_TYPE_PARAM);
    const int p_all = mc_id_make(MC_BOARD_ALL, MC_TYPE_PARAM);
    can_core::Decision d =
        can_core::classify((uint16_t)p5, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopySpanClear);
    ASSERT(!d.queue);
    d = can_core::classify((uint16_t)p_all, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::CopySpanClear);
    /* Addressed to another board. */
    d = can_core::classify((uint16_t)p6, 8, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    /* Short frame and null payload. */
    d = can_core::classify((uint16_t)p5, 7, data, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    d = can_core::classify((uint16_t)p5, 8, nullptr, s5, nullptr);
    ASSERT(d.action == can_core::Action::None);
    return 0;
}

/* CC15 — the power-on geometry carries no stored range until the panel
 * pushes it on ASSIGN/reconnect.  The old 2000 mm l_axis default silently
 * widened the node's band hold beyond the real stroke. */
static int test_default_geometry_no_range(void) {
    can_core::State s;
    const mc_geometry_t &g = can_core::geometry(s);
    ASSERT(g.top_margin_0p1mm == 100);
    ASSERT(g.l_min_0p1mm == 20000);
    ASSERT(g.bottom_margin_0p1mm == 200);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        ASSERT(g.l_axis_0p1mm[i] == 0);
    return 0;
}

static int reg_cc15 = add_test("CC15 default geometry has no range",
                               test_default_geometry_no_range);
static int reg_cc1 = add_test("CC1", test_owns_motion_field);
static int reg_cc2 = add_test("CC2", test_posmap_fields);
static int reg_cc2b = add_test("CC2b", test_identity_policy);
static int reg_cc3 = add_test("CC3", test_drum);
static int reg_cc4 = add_test("CC4", test_due);
static int reg_cc5 = add_test("CC5", test_classify_invalid);
static int reg_cc6 = add_test("CC6", test_classify_motion);
static int reg_cc7 = add_test("CC7", test_classify_ask);
static int reg_cc8 = add_test("CC8", test_classify_assign);
static int reg_cc9 = add_test("CC9", test_classify_version);
static int reg_cc10 = add_test("CC10", test_classify_param);
static int reg_cc11 = add_test("CC11", test_classify_reidentify);
static int reg_cc12 = add_test("CC12", test_classify_prefilter);
static int reg_cc13 = add_test("CC13", test_classify_all_branches);
static int reg_cc14 = add_test("CC14", test_classify_span_clear);
