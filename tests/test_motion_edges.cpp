/* test_motion_edges.cpp — branch edges of the shared motion core that the
 * happy-path protocol/step tests do not reach. Every case asserts the
 * documented rejection/limit, so the 100 % branch gate is real coverage and
 * not a call that happens to fall through. */

#include "assert.h"
#include "motion_core.h"
#include "test_list.h"

#include <string.h>

static int test_edges_identifiers(void) {
    ASSERT(mc_raw_to_motor_field(-1) == -1);
    ASSERT(mc_raw_to_motor_field(120) == -1);
    ASSERT(mc_id_motion(0, -1) == -1);
    ASSERT(mc_id_motion(0, MC_WINDOW_MAX + 1) == -1);
    ASSERT(mc_id_make(-1, 3) == -1);

    /* Node→master types 9/13/14 are never accepted by a board. */
    const int id9 = mc_id_make(0, 9);
    const int id13 = mc_id_make(0, 13);
    const int id14 = mc_id_make(0, 14);
    ASSERT(id9 >= 0 && id13 >= 0 && id14 >= 0);
    ASSERT(mc_board_accepts_id(0, id9) == 0);
    ASSERT(mc_board_accepts_id(0, id13) == 0);
    ASSERT(mc_board_accepts_id(0, id14) == 0);
    return 0;
}

static int test_edges_posmap_duplicate(void) {
    uint8_t dup[MC_AXES_PER_NODE] = {5, 5, MC_POS_UNASSIGNED,
                                     MC_POS_UNASSIGNED};
    ASSERT(mc_posmap_valid(dup) == 0);

    mc_posmap_t m;
    memcpy(m.position, dup, sizeof(dup));
    m.seq = 0;
    uint8_t buf[8];
    ASSERT(mc_pack_param_posmap(&m, buf) == -1);
    return 0;
}

static int test_edges_command(void) {
    /* STOP is a valid action; the table-reject tests only used others. */
    mc_command_t c = {MC_CMD_STOP, MC_AXIS_MASK_ALL, 0, 0, 0};
    uint8_t buf[8];
    ASSERT(mc_pack_command(&c, buf) == 0);
    return 0;
}

static int test_edges_assign_tail(void) {
    const uint8_t own[MC_UUID_LEN] = {1, 2, 3, 4, 5, 6};
    uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 0, 0};
    int board = 9;

    payload[6] = 0;
    payload[7] = 1;
    ASSERT(mc_assign_board(&board, 3, payload, own) == -1);

    payload[7] = 0;
    ASSERT(mc_assign_board(&board, 3, payload, own) == 0);
    ASSERT(board == 3);
    return 0;
}

static int test_edges_bus(void) {
    ASSERT(mc_bus_motion_frames_s(3, 12) == -1);   /* dt not 10/11/15 */
    ASSERT(mc_window_plan_ok(1000, 2000, 0, 0) == 0);
    ASSERT(mc_window_plan_ok(1000, 2000, 0, -1) == 0);
    return 0;
}

static int test_edges_transition(void) {
    uint32_t speed = 0, accel = 0;
    ASSERT(mc_transition_speed_accel(100, 100, 0, &accel) == -1);
    ASSERT(mc_transition_speed_accel(100, 100, &speed, 0) == -1);

    /* A tiny move over a long window hits both 32 Hz floors. */
    ASSERT(mc_transition_speed_accel(1, 1000, &speed, &accel) == 0);
    ASSERT(speed == 32 && accel == 32);

    /* A huge move in 1 ms saturates the uint32 rails. */
    ASSERT(mc_transition_speed_accel(2000000000, 1, &speed, &accel) == 0);
    ASSERT(speed == 0xFFFFFFFFu && accel == 0xFFFFFFFFu);
    return 0;
}

static int test_edges_trajectory_range(void) {
    mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16);
    int16_t steps[4];
    uint16_t ticks = 0;

    /* Starts at 0, dips negative mid-window, returns to 0 at the end: the
     * endpoints pass the push range check but the sample is out of range.
     * FR-MOT-017: the band holds at its edge instead of faulting — the
     * commanded target clamps at the floor and the chunk path stays
     * healthy; mc_eval still reports the unclamped reference. */
    mc_core_reset();
    mc_set_axis_span_um(0, 0);
    mc_set_axis_floor_um(0, 0);
    mc_segment_t dip = {0, mc_speed_encode(-1000), 2, 0};
    ASSERT(mc_trajectory_push(0, 0, 0, 1000000, &dip) == 0);
    int32_t cum = 0;
    for (int64_t t = 0; t <= 1000000; t += 1000) {
        ASSERT(mc_step_chunk(steps, &ticks, t, 1000) == 0);
        cum += steps[0];
    }
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_RANGE) == 0);
    ASSERT(mc_eval(0, 500000) < 0);  /* the reference really dipped */
    ASSERT(cum == 0);                /* held at the floor, no step below */
    return 0;
}

static int test_edges_trajectory_chunk(void) {
    mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16);
    int16_t steps[4];
    uint16_t ticks = 0;

    /* Down at 1 m/s for 10 ms drops the target by far more than the 128-step
     * chunk limit, in the negative direction. */
    mc_core_reset();
    mc_segment_t down = {mc_um_to_code(1000000), mc_speed_encode(-1000000),
                         0, 0};
    ASSERT(mc_trajectory_push(0, 0, 0, 20000, &down) == 0);
    ASSERT(mc_step_chunk(steps, &ticks, 10000, 1000) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_CHUNK) != 0);
    return 0;
}

static int test_edges_trajectory_join(void) {
    int16_t steps[4];
    uint16_t ticks = 0;
    mc_segment_t first = {mc_um_to_code(1000000), mc_speed_encode(1000), 0, 0};

    /* Negative position gap: the join check sees a negative p_gap. */
    mc_core_reset();
    ASSERT(mc_trajectory_push(0, 0, 0, 10000, &first) == 0);
    const int32_t end_code =
        mc_um_to_code(mc_segment_eval_um(&first, 10000));
    mc_segment_t back = {(uint16_t)(end_code - 5), first.v0, 0, 0};
    ASSERT(mc_trajectory_push(0, 0, 10000, 10000, &back) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) != 0);

    /* Position joins, but the velocity jumps by more than one code. */
    mc_core_reset();
    ASSERT(mc_trajectory_push(0, 0, 0, 10000, &first) == 0);
    mc_segment_t faster = {(uint16_t)end_code, mc_speed_encode(5000), 0, 0};
    ASSERT(mc_trajectory_push(0, 0, 10000, 10000, &faster) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) != 0);

    /* Leave the core clean for later tests. */
    mc_core_reset();
    (void)steps;
    (void)ticks;
    return 0;
}

static int test_edges_id_valid_paths(void) {
    /* A motion field above the valid range is rejected. */
    const int bad_motion = MC_MOTION_BIT | (121 << 3);
    ASSERT(mc_id_valid(bad_motion) == 0);
    ASSERT(mc_id_motor(bad_motion) == -1);

    /* Broadcast types need board 0. */
    ASSERT(mc_id_valid((2 << 6) | (1 << 1)) == 0);
    /* Board frames accept 0…29 or 31, never 30. */
    ASSERT(mc_id_valid((3 << 6) | (30 << 1)) == 0);
    /* Node→master types accept only 0…29. */
    ASSERT(mc_id_valid((9 << 6) | (30 << 1)) == 0);
    ASSERT(mc_id_valid((1 << 6) | (30 << 1)) == 0);
    /* Reserved type 15 is not a board frame. */
    ASSERT(mc_id_board((15 << 6)) == -1);
    return 0;
}

static int test_edges_cadence(void) {
    int n = 0, dt = 0;
    ASSERT(mc_cadence_change(3, 10, 0, 1, &n, &dt) == 0);
    ASSERT(n == 3 && dt == 10);
    ASSERT(mc_cadence_change(4, 11, 0, 1, &n, &dt) == 0);
    ASSERT(n == 4 && dt == 11);
    ASSERT(mc_cadence_change(3, 15, 0, 1, &n, &dt) == 0);
    return 0;
}

static int test_edges_sign_span(void) {
    int16_t steps[4];
    uint16_t ticks = 0;

    /* Wiring truth is validated; the crossing applies the sign. */
    ASSERT(mc_set_axis_hw_sign(0, -1) == 0);
    ASSERT(mc_set_axis_hw_sign(1, +1) == 0);
    ASSERT(mc_set_axis_hw_sign(0, 0) == -1);
    ASSERT(mc_set_axis_hw_sign(0, +2) == -1);
    ASSERT(mc_axis_hw_sign(0) == -1 && mc_axis_hw_sign(1) == 1);

    /* Round trip through the signed crossing is the identity with a clean
     * calibration (10 steps/mm: 1 um = 10 steps in q16). */
    ASSERT(mc_set_axis_steps_per_mm_q16(0, 655360) == 0);
    ASSERT(mc_steps_to_um_axis(0, mc_um_to_steps_axis(0, 1000)) == 1000);

    /* The same convention move yields opposite hardware deltas on
     * oppositely wired axes - the show must move both axes the same way
     * in the convention, whichever way their direction pin points. */
    mc_core_reset();
    ASSERT(mc_set_axis_steps_per_mm_q16(1, 655360) == 0);
    mc_segment_t down = {mc_um_to_code(100000), mc_speed_encode(-100000),
                         0, 0};
    ASSERT(mc_trajectory_push(0, 0, 0, 20000, &down) == 0);
    ASSERT(mc_trajectory_push(1, 0, 0, 20000, &down) == 0);
    ASSERT(mc_step_chunk(steps, &ticks, 10000, 1000) == 0);
    ASSERT(steps[1] != 0);
    ASSERT(steps[0] == -steps[1]);

    /* Lower endstop: a reference beyond the stored span is held at the
     * span — exactly in step space. The fresh axis seeds at p0 = 0 (inside
     * the band) and the climb at 100 mm/s leaves the band within the
     * window. The 150 µm edge is 1.5 steps at 10 steps/mm: rounding the
     * edge in µm would command step 2 (= 200 µm, past the endstop); the
     * hold commands the last whole step inside the band (todo/18, SE1). */
    ASSERT(mc_set_axis_span_um(1, 150) == 0);
    mc_core_reset();
    mc_segment_t low = {mc_um_to_code(0), mc_speed_encode(100000), 0, 0};
    ASSERT(mc_trajectory_push(1, 0, 0, 20000, &low) == 0);
    ASSERT(mc_step_chunk(steps, &ticks, 10000, 1000) == 0);
    ASSERT((mc_axis_fault_flags(1) & MC_FAULT_RANGE) == 0);
    ASSERT(steps[1] == 1);
    ASSERT(mc_eval(1, 10000) > 150);  /* the reference left the band */

    /* Playable floor: the node sets the top margin; the band holds at the
     * margin edge instead of faulting. The axis sits at the floor and the
     * segment climbs past it: the reference leaves the band, the command
     * holds at the floor. */
    ASSERT(mc_set_axis_span_um(1, 0) == 0);
    ASSERT(mc_set_axis_floor_um(1, 500000) == 0);
    mc_core_reset();
    ASSERT(mc_axis_seed(1, 500000) == 0);
    mc_segment_t hi = {mc_um_to_code(500000), mc_speed_encode(-100000), 0, 0};
    ASSERT(mc_trajectory_push(1, 0, 0, 20000, &hi) == 0);
    ASSERT(mc_step_chunk(steps, &ticks, 10000, 1000) == 0);
    ASSERT((mc_axis_fault_flags(1) & MC_FAULT_RANGE) == 0);
    ASSERT(steps[1] == 0);               /* held at the floor */
    ASSERT(mc_eval(1, 10000) < 500000);  /* the reference left the band */

    /* Restore defaults so later suites see the unchanged convention. */
    ASSERT(mc_set_axis_hw_sign(0, +1) == 0);
    ASSERT(mc_set_axis_span_um(1, 0) == 0);
    ASSERT(mc_set_axis_floor_um(1, 0) == 0);
    ASSERT(mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16) == 0);
    ASSERT(mc_set_axis_steps_per_mm_q16(1, MC_STEPS_PER_MM_Q16) == 0);
    return 0;
}

/* E-TKE — the take-extent mapping (FR-MOT-017, todo/41): a take that fits
 * L_min plays unchanged, the equality boundary included; a larger take is
 * scaled down by L_min/take_max — p0, v0, a0 and j with one scale for the
 * whole segment, so the speeds scale with the position.  The acceptance is
 * "scaled down, speeds included": the v0/a0/j assertions are the catch a
 * p0-only scale-down would otherwise slip through (todo/41 quality finding). */
static int test_edges_take_scale(void) {
    mc_take_segment_to_physical(NULL, 14500, 2900000);  /* null: no crash */

    /* A fitting take plays its authored millimetres; the boundary is the
     * equality take_max == L_min. */
    const mc_segment_t authored = {mc_um_to_code(1200000), 8880, 100, -200};
    mc_segment_t fit = authored;
    mc_take_segment_to_physical(&fit, 14500, 1450000);  /* take == L_min */
    ASSERT(fit.p0 == authored.p0 && fit.v0 == authored.v0 &&
           fit.a0 == authored.a0 && fit.j == authored.j);
    fit = authored;
    mc_take_segment_to_physical(&fit, 14500, 1000000);  /* take < L_min */
    ASSERT(fit.p0 == authored.p0 && fit.v0 == authored.v0 &&
           fit.a0 == authored.a0 && fit.j == authored.j);

    /* Larger take: L_min = 1450 mm, take max = 2900 mm — the scale is
     * exactly 1/2.  p0 scales in µm and re-encodes; the raw v0/a0/j codes
     * scale by the same factor (v0 8880 decodes to 355.2 mm/s, scaled to
     * 4440 = 177.6 mm/s). */
    mc_segment_t big = authored;
    mc_take_segment_to_physical(&big, 14500, 2900000);
    ASSERT(big.p0 == mc_um_to_code(600000));
    ASSERT(big.v0 == 4440);
    ASSERT(big.a0 == 50);
    ASSERT(big.j == -100);
    return 0;
}

static int reg_edges1 = add_test("E-GID", test_edges_identifiers);
static int reg_edges2 = add_test("E-POS", test_edges_posmap_duplicate);
static int reg_edges3 = add_test("E-CMD", test_edges_command);
static int reg_edges4 = add_test("E-ASN", test_edges_assign_tail);
static int reg_edges5 = add_test("E-BUS", test_edges_bus);
static int reg_edges6 = add_test("E-TRN", test_edges_transition);
static int reg_edges7 = add_test("E-RNG", test_edges_trajectory_range);
static int reg_edges8 = add_test("E-CHK", test_edges_trajectory_chunk);
static int reg_edges9 = add_test("E-JON", test_edges_trajectory_join);
static int reg_edges10 = add_test("E-IDV", test_edges_id_valid_paths);
static int reg_edges11 = add_test("E-CAD", test_edges_cadence);
static int reg_edges12 = add_test("E-SGN", test_edges_sign_span);
static int reg_edges13 = add_test("E-TKE", test_edges_take_scale);
