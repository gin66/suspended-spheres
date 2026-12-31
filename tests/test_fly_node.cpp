/* test_fly_node.cpp — frame routing, movement plans, home plan and the
 * node-state ladder (lib/fly_node). Pure host tests, no hardware. */

#include "assert.h"
#include "fly_node.h"
#include "motion_core.h"
#include "test_list.h"

namespace {

fly_node::FrameInput frame_in(int id, int board) {
    fly_node::FrameInput in = {};
    in.id = id;
    in.board = board;
    in.node_state = MC_STATUS_IDLE;
    in.owns_motion_field = true;
    return in;
}

}  // namespace

static int test_classify_invalid(void) {
    ASSERT(fly_node::classify(frame_in(1, 0)) == fly_node::Incoming::Ignore);
    return 0;
}

static int test_classify_motion(void) {
    const int id = mc_id_make(0, 0);
    fly_node::FrameInput in = frame_in(id, 0);
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Motion);

    in.board = -1;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.homing_busy = true;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.node_state = MC_STATUS_FAULT;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.node_state = MC_STATUS_WAIT_DRIVER;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.owns_motion_field = false;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);
    return 0;
}

static int test_classify_sync(void) {
    const int id = mc_id_make(0, 2);
    ASSERT(fly_node::classify(frame_in(id, 0)) == fly_node::Incoming::Sync);

    fly_node::FrameInput in = frame_in(id, 0);
    in.homing_busy = true;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.node_state = MC_STATUS_FAULT;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);

    in = frame_in(id, 0);
    in.node_state = MC_STATUS_WAIT_DRIVER;
    ASSERT(fly_node::classify(in) == fly_node::Incoming::Ignore);
    return 0;
}

static int test_classify_command(void) {
    ASSERT(fly_node::classify(frame_in(mc_id_make(0, 4), 0)) ==
           fly_node::Incoming::Command);
    ASSERT(fly_node::classify(frame_in(mc_id_make(0, 4), -1)) ==
           fly_node::Incoming::Ignore);
    ASSERT(fly_node::classify(frame_in(mc_id_make(1, 4), 0)) ==
           fly_node::Incoming::Ignore);
    return 0;
}

static int test_classify_home_and_other(void) {
    ASSERT(fly_node::classify(frame_in(mc_id_make(0, 5), 0)) ==
           fly_node::Incoming::Home);
    ASSERT(fly_node::classify(frame_in(mc_id_make(0, 5), -1)) ==
           fly_node::Incoming::Ignore);
    ASSERT(fly_node::classify(frame_in(mc_id_make(1, 5), 0)) ==
           fly_node::Incoming::Ignore);
    ASSERT(fly_node::classify(frame_in(mc_id_make(0, 3), 0)) ==
           fly_node::Incoming::Ignore);
    return 0;
}

static int test_accept_command_action(void) {
    ASSERT(fly_node::accept_command_action(MC_CMD_STOP, 7, 0));
    ASSERT(fly_node::accept_command_action(MC_CMD_MOTOR_ENABLE, 31, 0, true,
                                           MC_STATUS_HOMING));
    ASSERT(fly_node::accept_command_action(MC_CMD_MOTOR_DISABLE, 31, 0, false,
                                           MC_STATUS_FAULT));
    ASSERT(!fly_node::accept_command_action(MC_CMD_MOTOR_ENABLE, 30, 0));
    ASSERT(fly_node::accept_command_action(MC_CMD_MOVE_TO, 0, 0));
    ASSERT(!fly_node::accept_command_action(MC_CMD_MOVE_TO, 1, 0));
    ASSERT(fly_node::accept_command_action(MC_CMD_ENTER_BOOTLOADER, 0, 0));
    ASSERT(!fly_node::accept_command_action(MC_CMD_ENTER_BOOTLOADER, 0, 1));
    ASSERT(!fly_node::accept_command_action(MC_CMD_ENTER_BOOTLOADER, 30, 30));
    // Homing/span owns the axis: only STOP may interrupt it.
    ASSERT(fly_node::accept_command_action(MC_CMD_STOP, 0, 0, true,
                                           MC_STATUS_HOMING));
    ASSERT(!fly_node::accept_command_action(MC_CMD_UP, 0, 0, true,
                                            MC_STATUS_HOMING));
    ASSERT(!fly_node::accept_command_action(MC_CMD_DOWN, 0, 0, true,
                                            MC_STATUS_HOMING));
    ASSERT(!fly_node::accept_command_action(MC_CMD_MOVE_TO, 0, 0, true,
                                            MC_STATUS_HOMING));
    // A faulted or unconfigured node accepts only STOP/recovery.
    ASSERT(!fly_node::accept_command_action(MC_CMD_UP, 0, 0, false,
                                            MC_STATUS_FAULT));
    ASSERT(fly_node::accept_command_action(MC_CMD_ENTER_BOOTLOADER, 0, 0,
                                           false, MC_STATUS_FAULT));
    ASSERT(!fly_node::accept_command_action(MC_CMD_MOVE_TO, 0, 0, false,
                                            MC_STATUS_WAIT_DRIVER));
    // Homing state alone (homing_busy clear) still rejects motion.
    ASSERT(!fly_node::accept_command_action(MC_CMD_UP, 0, 0, false,
                                            MC_STATUS_HOMING));
    return 0;
}

static int test_plan_jog_defaults(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        facts[i].driver_ready = true;
        facts[i].steps_per_mm_q16 = 65536;  /* 1 step/mm */
        /* FR-MOT-017: a multi-motor jog needs a range on every masked
         * motor; the axes below are unhomed, so the range only gates the
         * refusal and never clamps. */
        facts[i].span_steps = 100000;
    }
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n =
        fly_node::plan_jog(true, 0, 0, 0, facts, plans);
    ASSERT(n == MC_AXIS_COUNT);
    for (uint8_t k = 0; k < n; ++k) {
        ASSERT(plans[k].axis == k);
        /* 10 mm at 1 step/mm = 10 steps.  20 mm/s at 1 step/mm = 20 Hz, which
         * the 32 Hz minimum jog speed clamps up.  (These were 10000/20000 —
         * the ×1000 µm→mm bug; see FN26.) */
        ASSERT(plans[k].steps == -10);
        ASSERT(plans[k].speed_hz == 32);
        /* 1.5 m/s² × 1 step/mm = 1500 steps/s², derived from a_max. */
        ASSERT(plans[k].accel_hz2 == 1500);
    }
    return 0;
}

static int test_plan_jog_mask_and_ready(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].driver_ready = true;
    facts[0].steps_per_mm_q16 = 65536;
    facts[1].driver_ready = true;
    facts[1].steps_per_mm_q16 = 65536;
    facts[2].driver_ready = false;
    facts[2].steps_per_mm_q16 = 65536;
    facts[3].driver_ready = true;
    facts[3].steps_per_mm_q16 = 65536;
    /* FR-MOT-017: every masked motor needs a range (the refusal is about
     * the range, not the driver readiness this test exercises). */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) facts[i].span_steps = 100000;

    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n = fly_node::plan_jog(false, 0x0D, 5, 10, facts, plans);
    ASSERT(n == 2);
    ASSERT(plans[0].axis == 0);
    ASSERT(plans[0].steps == 5);
    ASSERT(plans[0].speed_hz == 32);  /* 10 Hz clamped to the 32 Hz floor */
    ASSERT(plans[1].axis == 3);
    ASSERT(plans[1].steps == 5);
    return 0;
}

static int test_plan_jog_default_q_and_clamps(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].driver_ready = true;
    facts[0].steps_per_mm_q16 = 0;

    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    uint8_t n = fly_node::plan_jog(true, 0x01, 10, 20, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps < 0);

    facts[0].steps_per_mm_q16 = 1;
    n = fly_node::plan_jog(true, 0x01, 1, 1, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps == -1);
    ASSERT(plans[0].speed_hz == 32);

    /* Up decreases position. Down increases it. A reversed motor is a
     * DIR-pin polarity, not a sign on this step count. */
    facts[0].steps_per_mm_q16 = 65536;
    n = fly_node::plan_jog(true, 0x01, 5, 10, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps == -5);
    n = fly_node::plan_jog(false, 0x01, 5, 10, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps == 5);
    return 0;
}

static int test_plan_move_to_reject(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    ASSERT(fly_node::plan_move_to(0, 0, facts, plans) == 0);
    ASSERT(fly_node::plan_move_to(0, 4001, facts, plans) == 0);
    return 0;
}

static int test_plan_move_to_ok(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].homed = true;
    facts[0].steps_per_mm_q16 = 65536;
    facts[0].current_steps = 0;
    facts[1].homed = false;  /* not homed: skipped */
    facts[1].steps_per_mm_q16 = 65536;
    /* FR-MOT-017: the mask resolves to all four axes, so every axis needs
     * a range; the range is far above the 100 mm target, so axis 0's plan
     * is the full delta. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) facts[i].span_steps = 100000;

    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n = fly_node::plan_move_to(0, 100, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].axis == 0);
    ASSERT(plans[0].steps == 100);
    ASSERT(plans[0].speed_hz == 100);
    ASSERT(plans[0].accel_hz2 == 100);
    return 0;
}

static int test_plan_move_to_skips_unhomed(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].homed = false;
    facts[0].steps_per_mm_q16 = 65536;
    facts[1].homed = true;  /* masked out */

    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    ASSERT(fly_node::plan_move_to(0x01, 50, facts, plans) == 0);
    return 0;
}

static int test_plan_move_to_default_q(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].homed = true;
    facts[0].steps_per_mm_q16 = 0;

    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n = fly_node::plan_move_to(0x01, 50, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps > 0);  // down from the top is positive
    return 0;
}

static int test_plan_home_span(void) {
    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    mc_home_t home = {};
    home.mode = MC_HOME_MODE_SPAN;

    home.axis_mask = 0x02;
    fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.kind == fly_node::HomeKind::Span);
    ASSERT(p.span_axis == 1);
    ASSERT(p.span_turns == 200);

    home.max_turns = 50;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.span_turns == 50);

    /* todo/37: a stored span may never drop the cap below the worst-case
     * unwind+wind travel (MC_HOME_MIN_TURNS). */
    home.max_turns = 5;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.span_turns == MC_HOME_MIN_TURNS);

    home.axis_mask = 0x06;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.kind == fly_node::HomeKind::Reject);

    home.axis_mask = 0;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.kind == fly_node::HomeKind::Reject);
    return 0;
}

static int test_plan_home_normal_derives(void) {
    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    micro[1] = 16;
    q16[1] = 65536;

    mc_home_t home = {};

    home.axis_mask = 0x02;
    home.max_turns = 100;
    fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.kind == fly_node::HomeKind::Normal);
    ASSERT(p.set_max_travel);
    ASSERT(p.max_travel_steps == 101 * 200 * 16);
    ASSERT(!p.set_backoff);

    // The frame's direction code is gone: every axis searches up; an
    // inverted motor is a DIR-pin polarity fact (PARAM/DIRPOL).
    home.backoff_mm = 10;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.set_backoff);
    ASSERT(p.backoff_steps == 10000);
    return 0;
}

static int test_plan_home_empty_mask(void) {
    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    mc_home_t home = {};
    home.axis_mask = 0;
    home.max_turns = 10;
    const fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.kind == fly_node::HomeKind::Normal);
    ASSERT(!p.set_max_travel);
    return 0;
}

static int test_plan_home_cap_clamp_and_zero_micro(void) {
    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    mc_home_t home = {};
    home.axis_mask = 0x01;

    micro[0] = 256;
    home.max_turns = 65535;
    fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.set_max_travel);
    ASSERT(p.max_travel_steps == 2000000000);

    micro[0] = 0;
    home.max_turns = 1;
    p = fly_node::plan_home(home, micro, q16);
    /* todo/37 floor: even a tiny stored cap is raised to MC_HOME_MIN_TURNS. */
    ASSERT(p.max_travel_steps == (MC_HOME_MIN_TURNS + 1u) * 200);
    return 0;
}

static int test_plan_home_backoff_edges(void) {
    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    mc_home_t home = {};
    home.axis_mask = 0x01;
    home.backoff_mm = 1;

    /* q16 = 1 rounds the backoff to zero steps: keep the default. */
    q16[0] = 1;
    fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(!p.set_backoff);

    /* q16 <= 0 falls back to the global default, which is large. */
    q16[0] = 0;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.set_backoff);
    ASSERT(p.backoff_steps > 0);
    return 0;
}

static int test_derive_node_state(void) {
    ASSERT(fly_node::derive_node_state(true, false, false, 0, true, false,
                                       MC_STATUS_IDLE) == MC_STATUS_HOMING);
    ASSERT(fly_node::derive_node_state(false, true, false, 0, true, false,
                                       MC_STATUS_IDLE) == MC_STATUS_HOMING);
    ASSERT(fly_node::derive_node_state(false, false, true, 0, true, false,
                                       MC_STATUS_IDLE) == MC_STATUS_FAULT);
    ASSERT(fly_node::derive_node_state(false, false, false, 1, true, false,
                                       MC_STATUS_IDLE) == MC_STATUS_FAULT);
    ASSERT(fly_node::derive_node_state(false, false, false, 0, false, false,
                                       MC_STATUS_IDLE) == MC_STATUS_WAIT_DRIVER);
    ASSERT(fly_node::derive_node_state(false, false, false, 0, true, true,
                                       MC_STATUS_IDLE) == MC_STATUS_PLAYING);
    ASSERT(fly_node::derive_node_state(false, false, false, 0, true, false,
                                       MC_STATUS_HOMING) == MC_STATUS_IDLE);
    ASSERT(fly_node::derive_node_state(false, false, false, 0, true, false,
                                       MC_STATUS_PLAYING) == MC_STATUS_IDLE);
    ASSERT(fly_node::derive_node_state(false, false, false, 0, true, false,
                                       MC_STATUS_HOLDING) == MC_STATUS_HOLDING);
    return 0;
}

/* FN20 — status/health telemetry assembly: masks, the driver-status validity
 * bit, zeroed following error / NTC fields, and the null guard. */
static int test_build_telemetry(void) {
    fly_node::StatusFacts sf;
    sf.state = MC_STATUS_PLAYING;
    sf.fault_flags = 0x21;
    sf.buffer_depth = 5;
    sf.last_seq = 0xAB;
    mc_status_t st;
    for (int i = 0; i < 4; ++i) st.following_error[i] = 99;
    ASSERT(fly_node::build_status(sf, &st) == 0);
    ASSERT(st.state == MC_STATUS_PLAYING);
    ASSERT(st.fault_flags == 0x21);
    ASSERT(st.buffer_depth == 5);
    ASSERT(st.last_seq == 0xAB);
    for (int i = 0; i < 4; ++i) ASSERT(st.following_error[i] == 0);
    ASSERT(fly_node::build_status(sf, nullptr) == -1);

    fly_node::HealthFacts hf;
    hf.mcu_temp_c = -12;
    hf.otpw_mask = 0xF3;   // high bits must be dropped
    hf.ot_mask = 0x18;
    hf.driver_status_valid = true;
    hf.diag_mask = 0x02;
    hf.diag_suspect_mask = 0x8C;  // high nibble dropped
    hf.homed_mask = 0x1F;  // high nibble dropped
    hf.seq = 7;
    mc_health_t h;
    ASSERT(fly_node::build_health(hf, &h) == 0);
    ASSERT(h.mcu_temp_c == -12);
    ASSERT(h.otpw_mask == 0x03);
    ASSERT(h.ot_mask == 0x08);
    ASSERT(h.diag_mask == 0x02);
    ASSERT(h.diag_suspect_mask == 0x0C);
    ASSERT(h.homed_mask == 0x0F);
    ASSERT(h.seq == 7);
    ASSERT(h.ntc_t0_c == 0 && h.ntc_bed_c == 0);
    ASSERT(h.valid_mask == (MC_HEALTH_VALID_MCU | MC_HEALTH_VALID_DRV_STATUS));

    hf.driver_status_valid = false;
    ASSERT(fly_node::build_health(hf, &h) == 0);
    ASSERT(h.valid_mask == MC_HEALTH_VALID_MCU);
    ASSERT(fly_node::build_health(hf, nullptr) == -1);
    return 0;
}

/* FN21 — telemetry heartbeat: assignment seeding, state-change send, 1 s
 * period, drift catch-up, null guard and board-change reseed. */
static int test_heartbeat(void) {
    fly_node::Heartbeat b;
    fly_node::heartbeat_reset(&b);
    ASSERT(b.board_id == -1 && b.next_ms == 0 && b.last_state == 0xFF);

    // Board 5 phase is 5*33 = 165. The first poll always sends.
    ASSERT(fly_node::heartbeat_status(&b, 5, MC_STATUS_IDLE, 1000));
    ASSERT(b.next_ms == 2165);
    ASSERT(!fly_node::heartbeat_status(&b, 5, MC_STATUS_IDLE, 1001));
    // A state change sends early and consumes the next periodic slot.
    ASSERT(fly_node::heartbeat_status(&b, 5, MC_STATUS_PLAYING, 1100));
    ASSERT(b.next_ms == 3165);
    ASSERT(!fly_node::heartbeat_status(&b, 5, MC_STATUS_PLAYING, 1500));
    ASSERT(!fly_node::heartbeat_status(&b, 5, MC_STATUS_PLAYING, 2165));
    // A long jump catches up to now + period.
    ASSERT(fly_node::heartbeat_status(&b, 5, MC_STATUS_PLAYING, 5000));
    ASSERT(b.next_ms == 6000);
    // A board change reseeds last_state, so the next poll sends.
    ASSERT(fly_node::heartbeat_status(&b, 0, MC_STATUS_IDLE, 9000));
    ASSERT(b.board_id == 0 && b.next_ms == 10000);
    ASSERT(!fly_node::heartbeat_status(&b, 0, MC_STATUS_IDLE, 9001));
    ASSERT(!fly_node::heartbeat_status(nullptr, 0, MC_STATUS_IDLE, 0));

    fly_node::Heartbeat h;
    fly_node::heartbeat_reset(&h);
    ASSERT(!fly_node::heartbeat_health(&h, 3, 0));
    ASSERT(h.next_ms == 599);
    ASSERT(!fly_node::heartbeat_health(&h, 3, 598));
    ASSERT(fly_node::heartbeat_health(&h, 3, 599));
    ASSERT(h.next_ms == 1599);
    ASSERT(fly_node::heartbeat_health(&h, 3, 1599));
    ASSERT(h.next_ms == 2599);
    // A board change moves to the new phase and does not send early.
    ASSERT(!fly_node::heartbeat_health(&h, 0, 5000));
    ASSERT(h.next_ms == 5500);
    ASSERT(!fly_node::heartbeat_health(&h, 0, 5499));
    ASSERT(fly_node::heartbeat_health(&h, 0, 5500));
    ASSERT(h.next_ms == 6500);
    // Catch-up branch.
    ASSERT(fly_node::heartbeat_health(&h, 0, 9000));
    ASSERT(h.next_ms == 10000);
    ASSERT(!fly_node::heartbeat_health(nullptr, 0, 0));
    fly_node::heartbeat_reset(nullptr);

    // Position heartbeat: quarter-period phase, board offset and catch-up.
    fly_node::Heartbeat p;
    fly_node::heartbeat_reset(&p);
    ASSERT(!fly_node::heartbeat_position(&p, 2, 0));
    ASSERT(p.next_ms == 250u + 2u * 33u);
    ASSERT(fly_node::heartbeat_position(&p, 2, p.next_ms));
    ASSERT(fly_node::heartbeat_position(&p, 2, p.next_ms));
    ASSERT(fly_node::heartbeat_position(&p, 2, 9000));
    ASSERT(p.next_ms == 10000);
    ASSERT(!fly_node::heartbeat_position(nullptr, 0, 0));
    return 0;
}

/* FN22 — STOP / REIDENTIFY plan: one fixed order, mask 0 resolved to all, and
 * the IDLE target state. */
static int test_plan_stop(void) {
    fly_node::StopPlan p = fly_node::plan_stop(0);
    ASSERT(p.count == 5);
    ASSERT(p.axis_mask == MC_AXIS_MASK_ALL);
    ASSERT(p.node_state == MC_STATUS_IDLE);
    ASSERT(p.actions[0] == fly_node::StopAction::CancelSpan);
    ASSERT(p.actions[1] == fly_node::StopAction::CancelHoming);
    ASSERT(p.actions[2] == fly_node::StopAction::StopPlayback);
    ASSERT(p.actions[3] == fly_node::StopAction::StopSine);
    ASSERT(p.actions[4] == fly_node::StopAction::StopAxes);

    p = fly_node::plan_stop(0x05);
    ASSERT(p.axis_mask == 0x05);
    p = fly_node::plan_stop(MC_AXIS_MASK_ALL);
    ASSERT(p.axis_mask == MC_AXIS_MASK_ALL);
    return 0;
}

static int reg_fn1 = add_test("FN1", test_classify_invalid);
static int reg_fn2 = add_test("FN2", test_classify_motion);
static int reg_fn3 = add_test("FN3", test_classify_sync);
static int reg_fn4 = add_test("FN4", test_classify_command);
static int reg_fn5 = add_test("FN5", test_classify_home_and_other);
static int reg_fn6 = add_test("FN6", test_accept_command_action);
static int reg_fn7 = add_test("FN7", test_plan_jog_defaults);
static int reg_fn8 = add_test("FN8", test_plan_jog_mask_and_ready);
static int reg_fn9 = add_test("FN9", test_plan_jog_default_q_and_clamps);
static int reg_fn10 = add_test("FN10", test_plan_move_to_reject);
static int reg_fn11 = add_test("FN11", test_plan_move_to_ok);
static int reg_fn12 = add_test("FN12", test_plan_move_to_skips_unhomed);
static int reg_fn13 = add_test("FN13", test_plan_move_to_default_q);
static int reg_fn14 = add_test("FN14", test_plan_home_span);
static int reg_fn15 = add_test("FN15", test_plan_home_normal_derives);
static int reg_fn16 = add_test("FN16", test_plan_home_empty_mask);
static int reg_fn17 = add_test("FN17", test_plan_home_cap_clamp_and_zero_micro);
static int reg_fn18 = add_test("FN18", test_plan_home_backoff_edges);
static int reg_fn19 = add_test("FN19", test_derive_node_state);
static int reg_fn20 = add_test("FN20", test_build_telemetry);
static int reg_fn21 = add_test("FN21", test_heartbeat);
static int reg_fn22 = add_test("FN22", test_plan_stop);
/* FN23 — HOME plan overrides: only the set fields change the config. */
static int test_apply_home_plan(void) {
    homing_core::Config c;
    c.use_span_cap = true;
    c.max_travel_steps = 111;
    c.backoff_steps = 222;
    c.search_down = false;

    fly_node::HomePlan p = {};
    fly_node::apply_home_plan(p, &c);
    ASSERT(c.use_span_cap && c.max_travel_steps == 111);
    ASSERT(c.backoff_steps == 222 && !c.search_down);

    p.set_max_travel = true;
    p.max_travel_steps = 5000;
    p.set_backoff = true;
    p.backoff_steps = 7;
    fly_node::apply_home_plan(p, &c);
    ASSERT(!c.use_span_cap);
    ASSERT(c.max_travel_steps == 5000);
    ASSERT(c.backoff_steps == 7);
    // The plan never touches the search direction: it is a phase fact of the
    // home configuration, not a HOME-frame override.
    ASSERT(!c.search_down);

    fly_node::apply_home_plan(p, nullptr);  // null guard
    return 0;
}
static int reg_fn23 = add_test("FN23", test_apply_home_plan);

/* FN24 — TMC idle retry gate: only when idle and the 1 s slot elapsed. */
static int test_tmc_idle_retry(void) {
    fly_node::TmcRetry r;
    ASSERT(!fly_node::tmc_idle_retry_due(&r, 500, false));
    ASSERT(r.next_ms == 0);
    ASSERT(fly_node::tmc_idle_retry_due(&r, 0, true));
    ASSERT(r.next_ms == fly_node::kTmcIdleRetryMs);
    ASSERT(!fly_node::tmc_idle_retry_due(&r, 999, true));
    ASSERT(fly_node::tmc_idle_retry_due(&r, 1000, true));
    ASSERT(r.next_ms == 2000);
    ASSERT(!fly_node::tmc_idle_retry_due(&r, 1999, true));
    ASSERT(!fly_node::tmc_idle_retry_due(nullptr, 5000, true));
    return 0;
}
static int reg_fn24 = add_test("FN24", test_tmc_idle_retry);

/* FN25 — boot policy: the CAN/TMC decisions are values, not adapter code. */
static int test_boot_policy(void) {
    ASSERT(!fly_node::tmc_boot_retry(0, fly_node::kTmcAllAxes));
    ASSERT(!fly_node::tmc_boot_retry(1, fly_node::kTmcAllAxes));
    ASSERT(fly_node::tmc_boot_retry(1, 0x03));
    ASSERT(fly_node::tmc_boot_retry(fly_node::kTmcBootRetries, 0x00));
    ASSERT(!fly_node::tmc_boot_retry((uint8_t)(fly_node::kTmcBootRetries + 1),
                                     0x00));

    ASSERT(!fly_node::can_boot_timed_out(1000, 2999));
    ASSERT(fly_node::can_boot_timed_out(1000, 3000));
    ASSERT(fly_node::can_boot_timed_out(0xFFFFF800u, 0x00000010u));
    ASSERT(!fly_node::can_boot_timed_out(1000, 2999));

    ASSERT(fly_node::boot_can_state(true) == MC_STATUS_IDLE);
    ASSERT(fly_node::boot_can_state(false) == MC_STATUS_FAULT);
    ASSERT(fly_node::boot_tmc_state(fly_node::kTmcAllAxes) == MC_STATUS_IDLE);
    ASSERT(fly_node::boot_tmc_state(0x07) == MC_STATUS_WAIT_DRIVER);

    ASSERT(fly_node::round_temp_c(24.4f) == 24);
    ASSERT(fly_node::round_temp_c(24.5f) == 25);
    ASSERT(fly_node::round_temp_c(-24.5f) == -25);
    ASSERT(fly_node::round_temp_c(-500.0f) == -128);
    ASSERT(fly_node::round_temp_c(500.0f) == 127);
    return 0;
}
static int reg_fn25 = add_test("FN25", test_boot_policy);

/* FN26 — regression: jog distance/speed must equal mm × steps_per_mm.  The
 * old inline Q16 math dropped the /1000 (µm→mm), so every jog — and the 5 mm
 * precaution margin — came out 1000× too large.  The inflated margin (127,323
 * steps ≈ 5000 mm, larger than the whole stroke) made every UP jog be
 * rejected as "already at the top stop": the "FWD does not work" bug. */
static int test_plan_jog_default_q16_mm_accuracy(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        facts[i].driver_ready = true;
        facts[i].steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;  /* 25.4648 steps/mm */
    }
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    /* 100 mm up at the default calibration: 100 × 25.4648 = 2546 steps (not
     * 2,546,000); 20 mm/s → 20 × 25.4648 = 509 Hz (not 509,295). */
    const uint8_t n = fly_node::plan_jog(true, 0x01, 100, 20, facts, plans);
    ASSERT(n == 1);
    ASSERT(plans[0].steps == -2546);
    ASSERT(plans[0].speed_hz == 509);
    return 0;
}
static int reg_fn26 = add_test("FN26", test_plan_jog_default_q16_mm_accuracy);
