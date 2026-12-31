/* test_fly_stroke.cpp — todo/40: the stroke comes from the range.
 *
 * Fly-only tier: the production node loop (fly_loop::iterate), the production
 * command planners (fly_node::plan_jog / plan_move_to), the production sine
 * module and the production motion_core clamp, over the host BSP stub.
 *
 * Three separate starts (work/40-41-orchestration.md):
 *   FS1 unhomed       — no zero and no range; homing still searches, animation
 *                       and a multi-motor command issue no steps, a single-motor
 *                       jog runs as requested.
 *   FS2 zero, no range — a single home set the zero; the range is still
 *                       unknown. A single-motor jog or move-to runs as
 *                       requested; a multi-motor command is refused; sine is
 *                       refused.
 *   FS3 range defined — the test sets the zero and the measured range
 *                       directly (no home replay). A single-motor target past
 *                       the stroke is held at the stroke (no fault); the
 *                       streamed band holds instead of faulting; an animation
 *                       with a known range plays.
 *   FS4 round trip    — the node's own double-home span is the round trip.
 *                       The node loop must read it as the one-way stroke:
 *                       the down clamp and the band hold the stroke, and
 *                       the pushed l_axis wins over the node's rounded
 *                       measurement.
 *
 * These cases fail on the tree that plays the 2000 mm authoring scale as a
 * stroke and that faults a target past the span instead of holding it.
 */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "fly_node.h"
#include "homing.h"
#include "motion_core.h"
#include "playback.h"
#include "playback_bsp_pc.h"
#include "show_core/show_core.h"
#include "sine.h"
#include "sine_bsp_pc.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "span_world.h"
#include "test_list.h"

namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;
fly_loop::AppState s_state;

/* ---- the wire: a small ordered queue of raw CAN frames ---------------- */

constexpr uint32_t kMaxFrames = 64;
fly_loop::RawFrame s_frames[kMaxFrames];
uint32_t s_frame_count = 0;
uint32_t s_frame_at = 0;

void queue_frame(uint16_t id, const uint8_t data[8]) {
    if (s_frame_count >= kMaxFrames) return;
    fly_loop::RawFrame& f = s_frames[s_frame_count++];
    f.id = id;
    f.dlc = 8;
    for (int i = 0; i < 8; ++i) f.data[i] = data[i];
}

/* ---- the node's Runtime: fakes at the hardware boundary --------------- */

int s_board_id = 0;
bool s_owns_field = true;
int32_t s_axis_current[4];
uint8_t s_diag_mask = 0;
uint8_t s_diag_level = 0;

/* Configurable geometry: l_axis_0p1mm > 0 is the stored range the panel
 * pushes; zero geometry means "no range stored". */
bool s_geometry_valid = false;
uint16_t s_l_axis_0p1mm[4] = {};

void service_can(void*) {}
bool next_frame(void*, fly_loop::RawFrame* out) {
    if (s_frame_at >= s_frame_count) return false;
    *out = s_frames[s_frame_at++];
    return true;
}
int board_id(void*) { return s_board_id; }
bool take_reidentify(void*) { return false; }
bool owns_motion_field(void*, int field) {
    return s_owns_field && field >= 0 && field < 4;
}
bool send_can(void*, int, const uint8_t*, uint8_t) { return true; }
const mc_geometry_t* geometry(void*) {
    static mc_geometry_t g = {};
    if (!s_geometry_valid) {
        g = {};  /* all zero: no range stored; the static must not keep a
                  * previous scenario's geometry */
        return &g;
    }
    g.top_margin_0p1mm = 100;
    g.bottom_margin_0p1mm = 200;
    g.l_min_0p1mm = 20000;
    for (int i = 0; i < 4; ++i) g.l_axis_0p1mm[i] = s_l_axis_0p1mm[i];
    return &g;
}
void poll_console(void*) {}
bool take_reinit(void*) { return false; }
void axis_input(void*, uint8_t axis, fly_loop::AxisInput* out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    out->current_steps = s_axis_current[axis];
}
uint8_t take_diag(void*) { return s_diag_mask; }
uint8_t diag_level(void*) { return s_diag_level; }
uint8_t supply_lost(void*) { return 0; }
void tmc_poll(void*, uint32_t) {}
uint8_t tmc_begin(void*) { return fly_loop::kTmcAll; }
int mcu_temp(void*) { return 25; }
void log_line(void*, const char*) {}
bool console_stats(void*) { return false; }
uint8_t thermal_sample(void*, uint8_t, uint8_t* ot, uint8_t* otpw,
                       uint8_t* fault) {
    *ot = 0;
    *otpw = 0;
    *fault = 0;
    return 0;
}
void status_poll(void*, uint8_t) {}
void set_motion_lock(void*, bool) {}

const fly_loop::Runtime kRuntime = {
    nullptr,        service_can,     next_frame,     board_id,
    send_can,       geometry,        take_reidentify, owns_motion_field,
    axis_input,     poll_console,    take_reinit,    take_diag,
    supply_lost,    tmc_poll,        tmc_begin,      mcu_temp,
    log_line,       console_stats,   diag_level,     thermal_sample,
    status_poll,    set_motion_lock,
};

/* ---- frame builders ---------------------------------------------------- */

void push_sync(int64_t t_us, uint16_t dt_us, uint8_t n, uint8_t seq) {
    mc_sync_t sync = {};
    sync.t_us_low = (uint32_t)t_us;
    sync.dt_us = dt_us;
    sync.n = n;
    sync.seq = seq;
    uint8_t data[8];
    mc_pack_sync(&sync, data);
    queue_frame((uint16_t)mc_id_make(0, MC_TYPE_SYNC), data);
}

void push_motion(int position, uint8_t tag, const mc_segment_t* seg) {
    uint8_t data[8];
    mc_pack_frame(0, seg, data);
    queue_frame((uint16_t)mc_id_motion(mc_position_field(position), tag),
                data);
}

void push_command(uint8_t action, uint8_t axis_mask, uint16_t distance_mm,
                  uint16_t speed_mm_s, uint8_t seq) {
    mc_command_t c = {};
    c.action = action;
    c.axis_mask = axis_mask;
    c.distance_mm = distance_mm;
    c.speed_mm_s = speed_mm_s;
    c.seq = seq;
    uint8_t data[8];
    mc_pack_command(&c, data);
    queue_frame((uint16_t)mc_id_make(s_board_id, MC_TYPE_COMMAND), data);
}

void push_home(uint8_t axis_mask) {
    mc_home_t h = {};
    h.axis_mask = axis_mask;
    h.mode = MC_HOME_MODE_NORMAL;
    h.max_turns = 100;
    h.backoff_mm = 10;
    uint8_t data[8];
    mc_pack_home_ex(&h, data);
    queue_frame((uint16_t)mc_id_make(s_board_id, MC_TYPE_HOME), data);
}

void set_posmap_all() {
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);
}

void run_ms(int ticks, int step_ms) {
    for (int i = 0; i < ticks; ++i) {
        stub::advance_ms((uint32_t)step_ms);
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
    }
}

void reset_all(uint32_t now_ms) {
    stub::reset();
    stub::set_now_ms(now_ms);
    playback_fake::reset();
    sine_fake::reset();
    span_fake::reset();
    playback::begin();
    sine::stop();
    span_measure::cancel();
    homing::init(s_ctrl, homing::Config{}, s_trace);
    /* motion_core keeps span/floor across mc_core_reset(); clear them
     * explicitly or a previous scenario's geometry leaks into this one. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_set_axis_span_um(i, 0);
        mc_set_axis_floor_um(i, 0);
        mc_set_axis_steps_per_mm_q16(i, MC_STEPS_PER_MM_Q16);
    }
    mc_core_reset();
    s_frame_count = 0;
    s_frame_at = 0;
    s_board_id = 0;
    s_owns_field = true;
    s_diag_mask = 0;
    s_diag_level = 0;
    s_geometry_valid = false;
    for (int i = 0; i < 4; ++i) {
        s_l_axis_0p1mm[i] = 0;
        s_axis_current[i] = 0;
    }
    s_state = fly_loop::AppState{};
    s_state.tmc_ready = fly_loop::kTmcAll;
    set_posmap_all();
}

/* A join-compatible ramp: one window of d_code per step, v0 matching the advance. */
mc_segment_t seg_ramp(int32_t p0_um, int32_t d_code, int64_t tseg_us) {
    mc_segment_t s = {};
    s.p0 = mc_um_to_code(p0_um);
    const int32_t d_um = mc_code_to_um((uint16_t)d_code);
    s.v0 = mc_speed_encode((int32_t)((int64_t)d_um * 1000000 / tseg_us));
    s.a0 = 0;
    s.j = 0;
    return s;
}

/* ------------------------------------------------------------------ */
/* FS1 — unhomed start: homing searches; animation and a multi-motor
 *       command issue no steps; a single-motor jog runs as requested. */
/* ------------------------------------------------------------------ */

static int test_fs1_unhomed(void) {
    reset_all(1000);
    /* Boot window so the effect list arms, exactly as on the board. */
    run_ms(120, 5);

    /* A show arrives: one sync plus one motion frame per axis. The node has
     * no zero and no range: the run must issue no steps. */
    const int64_t t0 = 10000000;
    push_sync(t0, 1000, 30, 1);
    mc_segment_t seg = seg_ramp(500000, 100, 30000);
    for (int pos = 0; pos < 4; ++pos) push_motion(pos, 1, &seg);
    playback_fake::now_us = t0 - SHOW_SYNC_LEAD_US;
    for (int64_t t = t0 - SHOW_SYNC_LEAD_US; t <= t0 + 200000; t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
    }
    ASSERT(playback_fake::timed_calls == 0);
    ASSERT(!playback::active());
    ASSERT(playback::fault_flags() == 0);

    /* A multi-motor jog command issues no steps. */
    const int32_t starts_before = stub::stepper_start_calls(0) +
                                  stub::stepper_start_calls(1) +
                                  stub::stepper_start_calls(2) +
                                  stub::stepper_start_calls(3);
    push_command(MC_CMD_UP, MC_AXIS_MASK_ALL, 10, 20, 2);
    run_ms(4, 5);
    ASSERT(stub::stepper_start_calls(0) + stub::stepper_start_calls(1) +
               stub::stepper_start_calls(2) + stub::stepper_start_calls(3) ==
           starts_before);

    /* A multi-motor move-to issues no steps. */
    push_command(MC_CMD_MOVE_TO, MC_AXIS_MASK_ALL, 500, 0, 3);
    run_ms(4, 5);
    ASSERT(stub::stepper_start_calls(0) + stub::stepper_start_calls(1) +
               stub::stepper_start_calls(2) + stub::stepper_start_calls(3) ==
           starts_before);

    /* The one exception: a single-motor jog runs as requested. */
    push_command(MC_CMD_UP, 0x01, 10, 20, 4);
    run_ms(4, 5);
    ASSERT(stub::stepper_start_calls(0) >= 1);

    /* Homing still searches: the HOME frame starts the search and drives
     * the axis. StallGuard is a synthetic trace here (work order: a recorded
     * trace or synthetic data); a free band keeps the search running. The
     * jog above counts as a finished move, so the axis is at standstill. */
    stub::set_stopped(0, true);
    stub::set_sg(0, 400);  /* above any plausible 2*SGTHRS trip level */
    push_home(0x01);
    run_ms(4, 5);
    ASSERT(homing::busy(s_ctrl));
    ASSERT(stub::stepper_start_calls(0) >= 2);
    return 0;
}

/* ------------------------------------------------------------------ */
/* FS2 — zero set, range unknown (single home, no double home). The
 *       single-motor exception runs as requested; multi-motor and sine
 *       are refused. Planner level, the production fly_node planners.   */
/* ------------------------------------------------------------------ */

static fly_node::AxisFacts make_facts(int span_steps, bool homed) {
    fly_node::AxisFacts f = {};
    f.driver_ready = true;
    f.homed = homed;
    f.steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    f.current_steps = 0;
    f.span_steps = span_steps;
    return f;
}

static int test_fs2_zero_without_range(void) {
    const fly_node::AxisFacts no_range = make_facts(0, true);
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0] = make_facts(100000, true);  /* one axis has a range */
    facts[1] = no_range;
    facts[2] = no_range;
    facts[3] = no_range;

    /* A multi-motor jog where any masked motor has no range is refused. */
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    ASSERT(fly_node::plan_jog(true, 0x03, 10, 20, facts, plans) == 0);
    ASSERT(fly_node::plan_jog(true, MC_AXIS_MASK_ALL, 10, 20, facts, plans) ==
           0);

    /* A multi-motor move-to is refused the same way. */
    ASSERT(fly_node::plan_move_to(0x03, 500, facts, plans) == 0);
    ASSERT(fly_node::plan_move_to(MC_AXIS_MASK_ALL, 500, facts, plans) == 0);

    /* The exception: a single-motor jog with no range runs as requested —
     * the full distance, nothing held back (the existing unclamped path).
     * Down: the axis sits at the top stop and the endstop-margin logic of
     * the existing planner does not plan an up-jog from there. */
    ASSERT(fly_node::plan_jog(false, 0x02, 10, 20, facts, plans) == 1);
    ASSERT(plans[0].axis == 1);
    ASSERT(plans[0].steps ==
           mc_um_to_steps_q16(10000, MC_STEPS_PER_MM_Q16));

    /* A single-motor move-to with no range runs as requested: the plan is
     * the full delta to the target, nothing held back. */
    const int32_t want = mc_move_to_delta_steps(0, 1900000,
                                                MC_STEPS_PER_MM_Q16);
    ASSERT(fly_node::plan_move_to(0x02, 1900, facts, plans) == 1);
    ASSERT(plans[0].axis == 1);
    ASSERT(plans[0].steps == want);

    /* Sine is refused when the motor has no stored range: it moves one
     * motor, but it is not the manual exception. */
    reset_all(1000);
    sine_fake::span = 0;
    ASSERT(!sine::start(0, 100, 1000, 126, 1));
    ASSERT(!sine::active());
    ASSERT(sine_fake::chunks == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/* FS3 — range defined: the test sets the zero and the measured range
 *       directly (no home replay). A single-motor target past the stroke
 *       is held at the stroke; the streamed band holds instead of
 *       faulting; an animation with a known range plays.               */
/* ------------------------------------------------------------------ */

static int test_fs3_range_defined(void) {
    /* The bench stroke: ~1.45 m, in steps at the bench calibration. */
    const int32_t q = MC_STEPS_PER_MM_Q16;
    const int32_t span_um = 1450000;
    const int32_t span_steps = (int32_t)mc_um_to_steps_q16(span_um, q);
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        facts[i] = make_facts(span_steps, true);

    fly_node::AxisPlan plans[MC_AXIS_COUNT];

    /* A single-motor target inside the stroke runs. */
    const int32_t want_in =
        mc_move_to_delta_steps(0, 500000, q);
    ASSERT(fly_node::plan_move_to(0x01, 500, facts, plans) == 1);
    ASSERT(plans[0].steps == want_in);

    /* A single-motor target past the stroke is held at the stroke: the plan
     * stops at the range, it does not fault and it does not run past. */
    const int32_t want_hold =
        mc_move_to_delta_steps(0, span_um, q);
    const int32_t want_past =
        mc_move_to_delta_steps(0, 1900000, q);
    ASSERT(want_hold != want_past);  /* not vacuous */
    ASSERT(fly_node::plan_move_to(0x01, 1900, facts, plans) == 1);
    ASSERT(plans[0].steps == want_hold);

    /* A multi-motor move-to with every range known runs, each axis held
     * inside its own stroke. */
    ASSERT(fly_node::plan_move_to(MC_AXIS_MASK_ALL, 1900, facts, plans) == 4);
    for (int i = 0; i < 4; ++i) ASSERT(plans[i].steps == want_hold);

    /* The streamed band holds at the range instead of faulting: a segment
     * that climbs past the stored span keeps the axis at the span, the
     * chunk path stays healthy and MC_FAULT_RANGE is not raised. */
    mc_core_reset();
    ASSERT(mc_set_axis_span_um(0, span_um) == 0);
    ASSERT(mc_axis_seed(0, 0) == 0);
    const int64_t t0 = 1000000;
    const int64_t tseg = 20000000;  /* 20 s */
    /* 0 -> 2000 mm at 100 mm/s: from t = 14.5 s the animation sits past
     * the stored stroke. Chunks are issued continuously so every delta is
     * a 2 ms slice, the way the playback path emits them. */
    mc_segment_t climb = {};
    climb.p0 = 0;
    climb.v0 = mc_speed_encode(100000);
    ASSERT(mc_trajectory_push(0, 0, t0, tseg, &climb) == 0);
    int16_t steps[4];
    uint16_t ticks;
    int32_t cum = 0;
    bool past_span = false;
    for (int64_t t = t0; t <= t0 + 16000000; t += 2000) {
        ASSERT(mc_step_chunk(steps, &ticks, t, 2000) == 0);
        ASSERT((mc_axis_fault_flags(0) & MC_FAULT_RANGE) == 0);
        cum += steps[0];
        if (mc_eval(0, t) > span_um) past_span = true;
    }
    ASSERT(past_span);  /* not vacuous: the animation really went past */
    const int32_t span_steps_now =
        (int32_t)mc_um_to_steps_q16(span_um, MC_STEPS_PER_MM_Q16);
    ASSERT(cum <= span_steps_now);
    ASSERT(cum > span_steps_now - 256);  /* held at the stroke, not short */
    /* The floor holds the same way: the band's lower edge keeps the axis
     * instead of faulting. */
    mc_core_reset();
    ASSERT(mc_set_axis_span_um(0, 0) == 0);
    ASSERT(mc_set_axis_floor_um(0, 500000) == 0);
    ASSERT(mc_axis_seed(0, 500000) == 0);
    /* A 4 s window: at 100 mm/s the climb stays on the wire scale
     * (500 mm -> 100 mm) while dipping below the 500 mm floor. */
    const int64_t tseg_rise = 4000000;
    mc_segment_t rise = {};
    rise.p0 = mc_um_to_code(500000);
    rise.v0 = mc_speed_encode(-100000);  /* convention-up: below the floor */
    ASSERT(mc_trajectory_push(0, 0, t0, tseg_rise, &rise) == 0);
    for (int64_t t = t0; t <= t0 + 4000000; t += 2000) {
        ASSERT(mc_step_chunk(steps, &ticks, t, 2000) == 0);
        ASSERT((mc_axis_fault_flags(0) & MC_FAULT_RANGE) == 0);
    }
    /* mc_eval below the floor: the commanded position never went there. */
    ASSERT(mc_eval(0, t0 + 4000000) < 500000);
    /* Restore the defaults so later suites see the unchanged convention. */
    mc_core_reset();
    ASSERT(mc_set_axis_floor_um(0, 0) == 0);
    ASSERT(mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16) == 0);

    /* An animation with a known range plays: the stored geometry pushes the
     * span, the stream stays inside it and the chunks flow. */
    reset_all(1000);
    s_geometry_valid = true;
    for (int i = 0; i < 4; ++i) s_l_axis_0p1mm[i] = 14500;  /* 1450 mm */
    run_ms(120, 5);
    const int64_t t1 = 20000000;
    push_sync(t1, 1000, 30, 1);
    mc_segment_t fit = seg_ramp(500000, 100, 30000);  /* 500 mm, inside */
    for (int pos = 0; pos < 4; ++pos) push_motion(pos, 1, &fit);
    for (int64_t t = t1 - SHOW_SYNC_LEAD_US; t <= t1 + 200000; t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
    }
    ASSERT(playback_fake::timed_calls > 0);
    ASSERT(playback::fault_flags() == 0);
    return 0;
}

static int reg_fs1 =
    add_test("FS1 unhomed: animation and multi-motor refused, homing runs",
             test_fs1_unhomed);
static int reg_fs2 = add_test(
    "FS2 zero without range: single-motor exception, multi-motor and sine "
    "refused",
    test_fs2_zero_without_range);
static int reg_fs3 = add_test(
    "FS3 range defined: single-motor held at the stroke, band holds, "
    "animation plays",
    test_fs3_range_defined);

/* ------------------------------------------------------------------ */
/* FS4 — the node's own double-home span is the round trip:              */
/* top -> bottom turnaround -> top. axisFacts must read it as the         */
/* one-way stroke — halving the node's measurement, preferring the        */
/* panel's pushed one-way l_axis — before the planners and the band use  */
/* it. The doubled value commanded a long DOWN jog past the bottom        */
/* turnaround and the next UP slammed the top endstop (bench 2026-12-30,  */
/* AX0: 25.28 turns stored as 26, a 2000 mm down-jog against a 12.64-turn */
/* one-way stroke).                                                        */
/* ------------------------------------------------------------------ */

/* Run one in-session double home over the simulated world, exactly the
 * sequence HOME x2 runs: the stored span is the full excursion N (the round
 * trip), and the axis ends homed at the top. Returns the stored turns. */
static uint16_t run_in_session_double_home() {
    span_measure::cancel();  // clean slate if a previous case failed midway
    span_fake::world_mode = true;
    span_world::Config cfg;
    cfg.stroke = 80000;     // top-to-top travel, motor steps
    cfg.start_pos = 40000;  // the bottom turnaround
    span_world::reset(cfg);
    const bool started = span_measure::start(0, 80);
    const uint32_t limit_ms = 900000;  // generous: homes dwell and crawl
    while (started && span_measure::busy() && span_world::now_ms() < limit_ms) {
        span_world::tick(5);
        homing::poll(span_world::ctrl(), span_world::ops(),
                     span_world::now_ms());
        span_measure::poll();
    }
    const bool done = started && !span_measure::busy();
    span_measure::cancel();
    span_fake::world_mode = false;
    ASSERT(done);
    ASSERT(homing::homedMask(span_world::ctrl()) & 0x01);
    const uint16_t turns = homing::spanTurns(span_world::ctrl(), 0);
    ASSERT(turns > 0);
    return turns;
}

static int test_fs4_span_is_one_way(void) {
    const int32_t q = MC_STEPS_PER_MM_Q16;
    const int32_t margin = (int32_t)mc_um_to_steps_q16(5000, q);  // 5 mm

    /* (a) A real in-session double home: the measurement is the round trip,
     * the node loop must read it as one-way. */
    const uint16_t turns = run_in_session_double_home();
    const uint32_t micro = span_world::ctrl().defaults.microsteps;
    const int32_t one_way = (int32_t)((uint64_t)turns * 100u * micro);
    ASSERT(one_way > 0);

    reset_all(1000);
    fly_loop::AppState st;
    st.tmc_ready = fly_loop::kTmcAll;
    /* The 2000 mm authoring scale as a DOWN jog: past the one-way stroke,
     * inside the doubled one. The clamp must hold it at the stroke. */
    push_command(MC_CMD_DOWN, 0x01, 2000, 20, 1);
    fly_loop::iterate(stub::ops(), kRuntime, span_world::ctrl(), st);

    /* The playable band is the one-way stroke, not the round trip. */
    const int32_t want_um = (int32_t)(
        ((int64_t)one_way * 65536LL * 1000LL + q / 2) / q);
    ASSERT(mc_axis_span_um(0) == want_um);

    /* The down clamp holds the stroke: the 5 mm margin short of the bottom. */
    ASSERT(stub::last_start_steps(0) == one_way - margin);

    /* (b) The bench value with pushed geometry: the panel's one-way l_axis
     * wins over the node's rounded round-trip measurement. AX0 stored 26
     * turns (25.28 rounded up); the panel pushes the accurate one-way. */
    reset_all(2000);
    ASSERT(homing::setSpanTurns(s_ctrl, 0, 26));
    s_ctrl.homed_mask = 0x01;  // the homing accept sets this
    s_geometry_valid = true;
    s_l_axis_0p1mm[0] = 1264;  // 126.4 mm one-way
    const int32_t span_steps = (int32_t)mc_um_to_steps_q16(126400, q);
    ASSERT(span_steps > margin);

    push_command(MC_CMD_DOWN, 0x01, 2000, 20, 2);
    run_ms(2, 5);
    /* The band is the pushed l_axis (unchanged behaviour, pinned here). */
    ASSERT(mc_axis_span_um(0) == 126400);
    ASSERT(stub::last_start_steps(0) == span_steps - margin);

    /* A move-to past the stroke is held at the same one-way range. */
    push_command(MC_CMD_MOVE_TO, 0x01, 2000, 0, 3);
    run_ms(2, 5);
    ASSERT(stub::last_start_steps(0) == span_steps);
    return 0;
}

static int reg_fs4 = add_test(
    "FS4 round trip: node span read one-way, clamp holds, l_axis wins",
    test_fs4_span_is_one_way);

}  // namespace