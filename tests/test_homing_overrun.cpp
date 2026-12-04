/* test_homing_overrun.cpp — plausible causes of a search that runs past the
 * stop. Each test is one falsifiable theory for "DIAG fired / did not fire but
 * the axis never stopped". They exercise the pure sequencer and the BSP DIAG
 * contract; the hw wiring only dispatches the returned effects.
 *
 * The BSP contract (lib/fly_bsp/include/fly_bsp.h) is a rising-edge latch plus
 * the live pin level, so a consumed edge that is not a fresh rising edge is
 * gone. Every theory below therefore checks that an observed DIAG is stored
 * and reaches homing_core::evaluate, not just polled and dropped.
 */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "homing_core.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "test_list.h"

using homing_core::Action;
using homing_core::Phase;
using homing_core::PhaseConfig;
using homing_core::PhaseInput;
using homing_core::PhaseResult;
using homing_core::PhaseState;
using homing_core::StepStop;

namespace {

PhaseConfig cfg() {
    PhaseConfig c;
    c.up_sign = 1;
    c.speed_hz = 2000;
    c.accel_hz2 = 2000;
    c.microsteps = 16;
    c.max_travel_steps = 128000;
    c.timeout_ms = 90000;
    c.settle_ms = 0;
    c.step_ma = 25;
    c.run_ma = 300;
    c.pre_down_steps = 0;
    c.backoff_steps = 500;
    c.settle_steps = 0;
    c.use_span_cap = false;
    c.span_turns = 0;
    c.sgthrs = 90;
    return c;
}

homing_core::Params params() {
    homing_core::Params p;
    p.max_travel_steps = 128000;
    p.timeout_ms = 90000;
    p.accel_blank_ms = 0;
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1200;
    return p;
}

}  // namespace

/* T1 — the adaptive SGTHRS write clears the DIAG latch.
 *
 * serviceSearchSg() runs *before* the poll's diag_take(), and write_sgthrs()
 * used to call bsp.diag_clear() after the verified write. A stop edge latched
 * in the 20 ms before that write is therefore dropped without ever reaching
 * evaluate. With a level-held StallGuard output there is no new rising edge,
 * so the search never accepts and runs to the span cap. */
static int test_ovr1_sgthrs_write_keeps_diag(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    uint8_t written = 90;

    stub::diag_edge(0);
    ASSERT(stub::diag_latch(0));

    /* free mean 220 -> candidate 55; more than the deadband, so it writes. */
    ASSERT(homing_core::write_sgthrs(ops, 0, 220, &written));
    ASSERT(written == 55);
    ASSERT(stub::set_stall_guard_calls() == 1);

    /* The pending stop edge must survive the threshold change so the poll's
       following diag_take() can evaluate it. */
    ASSERT(stub::diag_latch(0));
    return 0;
}

/* OVR1b — on the poll path, a pre-window edge does not accept.
 *
 * The pre-window edge is cleared by the phase step that decides the window;
 * evaluate never sees it, so the search cannot accept on a ramp spike. */
static int test_ovr1b_pre_window_edge_does_not_accept(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    PhaseState st;
    homing_core::startPhase(&st, cfg(), 0, 300);

    stub::diag_edge(0);   /* pre-window edge */
    bool accepted = false;
    for (uint32_t t = 0; t < 4000u && !accepted; t += 5u) {
        PhaseInput in;
        in.now_ms = t;
        in.stepper_stopped = false;
        in.diag = ops.diag_pending(ops.ctx, 0);
        in.stepper_position = 0;
        in.ops = &ops;
        in.axis = 0;
        const PhaseResult r = homing_core::stepPhase(&st, in);
        if (r.accepted) {
            accepted = true;
        }
        if (st.phase == Phase::Fault || st.phase == Phase::FaultWait) {
            break;
        }
    }
    ASSERT(!accepted);
    return 0;
}

/* T2 — accept must leave Search while the stepper is still moving.
 *
 * The timer-driven finite move is still running when DIAG is sampled. If the
 * poll could not leave Search until the axis reported stopped, the stop could
 * never be requested (the axis only stops after the abort we are waiting to
 * emit). The accepting poll must request abort + zero immediately. */
static int test_ovr2_accept_exits_while_busy(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    PhaseState st;
    homing_core::startPhase(&st, cfg(), 0, 300);
    ASSERT(st.phase == Phase::Search);

    bool accepted = false;
    for (uint32_t t = 0; t < 4000u && !accepted; t += 5u) {
        if (t == 1500u) {
            stub::diag_edge(0);   /* a real stop edge past the 1020 ms blank */
        }
        PhaseInput in;
        in.now_ms = t;
        in.stepper_stopped = false;   /* the axis is still moving */
        in.diag = ops.diag_pending(ops.ctx, 0);
        in.stepper_position = 1234;
        in.ops = &ops;
        in.axis = 0;
        const PhaseResult r = homing_core::stepPhase(&st, in);
        if (r.accepted) {
            accepted = true;
            ASSERT(st.phase == Phase::StopWait);
            ASSERT(r.fx.stop == StepStop::Abort);   /* no deceleration */
            ASSERT(r.fx.set_position && r.fx.position == 0);
            ASSERT(!r.fx.start);
            return 0;
        }
        if (st.phase == Phase::Fault || st.phase == Phase::FaultWait) {
            break;
        }
    }
    ASSERT(accepted);
    return 0;
}

/* T3 — an edge that arrives during a stop_on_diag SG read is reported and
 * also stays latched. The bit-bang arms the edge; the wire engine aborts the
 * transfer. If the abort path acknowledged the GPIO edge without setting the
 * tmc2209 event, the take would return false and the stop would be missed. */
static int test_ovr3_diag_during_sg_read_is_latched(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();

    stub::arm_diag_during_sg_read(0);
    uint16_t sg = 0;
    ASSERT(ops.sg_read(ops.ctx, 0, true, &sg) == fly_bsp::SgRead::DiagAbort);
    ASSERT(stub::diag_latch(0));
    ASSERT(homing_core::diagForEval(false, true));
    return 0;
}

/* T4 — a cap at or below decel_zone + settle has no usable DIAG window.
 *
 * Previously such a DIAG was silently ignored and the move ran to the cap.
 * A real stop signal must instead end the run bounded (FaultTravel), and a
 * run with no DIAG is still bounded by the cap. */
static int test_ovr4_cap_below_window_faults(void) {
    homing_core::Params p = params();
    p.max_travel_steps = 1500;    /* decel_zone 2000 => empty window */
    p.decel_zone_steps = 2000;
    homing_core::State s;
    homing_core::reset(&s, 0);

    /* Near-side conditions hold; the window is empty, so a DIAG faults. */
    ASSERT(homing_core::evaluate(p, &s, 1, 1, 100, true, 300, 300) ==
           Action::FaultTravel);

    /* No DIAG: still bounded by the cap as before. */
    homing_core::reset(&s, 0);
    ASSERT(homing_core::evaluate(p, &s, 1, 1, 100, false, 300, 300) ==
           Action::Continue);
    ASSERT(homing_core::evaluate(p, &s, 2, 2, 1500, false, 300, 300) ==
           Action::FaultTravel);
    return 0;
}

/* T7 — the 20 ms sample policy is wrap-safe and samples once per due window.
 * Moving this decision into homing_core makes "the branch never runs" (sg
 * dashed, sg_fail 0) testable instead of hiding in the hw loop. */
static int test_ovr7_sample_cadence(void) {
    using homing_core::sg_sample_due;
    ASSERT(homing_core::kSgSampleMs == 20);
    ASSERT(!sg_sample_due(1000, 1000));
    ASSERT(!sg_sample_due(1019, 1000));
    ASSERT(sg_sample_due(1020, 1000));
    ASSERT(sg_sample_due(1200, 1000));
    /* millis wrap: 0xFFFFFFF0 -> 3 is 19, -> 5 is 21. */
    ASSERT(!sg_sample_due(3u, 0xFFFFFFF0u));
    ASSERT(sg_sample_due(5u, 0xFFFFFFF0u));
    return 0;
}

/* T5 — the SGTHRS value is sane: never zero, and 2*SGTHRS sits below the free
 * mean it was derived from (DIAG: SG_RESULT <= 2*SGTHRS). A threshold at or
 * above the free mean would assert on every read; zero would never assert. */
static int test_ovr5_threshold_bounds(void) {
    ASSERT(homing_core::adaptive_sgthrs_free_mean(0) == 0);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(3) == 0);
    const uint16_t free_mean = 400;
    const uint8_t thr = homing_core::adaptive_sgthrs_free_mean(free_mean);
    ASSERT(thr > 0);
    ASSERT((uint32_t)(2u * thr) < free_mean);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(1023) == 255);
    return 0;
}

/* OVR8 — the one-shot window clear is owned by the phase step that decides
 * the window (homing_core::stepPhase). The production function under test is
 * the one homing::poll calls; the test never calls diag_clear itself.
 *
 * Case A: an edge latched BEFORE the detection window opens (the ramp spike /
 * sg=0 glitch) is discarded by the core's clear, and must not accept.
 * Case B: an edge after the window stays pending through an SGTHRS write and
 * is accepted once.
 */
static int test_ovr8_window_clear(void) {
    /* Case A: pre-window edge is discarded. */
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    PhaseState st;
    homing_core::startPhase(&st, cfg(), 0, 300);
    bool accepted = false;
    for (uint32_t t = 0; t < 4000u && !accepted; t += 5u) {
        if (t == 200u) {
            stub::diag_edge(0);   /* pre-window edge */
        }
        PhaseInput in;
        in.now_ms = t;
        in.stepper_stopped = false;
        in.diag = ops.diag_pending(ops.ctx, 0);
        in.stepper_position = 0;
        in.ops = &ops;
        in.axis = 0;
        const PhaseResult r = homing_core::stepPhase(&st, in);
        if (r.accepted) {
            accepted = true;
        }
        if (st.phase == Phase::Fault || st.phase == Phase::FaultWait) {
            break;
        }
    }
    ASSERT(!accepted);

    /* Case B: an edge after the window stays pending through an SGTHRS write
       and accepts once. */
    stub::reset();
    PhaseState st2;
    homing_core::startPhase(&st2, cfg(), 0, 300);
    accepted = false;
    uint8_t written = 90;
    for (uint32_t t = 0; t < 4000u && !accepted; t += 5u) {
        if (t == 1500u) {
            stub::diag_edge(0);   /* in-window edge */
            /* The SGTHRS write path must leave the latch for the poll. */
            ASSERT(homing_core::write_sgthrs(ops, 0, 220, &written));
            ASSERT(stub::diag_latch(0));
        }
        PhaseInput in;
        in.now_ms = t;
        in.stepper_stopped = false;
        in.diag = ops.diag_pending(ops.ctx, 0);
        in.stepper_position = 0;
        in.ops = &ops;
        in.axis = 0;
        const PhaseResult r = homing_core::stepPhase(&st2, in);
        if (r.accepted) {
            accepted = true;
        }
        if (st2.phase == Phase::Fault || st2.phase == Phase::FaultWait) {
            break;
        }
    }
    ASSERT(accepted);
    return 0;
}


static int reg_ovr1 = add_test("OVR1 sgthrs keeps DIAG", test_ovr1_sgthrs_write_keeps_diag);
static int reg_ovr1b = add_test("OVR1b pre-window edge does not accept", test_ovr1b_pre_window_edge_does_not_accept);
static int reg_ovr2 = add_test("OVR2 accept while busy", test_ovr2_accept_exits_while_busy);
static int reg_ovr3 = add_test("OVR3 DIAG during SG read", test_ovr3_diag_during_sg_read_is_latched);
static int reg_ovr4 = add_test("OVR4 cap below window", test_ovr4_cap_below_window_faults);
static int reg_ovr5 = add_test("OVR5 threshold bounds", test_ovr5_threshold_bounds);
static int reg_ovr7 = add_test("OVR7 sample cadence", test_ovr7_sample_cadence);
static int reg_ovr8 = add_test("OVR8 window clears pre-window edge", test_ovr8_window_clear);

/* Two band-calibrated home runs through homing_core's real phase machine:
 * a span's final phase and a plain CAN home with the same geometry. Both
 * start PreDown with pre_down_steps > 0 and the pre-down not along the
 * search; the test drives startPhase/stepPhase through PreDown -> Measure ->
 * Retract -> Search and accepts at the DIAG edge, never planting a single
 * PhaseInput and stopping mid-machine. */
static bool drive_band_calibrated_home(homing_core::PhaseState* st,
                                       const homing_core::PhaseConfig& c,
                                       uint32_t t0,
                                       homing_core::PhaseResult* accept) {
    homing_core::PhaseResult r =
        homing_core::startPhase(st, c, t0, 300, nullptr, 0);
    if (r.phase != Phase::PreDown || st->phase != Phase::PreDown ||
        !r.fx.start) {
        return false;
    }

    PhaseInput in;
    in.now_ms = t0 + 1000;  /* pre-down done */
    in.stepper_stopped = true;
    r = homing_core::stepPhase(st, in);
    if (r.phase != Phase::Measure || st->phase != Phase::Measure) {
        return false;
    }

    in.now_ms = t0 + 2000;  /* Measure done, free SG in range */
    in.stepper_stopped = true;
    in.sg_valid = true;
    in.sg = 220;
    r = homing_core::stepPhase(st, in);
    if (r.phase != Phase::Retract || st->phase != Phase::Retract) {
        return false;
    }

    in.now_ms = t0 + 3000;  /* Retract done -> Search */
    in.stepper_stopped = true;
    in.sg_valid = false;
    r = homing_core::stepPhase(st, in);
    if (r.phase != Phase::Search || st->phase != Phase::Search) {
        return false;
    }

    /* Past the accel blank and the free prefix (~750 ms at 2000 Hz / 3000 Hz²
     * on the span config, ~750 ms at the old 4000 Hz² geometry); DIAG at the
     * stop. */
    in.now_ms = t0 + 3800;
    in.stepper_stopped = false;
    in.diag = true;
    in.stepper_position = 1000;
    r = homing_core::stepPhase(st, in);
    *accept = r;
    return true;
}

static int test_ovr_span_final_full_home(void) {
    span_measure::cancel();
    span_fake::reset();
    span_fake::predown = 500;
    span_fake::backoff = 1000;
    ASSERT(span_measure::start(0, 10));

    span_fake::now_ms = 1000;
    span_measure::poll();  /* HomeA -> HomeB */
    span_fake::last_accept = -(int32_t)(10 * 3200);
    span_measure::poll();  /* HomeB -> fast down */
    span_measure::poll();  /* fast down -> fast up */
    span_measure::poll();  /* fast up -> final home */

    homing_core::Config span_cfg = span_fake::start_cfg;
    ASSERT(span_cfg.pre_down_steps > 0);
    ASSERT(!span_cfg.pre_down_along_search);

    /* Same geometry as the firmware's beginAxis: measure_steps derived from
     * the pre-down with the axis steps/mm. */
    homing_core::PhaseConfig pc;
    pc.up_sign = span_cfg.up_sign;
    pc.speed_hz = span_cfg.speed_hz;
    pc.accel_hz2 = span_cfg.accel_hz2;
    pc.microsteps = span_cfg.microsteps;
    pc.max_travel_steps = span_cfg.max_travel_steps;
    pc.timeout_ms = span_cfg.timeout_ms;
    pc.settle_ms = span_cfg.settle_ms;
    pc.step_ma = span_cfg.step_ma;
    pc.run_ma = 300;
    pc.pre_down_steps = span_cfg.pre_down_steps;
    pc.pre_down_along_search = span_cfg.pre_down_along_search;
    pc.backoff_steps = span_cfg.backoff_steps;
    pc.settle_steps = span_cfg.settle_steps;
    pc.use_span_cap = span_cfg.use_span_cap;
    pc.span_turns = 0;
    pc.sgthrs = span_cfg.sgthrs;
    pc.measure_steps = homing_core::derive_measure_steps(
        pc.pre_down_steps, span_fake::steps_per_mm_q16);
    ASSERT(pc.measure_steps > 0);

    homing_core::PhaseState st{};
    homing_core::PhaseResult accept;
    ASSERT(drive_band_calibrated_home(&st, pc, 0, &accept));
    ASSERT(accept.accepted);
    ASSERT(accept.accept_position == 1000);
    ASSERT(!accept.faulted);
    ASSERT(st.phase == Phase::StopWait);

    span_measure::cancel();
    return 0;
}
static int reg_span_final = add_test("span final full home",
                                     test_ovr_span_final_full_home);

static int test_ovr_can_home_full_home(void) {
    /* A CAN home with the same geometry as the span final home. */
    homing_core::PhaseConfig pc;
    pc.up_sign = -1;
    pc.speed_hz = 2000;
    pc.accel_hz2 = 3000;
    pc.microsteps = 16;
    pc.max_travel_steps = 32000;
    pc.timeout_ms = 180000;
    pc.settle_ms = 1000;
    pc.step_ma = 25;
    pc.run_ma = 300;
    pc.pre_down_steps = 500;
    pc.pre_down_along_search = false;
    pc.backoff_steps = 1000;
    pc.settle_steps = 0;
    pc.use_span_cap = false;
    pc.span_turns = 0;
    pc.sgthrs = 90;
    pc.measure_steps = homing_core::derive_measure_steps(
        pc.pre_down_steps, 655360);  /* 10.0 steps/mm */
    ASSERT(pc.pre_down_steps > 0);
    ASSERT(pc.measure_steps > 0);

    homing_core::PhaseState st{};
    homing_core::PhaseResult accept;
    ASSERT(drive_band_calibrated_home(&st, pc, 0, &accept));
    ASSERT(accept.accepted);
    ASSERT(accept.accept_position == 1000);
    ASSERT(!accept.faulted);
    ASSERT(st.phase == Phase::StopWait);
    return 0;
}
static int reg_can_home = add_test("CAN home full home",
                                   test_ovr_can_home_full_home);

/* OVR9 — the accept's stop is one ordered sequence of BSP calls, and the pin
 * level a test needs is driver-private data reached through `Ops`.
 *
 * The production function under test is `homing_core::applyEffects`, the same
 * function homing::poll calls. The test sets the DIAG level and the edge in
 * the stub's private model (set_diag_level / diag_edge), never in a field of
 * `Ops`, and reads both back through `Ops`. It fails if the accept stops with
 * the decelerating call, if the position is not rebased, if the accepted edge
 * is left pending, or if the level is not reachable through the API.
 * doc/todo/hostgate-03. */
static int test_ovr9_accept_stop_order(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();

    /* The level is high and stays high; there is no fresh rising edge. */
    stub::set_diag_level(0, true);
    ASSERT(ops.diag_level(ops.ctx, 0));
    ASSERT(!stub::diag_latch(0));
    ASSERT(!ops.diag_pending(ops.ctx, 0));

    PhaseState st;
    homing_core::startPhase(&st, cfg(), 0, 300);
    ASSERT(st.phase == Phase::Search);

    PhaseResult r;
    bool accepted = false;
    for (uint32_t t = 0; t < 4000u; t += 5u) {
        if (t == 1500u) {
            stub::diag_edge(0);   /* a real stop edge past the blank */
        }
        PhaseInput in;
        in.now_ms = t;
        in.stepper_stopped = false;   /* the axis is still moving */
        in.diag = ops.diag_pending(ops.ctx, 0);
        in.stepper_position = 1234;
        in.ops = &ops;
        in.axis = 0;
        r = homing_core::stepPhase(&st, in);
        if (r.accepted) {
            accepted = true;
            break;
        }
    }
    ASSERT(accepted);
    ASSERT(r.fx.stop == StepStop::Abort);
    ASSERT(r.fx.set_position && r.fx.position == 0);   /* the accepted stop */
    ASSERT(r.fx.diag_take);

    /* Issue it through the production function, not by hand. */
    const homing_core::FaultReason failed =
        homing_core::applyEffects(ops, 0, r);
    ASSERT(failed == homing_core::FaultReason::None);
    ASSERT(stub::stepper_stop_now_calls(0) == 1);   /* the stop happened */
    ASSERT(stub::stepper_resume_calls(0) == 1);     /* the queue was re-armed */
    ASSERT(stub::stepper_stop_calls(0) == 0);    /* not the decel stop */
    ASSERT(r.accept_position == 1234);
    /* The rebase is the accepted stop (0), not the commanded travel. */
    ASSERT(stub::position(0) == 0);
    ASSERT(!stub::diag_latch(0));                /* the edge was taken */
    ASSERT(ops.diag_level(ops.ctx, 0));          /* the level is unchanged */

    /* A later poll of the phase issues nothing: the accept is not repeated. */
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    in2.ops = &ops;
    in2.axis = 0;
    const PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(homing_core::applyEffects(ops, 0, r2) ==
           homing_core::FaultReason::None);
    ASSERT(stub::stepper_stop_now_calls(0) == 1);   /* one abort in all */
    return 0;
}
static int reg_ovr9 = add_test("OVR9 accept stop order", test_ovr9_accept_stop_order);

/* OVR10 — enable is an interlock: an unready driver is never enabled, while
 * disabling is always issued. This is the gate the adapter used to hold. */
static int test_ovr10_enable_interlock(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    homing_core::PhaseResult r;
    r.fx.enable = true;
    r.fx.enable_value = true;

    stub::set_driver_ready(0, false);
    ASSERT(homing_core::applyEffects(ops, 0, r) ==
           homing_core::FaultReason::None);
    ASSERT(stub::stepper_enable_calls(0) == 0);

    stub::set_driver_ready(0, true);
    ASSERT(homing_core::applyEffects(ops, 0, r) ==
           homing_core::FaultReason::None);
    ASSERT(stub::stepper_enable_calls(0) == 1);
    ASSERT(stub::stepper_last_enable(0));

    r.fx.enable_value = false;
    stub::set_driver_ready(0, false);
    ASSERT(homing_core::applyEffects(ops, 0, r) ==
           homing_core::FaultReason::None);
    ASSERT(stub::stepper_enable_calls(0) == 2);
    ASSERT(!stub::stepper_last_enable(0));

    homing_core::RestoreState st;
    homing_core::fill_restore_state(300, 150, 90, 0xFFFFFu, &st);
    ASSERT(st.saved);
    ASSERT(st.run_ma == 300 && st.hold_ma == 150);
    ASSERT(st.sgthrs == 90 && st.tcoolthrs == 0xFFFFFu);
    homing_core::fill_restore_state(1, 2, 3, 4, nullptr);
    return 0;
}
static int reg_ovr10 = add_test("OVR10 enable interlock",
                                test_ovr10_enable_interlock);
