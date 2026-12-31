/* test_homing_phase.cpp — pure homing phase sequencing (lib/homing_core).
 *
 * The wiring feeds observations in and applies ordered effects; every phase
 * decision is homing_core, no pin/register/timer work here.
 */

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

using homing_core::FaultReason;
using homing_core::Phase;
using homing_core::PhaseConfig;
using homing_core::PhaseInput;
using homing_core::PhaseResult;
using homing_core::PhaseState;
using homing_core::StepStop;

static PhaseConfig cfg(bool pre_down) {
    PhaseConfig c;
    c.speed_hz = 2000;
    c.accel_hz2 = 2000;
    c.microsteps = 16;
    c.max_travel_steps = 128000;
    c.timeout_ms = 90000;
    c.settle_ms = 0;  // settle_ms=0 -> no hold at the stop
    c.step_ma = 25;
    c.run_ma = 300;
    c.pre_down_steps = pre_down ? 1000 : 0;
    c.backoff_steps = 500;
    c.settle_steps = 0;
    c.use_span_cap = false;
    c.span_turns = 0;
    c.sgthrs = 90;
    return c;
}

// R1.1 — pre-down, then search.
static int test_r1_pre_down_then_search(void) {
    PhaseState st;
    PhaseResult r = homing_core::startPhase(&st, cfg(true), 100, 300);
    ASSERT(r.phase == Phase::PreDown);
    ASSERT(st.phase == Phase::PreDown);
    ASSERT(r.fx.start);
    ASSERT(r.fx.start_steps == 1000);  // pre-down moves down: positive
    ASSERT(r.fx.stop == StepStop::None);
    ASSERT(r.fx.stop == StepStop::None && !r.fx.set_position);

    // pre-down move finishes -> search
    PhaseInput in;
    in.now_ms = 200;
    in.stepper_stopped = true;
    r = homing_core::stepPhase(&st, in);
    ASSERT(r.phase == Phase::Search);
    ASSERT(st.phase == Phase::Search);
    ASSERT(r.fx.start);
    ASSERT(r.fx.start_steps == -st.search_cap);  // search toward the top
    ASSERT(r.reset_ring);
    ASSERT(st.search_cap == 128000);

    // pre_down_steps == 0 goes straight to search
    PhaseState st2;
    PhaseResult r2 = homing_core::startPhase(&st2, cfg(false), 100, 300);
    ASSERT(r2.phase == Phase::Search);
    ASSERT(st2.phase == Phase::Search);
    ASSERT(r2.fx.start);
    ASSERT(r2.fx.start_steps == -128000);
    ASSERT(r2.reset_ring);
    return 0;
}

// drive a fresh search to an accepted stop; returns after StopWait entry.
static void driveToAccept(PhaseState* st, int32_t position) {
    homing_core::startPhase(st, cfg(false), 0, 300);
    PhaseInput in;
    in.now_ms = 2000;  // past acceleration blanking (accel_blank_ms ~1020)
    in.stepper_stopped = false;
    in.diag = true;  // first usable edge accepts (settle=0)
    in.stepper_position = position;
    PhaseResult r = homing_core::stepPhase(st, in);
    if (!r.accepted) { return; }
}

// R1.2 — accept aborts the axis and zeroes the position once.
static int test_r1_accept_aborts_zero_once(void) {
    PhaseState st;
    driveToAccept(&st, 4242);
    ASSERT(st.phase == Phase::StopWait);
    ASSERT(st.accept_position == 4242);

    // The accepting poll emits exactly one abort + one zero.
    homing_core::startPhase(&st, cfg(false), 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.stepper_stopped = false;
    in.diag = true;
    in.stepper_position = 4242;
    PhaseResult r = homing_core::stepPhase(&st, in);
    ASSERT(r.fx.stop == StepStop::Abort);
    ASSERT(r.fx.set_position);
    ASSERT(r.fx.position == 0);   /* the accepted stop */
    ASSERT(r.accept_position == 4242);
    // not a start; the only stop is the abort above
    ASSERT(!r.fx.start && r.fx.stop == StepStop::Abort);
    ASSERT(r.fx.diag_take);           // the accepted edge is consumed

    // Subsequent StopWait polls do not repeat the abort, the take or the zero.
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.fx.stop == StepStop::None && !r2.fx.set_position &&
           !r2.fx.diag_take && r2.fx.position == 0);
    return 0;
}

// R1.3 — RaiseCurrent stops, raises current, resets the ring, restarts.
static int test_r1_raise_current(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(false), 0, 100);  // current 100 < run 300
    ASSERT(st.current_ma == 100);
    ASSERT(st.cfg.run_ma == 300);

    PhaseInput in;
    in.now_ms = 2000;
    in.stepper_stopped = false;
    in.diag = true;
    in.stepper_position = 100;
    PhaseResult r = homing_core::stepPhase(&st, in);
    // RaiseCurrent stops...
    ASSERT(r.phase == Phase::RaiseWait);
    ASSERT(r.fx.stop == StepStop::Stop);
    ASSERT(!r.fx.start);  // not restarted yet

    // ...waits for stop, raises current, resets ring, starts one more search.
    PhaseInput in2;
    in2.now_ms = 2010;
    in2.stepper_stopped = true;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.fx.raise_current);
    ASSERT(r2.fx.current_ma == 125);  // +step_ma
    ASSERT(st.current_ma == 125);
    ASSERT(r2.fx.diag_clear);
    ASSERT(r2.reset_ring);
    ASSERT(r2.phase == Phase::Search);
    ASSERT(st.phase == Phase::Search);
    ASSERT(r2.fx.start);
    ASSERT(r2.fx.start_steps == -st.search_cap);

    // not a fault, not accept
    ASSERT(!r2.faulted && !r2.accepted);

    // current clamps to run_ma
    PhaseState st3;
    homing_core::startPhase(&st3, cfg(false), 0, 290);
    PhaseInput in3;
    in3.now_ms = 2000;
    in3.diag = true;
    PhaseResult rr = homing_core::stepPhase(&st3, in3);  // RaiseCurrent
    (void)rr;
    PhaseInput in4;
    in4.now_ms = 2001;
    in4.stepper_stopped = true;
    PhaseResult r4 = homing_core::stepPhase(&st3, in4);
    ASSERT(r4.fx.current_ma == 300);  // clamped
    return 0;
}

// R1.4 — travel / timeout / no-progress faults do not start a backoff.
static bool noBackoff(const PhaseResult& r) {
    // no backoff move emitted; phase is FaultWait, not Backoff
    return r.phase == Phase::FaultWait && !r.fx.start &&
           r.phase != Phase::Backoff;
}

static int test_r1_faults_no_backoff(void) {
    // travel limit
    {
        PhaseState st;
        PhaseConfig c = cfg(false);
        c.max_travel_steps = 1;  // any travel hits the cap
        homing_core::startPhase(&st, c, 0, 300);
        PhaseInput in;
        in.now_ms = 100;  // traveled (clamped to cap) >= 1
        in.stepper_stopped = false;
        PhaseResult r = homing_core::stepPhase(&st, in);
        ASSERT(r.faulted && r.fault == FaultReason::TravelLimit);
        ASSERT(noBackoff(r));
    }
    // timeout
    {
        PhaseState st;
        PhaseConfig c = cfg(false);
        c.timeout_ms = 10;
        homing_core::startPhase(&st, c, 0, 300);
        PhaseInput in;
        in.now_ms = 100;  // elapsed 100 > timeout 10
        in.stepper_stopped = false;
        PhaseResult r = homing_core::stepPhase(&st, in);
        ASSERT(r.faulted && r.fault == FaultReason::Timeout);
        ASSERT(noBackoff(r));
    }
    // no progress
    {
        PhaseState st;
        homing_core::startPhase(&st, cfg(false), 0, 300);
        st.core.last_traveled = 100000;  // commanded travel stopped advancing
        st.core.last_progress_ms = 0;
        PhaseInput in;
        in.now_ms = 3000;  // progress timeout 2000 elapsed
        in.stepper_stopped = false;
        PhaseResult r = homing_core::stepPhase(&st, in);
        ASSERT(r.faulted && r.fault == FaultReason::NoProgress);
        ASSERT(noBackoff(r));
    }
    // and a fault is not followed by a backoff restore->start
    {
        PhaseState st;
        PhaseConfig c = cfg(false);
        c.max_travel_steps = 1;
        homing_core::startPhase(&st, c, 0, 300);
        PhaseInput in;
        in.now_ms = 100;
        PhaseResult r = homing_core::stepPhase(&st, in);
        ASSERT(r.faulted);
        PhaseResult after = homing_core::restoreApplied(&st, true, 101);
        ASSERT(after.phase == Phase::Fault);
        ASSERT(!after.fx.start);  // no backoff
    }
    return 0;
}

// R1.5 — backoff runs only after restore succeeds.
static int test_r1_backoff_after_restore(void) {
    // drive to accepted stop + settle
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.settle_ms = 0;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    PhaseResult acc = homing_core::stepPhase(&st, in);
    ASSERT(acc.accepted);
    ASSERT(st.phase == Phase::StopWait);

    // settled stop waits for restore; nothing starts before restore
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.restore_normal);
    ASSERT(!r2.fx.start);  // no backoff before restore
    ASSERT(st.phase == Phase::StopWait);

    // restore fails -> no backoff; goes to fault restore wait
    PhaseResult bad = homing_core::restoreApplied(&st, false, 2006);
    ASSERT(!bad.fx.start);
    ASSERT(bad.faulted);
    ASSERT(bad.fault == FaultReason::RestoreAfterHome);
    ASSERT(st.phase == Phase::FaultWait);

    // fresh stop-wait for a clean restore-success case
    PhaseState st2;
    homing_core::startPhase(&st2, c, 0, 300);
    PhaseInput in3;
    in3.now_ms = 2000;
    in3.diag = true;
    homing_core::stepPhase(&st2, in3);
    PhaseInput in4;
    in4.now_ms = 2005;
    in4.stepper_stopped = true;
    PhaseResult rr = homing_core::stepPhase(&st2, in4);
    ASSERT(rr.restore_normal);
    // restore succeeds -> backoff starts
    PhaseResult ok = homing_core::restoreApplied(&st2, true, 2006);
    ASSERT(ok.phase == Phase::Backoff);
    ASSERT(st2.phase == Phase::Backoff);
    ASSERT(ok.fx.start);
    ASSERT(ok.fx.start_steps == c.backoff_steps);  // back off downward
    ASSERT(ok.reconfigure);
    return 0;
}

// R1.6 — a configured crawl splits the back-down: first crawl_steps at the
// crawl rate (ramped via reconfig), then the remainder at normal speed.
static int test_r1_crawl_backdown(void) {
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.settle_ms = 0;
    c.crawl_steps = 100;
    c.backoff_steps = 500;
    c.crawl_ms = 9000;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    homing_core::stepPhase(&st, in);  // accept -> StopWait
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    homing_core::stepPhase(&st, in2);  // restore pending
    PhaseResult ok = homing_core::restoreApplied(&st, true, 2006);
    ASSERT(ok.phase == Phase::Crawl);
    ASSERT(st.phase == Phase::Crawl);
    ASSERT(ok.fx.start);
    ASSERT(ok.fx.start_steps == c.crawl_steps);  // crawl downward
    // Crawl rate: crawl_steps over crawl_ms.
    const uint32_t hz = (uint32_t)(((int64_t)c.crawl_steps * 1000) / c.crawl_ms);
    ASSERT(ok.fx.reconfig_speed_hz == hz);
    ASSERT(ok.fx.reconfig_accel_hz2 == hz);

    // Crawl not stopped yet: stays in Crawl.
    PhaseInput in3;
    in3.now_ms = 2100;
    in3.stepper_stopped = false;
    PhaseResult r3 = homing_core::stepPhase(&st, in3);
    ASSERT(r3.phase == Phase::Crawl && !r3.homed);

    // Crawl stopped: remainder at normal speed.
    PhaseInput in4;
    in4.now_ms = 11000;
    in4.stepper_stopped = true;
    PhaseResult r4 = homing_core::stepPhase(&st, in4);
    ASSERT(r4.phase == Phase::Backoff);
    ASSERT(r4.fx.start);
    ASSERT(r4.fx.start_steps == (c.backoff_steps - c.crawl_steps));
    ASSERT(r4.fx.reconfig_speed_hz == c.speed_hz);
    ASSERT(r4.fx.reconfig_accel_hz2 == c.accel_hz2);

    // Remainder stopped: homed.
    PhaseInput in5;
    in5.now_ms = 12000;
    in5.stepper_stopped = true;
    PhaseResult r5 = homing_core::stepPhase(&st, in5);
    ASSERT(r5.phase == Phase::Idle);
    ASSERT(r5.homed);
    ASSERT(r5.home_steps == c.backoff_steps);
    return 0;
}

// R1.7 — a down search (the span measurement's reverse home) is the same
// phase machine on the opposite winding: the pre-down (away from the search
// stop) goes up, the search runs down, and the back-off after the stop goes
// up again.
static int test_r1_search_down_mirrors(void) {
    PhaseState st;
    PhaseConfig c = cfg(true);
    c.search_down = true;
    PhaseResult r = homing_core::startPhase(&st, c, 100, 300);
    ASSERT(r.phase == Phase::PreDown);
    ASSERT(r.fx.start_steps == -1000);  // pre-down away from the lower stop

    // pre-down finishes -> the search runs down.
    PhaseInput in;
    in.now_ms = 200;
    in.stepper_stopped = true;
    r = homing_core::stepPhase(&st, in);
    ASSERT(r.phase == Phase::Search);
    ASSERT(r.fx.start_steps == st.search_cap);

    // Accept at the lower stop, settle (settle_ms = 0), restore, back off up.
    PhaseInput in2;
    in2.now_ms = 2000;
    in2.stepper_stopped = false;
    in2.diag = true;
    in2.stepper_position = 5000;
    r = homing_core::stepPhase(&st, in2);
    ASSERT(r.accepted);
    ASSERT(r.fx.set_position && r.fx.position == 0);
    PhaseInput in3;
    in3.now_ms = 2005;
    in3.stepper_stopped = true;
    r = homing_core::stepPhase(&st, in3);
    ASSERT(r.restore_normal);
    PhaseResult ok = homing_core::restoreApplied(&st, true, 2006);
    ASSERT(ok.phase == Phase::Backoff);
    ASSERT(ok.fx.start_steps == -c.backoff_steps);  // back off toward the top

    // A pre-down along the search runs in the search direction (down).
    PhaseState st2;
    PhaseConfig c2 = cfg(true);
    c2.search_down = true;
    c2.pre_down_along_search = true;
    PhaseResult r2 = homing_core::startPhase(&st2, c2, 100, 300);
    ASSERT(r2.phase == Phase::PreDown);
    ASSERT(r2.fx.start_steps == 1000);  // pre-down along the downward search
    return 0;
}

static int reg_r1_1 = add_test("R1 pre-down then search", test_r1_pre_down_then_search);
static int reg_r1_2 = add_test("R1 accept aborts zero once", test_r1_accept_aborts_zero_once);
static int reg_r1_3 = add_test("R1 raise current resets restarts", test_r1_raise_current);
static int reg_r1_4 = add_test("R1 faults no backoff", test_r1_faults_no_backoff);
static int reg_r1_5 = add_test("R1 backoff after restore", test_r1_backoff_after_restore);
static int reg_r1_6 = add_test("R1 crawl back-down", test_r1_crawl_backdown);
static int reg_r1_7 = add_test("R1 search down mirrors", test_r1_search_down_mirrors);


// ---- coverage: full phase lifecycle ------------------------------------

// helper: drive search to accept then stop-wait settled.
static void toStopWaitSettled(PhaseState* st, PhaseConfig c, uint32_t accept_ms) {
    homing_core::startPhase(st, c, 0, 300);
    PhaseInput in;
    in.now_ms = accept_ms;
    in.diag = true;
    in.stepper_position = 10;
    homing_core::stepPhase(st, in);  // accept
    PhaseInput in2;
    in2.now_ms = accept_ms + 1;
    in2.stepper_stopped = true;
    // settle_ms=0 in these configs; not needed
}

// Continue on a quiet poll + no-progress stable + PreDown not stopped.
static int test_phase_continue_noop(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(false), 0, 300);
    PhaseInput in;
    in.now_ms = 100;
    in.stepper_stopped = false;
    in.diag = false;
    PhaseResult r = homing_core::stepPhase(&st, in);
    ASSERT(r.phase == Phase::Search);
    ASSERT(!r.fx.start && !r.faulted && !r.accepted);

    // PreDown not stopped
    PhaseState st2;
    homing_core::startPhase(&st2, cfg(true), 0, 300);
    PhaseInput in2;
    in2.now_ms = 1;
    in2.stepper_stopped = false;
    PhaseResult r2 = homing_core::stepPhase(&st2, in2);
    ASSERT(r2.phase == Phase::PreDown && !r2.fx.start);

    // Idle + Fault are no-ops
    PhaseState st3;
    PhaseInput in3;
    in3.now_ms = 1;
    in3.stepper_stopped = true;
    PhaseResult r3 = homing_core::stepPhase(&st3, in3);
    ASSERT(r3.phase == Phase::Idle);
    st3.phase = Phase::Fault;
    PhaseResult r4 = homing_core::stepPhase(&st3, in3);
    ASSERT(r4.phase == Phase::Fault);
    // out-of-range phase is a no-op
    st3.phase = (Phase)999;
    PhaseResult r5 = homing_core::stepPhase(&st3, in3);
    ASSERT(r5.phase == (Phase)999);
    return 0;
}

// span-cap derivation in startSearch.
static int test_phase_span_cap(void) {
    // span turns -> cap + timeout from speed
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.use_span_cap = true;
    c.span_turns = 10;
    c.microsteps = 16;
    c.speed_hz = 2000;
    homing_core::startPhase(&st, c, 0, 300);
    int64_t expect = (int64_t)(10 + 1) * 200 * 16;
    ASSERT(st.search_cap == (int32_t)expect);
    ASSERT(st.search_timeout_ms == (uint32_t)((expect * 1000) / 2000) + 10000u);

    // steps > INT32_MAX -> keep max_travel_steps
    PhaseState st2;
    PhaseConfig c2 = cfg(false);
    c2.use_span_cap = true;
    c2.span_turns = 65535;
    c2.microsteps = 65535;
    c2.max_travel_steps = 12345;
    homing_core::startPhase(&st2, c2, 0, 300);
    ASSERT(st2.search_cap == 12345);

    // use_span_cap true but no span -> verbatim
    PhaseState st2b;
    PhaseConfig c2b = cfg(false);
    c2b.use_span_cap = true;
    c2b.span_turns = 0;
    c2b.max_travel_steps = 4321;
    homing_core::startPhase(&st2b, c2b, 0, 300);
    ASSERT(st2b.search_cap == 4321);

    // steps == 0 (microsteps 0) -> keep max_travel_steps
    PhaseState st3;
    PhaseConfig c3 = cfg(false);
    c3.use_span_cap = true;
    c3.span_turns = 10;
    c3.microsteps = 0;
    c3.max_travel_steps = 777;
    homing_core::startPhase(&st3, c3, 0, 300);
    ASSERT(st3.search_cap == 777);

    // use_span_cap false -> verbatim
    PhaseState st4;
    PhaseConfig c4 = cfg(false);
    c4.use_span_cap = false;
    c4.span_turns = 10;
    c4.max_travel_steps = 999;
    homing_core::startPhase(&st4, c4, 0, 300);
    ASSERT(st4.search_cap == 999);
    return 0;
}

// elapsed saturation when now < start.
static int test_phase_elapsed_saturate(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(false), 100, 300);
    PhaseInput in;
    in.now_ms = 50;  // before start_ms
    in.stepper_stopped = false;
    PhaseResult r = homing_core::stepPhase(&st, in);
    ASSERT(r.fault != FaultReason::TravelLimit);  // no underflow travel fault
    return 0;
}

// RaiseWait: not stopped; remaining-cap exhaustion faults; clamp.
static int test_phase_raise_wait(void) {
    // not stopped
    PhaseState st;
    homing_core::startPhase(&st, cfg(false), 0, 100);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    homing_core::stepPhase(&st, in);  // RaiseCurrent
    ASSERT(st.phase == Phase::RaiseWait);
    PhaseInput in2;
    in2.now_ms = 2010;
    in2.stepper_stopped = false;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.phase == Phase::RaiseWait && !r2.fx.raise_current);

    // remaining cap exhausted -> travel fault, no restart
    PhaseState st2;
    PhaseConfig c = cfg(false);
    homing_core::startPhase(&st2, c, 0, 100);
    PhaseInput in3;
    in3.now_ms = 2000;
    in3.diag = true;
    homing_core::stepPhase(&st2, in3);  // RaiseCurrent
    ASSERT(st2.phase == Phase::RaiseWait);
    st2.search_cap = 10;  // tiny remaining; traveled will exceed it
    PhaseInput in4;
    in4.now_ms = 3000;  // elapsed -> traveled >= cap
    in4.stepper_stopped = true;
    PhaseResult r4 = homing_core::stepPhase(&st2, in4);
    ASSERT(r4.faulted && r4.fault == FaultReason::TravelLimit);
    ASSERT(!r4.fx.start);
    return 0;
}

// StopWait: not stopped; settle hold; stop_timed already.
static int test_phase_stop_wait(void) {
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.settle_ms = 100;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    homing_core::stepPhase(&st, in);  // accept
    ASSERT(st.phase == Phase::StopWait);

    // not stopped
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = false;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.phase == Phase::StopWait && !r2.restore_normal);

    // stopped but still settling -> no restore yet
    PhaseInput in3;
    in3.now_ms = 2005;
    in3.stepper_stopped = true;
    PhaseResult r3 = homing_core::stepPhase(&st, in3);
    ASSERT(r3.phase == Phase::StopWait && !r3.restore_normal);
    ASSERT(st.stop_timed);

    // still settling on a later poll (stop_timed already true)
    PhaseInput in4;
    in4.now_ms = 2050;
    in4.stepper_stopped = true;
    PhaseResult r4 = homing_core::stepPhase(&st, in4);
    ASSERT(!r4.restore_normal);

    // settled -> restore
    PhaseInput in5;
    in5.now_ms = 2106;
    in5.stepper_stopped = true;
    PhaseResult r5 = homing_core::stepPhase(&st, in5);
    ASSERT(r5.restore_normal);
    return 0;
}

// Backoff: not stopped then homed.
static int test_phase_backoff(void) {
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.settle_ms = 0;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    homing_core::stepPhase(&st, in);
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    homing_core::stepPhase(&st, in2);  // restore pending
    homing_core::restoreApplied(&st, true, 2006);  // -> Backoff
    ASSERT(st.phase == Phase::Backoff);

    // backoff not stopped
    PhaseInput in3;
    in3.now_ms = 2010;
    in3.stepper_stopped = false;
    PhaseResult r3 = homing_core::stepPhase(&st, in3);
    ASSERT(r3.phase == Phase::Backoff && !r3.homed);

    // backoff stopped -> homed + idle
    PhaseInput in4;
    in4.now_ms = 2100;
    in4.stepper_stopped = true;
    PhaseResult r4 = homing_core::stepPhase(&st, in4);
    ASSERT(r4.phase == Phase::Idle);
    ASSERT(r4.homed);
    ASSERT(r4.home_steps == c.backoff_steps);
    ASSERT(st.phase == Phase::Idle);
    return 0;
}

// FaultWait: not stopped; restore success; restore fail; give up; retry.
static int test_phase_fault_wait(void) {
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.max_travel_steps = 1;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 100;
    homing_core::stepPhase(&st, in);  // FaultWait
    ASSERT(st.phase == Phase::FaultWait);

    // not stopped
    PhaseInput in2;
    in2.now_ms = 200;
    in2.stepper_stopped = false;
    PhaseResult r2 = homing_core::stepPhase(&st, in2);
    ASSERT(r2.phase == Phase::FaultWait && !r2.restore_normal);

    // stopped -> restore pending
    PhaseInput in3;
    in3.now_ms = 300;
    in3.stepper_stopped = true;
    PhaseResult r3 = homing_core::stepPhase(&st, in3);
    ASSERT(r3.restore_normal);

    // restore fails, not past give-up -> stay FaultWait
    PhaseResult r4 = homing_core::restoreApplied(&st, false, 400);
    ASSERT(r4.phase == Phase::FaultWait && !r4.faulted);

    // restore succeeds -> Fault
    PhaseInput in4;
    in4.now_ms = 500;
    in4.stepper_stopped = true;
    homing_core::stepPhase(&st, in4);
    PhaseResult r5 = homing_core::restoreApplied(&st, true, 600);
    ASSERT(r5.phase == Phase::Fault && r5.faulted);

    // fresh fault; restore keeps failing past kRestoreGiveUpMs -> Fault, no spin
    PhaseState st2;
    homing_core::startPhase(&st2, c, 0, 300);
    PhaseInput in5;
    in5.now_ms = 100;
    homing_core::stepPhase(&st2, in5);
    PhaseInput in6;
    in6.now_ms = 200;
    in6.stepper_stopped = true;
    homing_core::stepPhase(&st2, in6);
    PhaseResult giveup = homing_core::restoreApplied(
        &st2, false, 100 + homing_core::kRestoreGiveUpMs + 1);
    ASSERT(giveup.phase == Phase::Fault);
    ASSERT(giveup.faulted && giveup.fault == FaultReason::RestoreFailed);
    return 0;
}

// CancelWait + cancelPhase + abortPhase.
static int test_phase_cancel(void) {
    // cancel idle -> nothing
    PhaseState st;
    PhaseResult r0 = homing_core::cancelPhase(&st, 0);
    ASSERT(r0.phase == Phase::Idle && r0.fx.stop == StepStop::None);

    // cancel fault -> idle
    st.phase = Phase::Fault;
    PhaseResult r1 = homing_core::cancelPhase(&st, 0);
    ASSERT(r1.phase == Phase::Idle);

    // cancel active -> stop + CancelWait + restore_start
    PhaseState st2;
    homing_core::startPhase(&st2, cfg(false), 0, 300);
    PhaseResult r2 = homing_core::cancelPhase(&st2, 1234);
    ASSERT(r2.phase == Phase::CancelWait && r2.fx.stop == StepStop::Stop);
    ASSERT(st2.phase == Phase::CancelWait);
    ASSERT(st2.restore_start_ms == 1234);

    // CancelWait not stopped
    PhaseInput in;
    in.now_ms = 1240;
    in.stepper_stopped = false;
    PhaseResult r3 = homing_core::stepPhase(&st2, in);
    ASSERT(r3.phase == Phase::CancelWait && !r3.restore_normal);

    // stopped -> restore pending; restore fails stays; give up -> Fault
    PhaseInput in2;
    in2.now_ms = 1250;
    in2.stepper_stopped = true;
    homing_core::stepPhase(&st2, in2);
    PhaseResult r4 = homing_core::restoreApplied(&st2, false, 1260);
    ASSERT(r4.phase == Phase::CancelWait);
    // need restore pending again for next; re-issue
    PhaseInput in3;
    in3.now_ms = 1300;
    in3.stepper_stopped = true;
    homing_core::stepPhase(&st2, in3);
    PhaseResult r5 = homing_core::restoreApplied(
        &st2, false, 1234 + homing_core::kRestoreGiveUpMs + 1);
    ASSERT(r5.phase == Phase::Fault && r5.faulted);
    ASSERT(r5.fault == FaultReason::CancelRestoreFailed);

    // restore success -> idle + cancelled
    PhaseState st3;
    homing_core::startPhase(&st3, cfg(false), 0, 300);
    homing_core::cancelPhase(&st3, 10);
    PhaseInput in4;
    in4.now_ms = 20;
    in4.stepper_stopped = true;
    homing_core::stepPhase(&st3, in4);
    PhaseResult r6 = homing_core::restoreApplied(&st3, true, 30);
    ASSERT(r6.phase == Phase::Idle && r6.cancelled);

    // restoreApplied in a phase that didn't request it -> no-op
    PhaseState st4;
    PhaseResult r7 = homing_core::restoreApplied(&st4, true, 0);
    ASSERT(r7.phase == Phase::Idle && !r7.fx.start);

    // abortPhase resets
    homing_core::startPhase(&st3, cfg(false), 0, 300);
    homing_core::abortPhase(&st3);
    ASSERT(st3.phase == Phase::Idle);
    return 0;
}

// restore_pending guard: stepPhase is a no-op while a restore is outstanding.
static int test_phase_restore_pending(void) {
    PhaseState st;
    PhaseConfig c = cfg(false);
    c.settle_ms = 0;
    homing_core::startPhase(&st, c, 0, 300);
    PhaseInput in;
    in.now_ms = 2000;
    in.diag = true;
    homing_core::stepPhase(&st, in);
    PhaseInput in2;
    in2.now_ms = 2005;
    in2.stepper_stopped = true;
    PhaseResult r = homing_core::stepPhase(&st, in2);
    ASSERT(r.restore_normal);  // sets restore_pending
    PhaseResult noop = homing_core::stepPhase(&st, in2);  // guarded
    ASSERT(!noop.fx.start && !noop.restore_normal);
    homing_core::restoreApplied(&st, true, 2006);
    return 0;
}

// phaseBusy / phaseFaulted / phaseReport / faultReasonString.
static int test_phase_reporting(void) {
    ASSERT(!homing_core::phaseBusy(Phase::Idle));
    ASSERT(!homing_core::phaseBusy(Phase::Fault));
    ASSERT(homing_core::phaseBusy(Phase::PreDown));
    ASSERT(homing_core::phaseBusy(Phase::Measure));
    ASSERT(homing_core::phaseBusy(Phase::Adjust));
    ASSERT(homing_core::phaseBusy(Phase::Retract));
    ASSERT(homing_core::phaseBusy(Phase::Search));
    ASSERT(homing_core::phaseBusy(Phase::RaiseWait));
    ASSERT(homing_core::phaseBusy(Phase::StopWait));
    ASSERT(homing_core::phaseBusy(Phase::Backoff));
    ASSERT(homing_core::phaseBusy(Phase::FaultWait));
    ASSERT(homing_core::phaseBusy(Phase::CancelWait));
    ASSERT(!homing_core::phaseFaulted(Phase::Idle));
    ASSERT(homing_core::phaseFaulted(Phase::Fault));

    using homing_core::PhaseReport;
    ASSERT(homing_core::phaseReport(Phase::Backoff) == PhaseReport::Backoff);
    ASSERT(homing_core::phaseReport(Phase::Fault) == PhaseReport::Fault);
    ASSERT(homing_core::phaseReport(Phase::FaultWait) == PhaseReport::Fault);
    ASSERT(homing_core::phaseReport(Phase::Idle) == PhaseReport::Idle);
    ASSERT(homing_core::phaseReport(Phase::CancelWait) == PhaseReport::Idle);
    ASSERT(homing_core::phaseReport(Phase::PreDown) == PhaseReport::Search);
    ASSERT(homing_core::phaseReport(Phase::Search) == PhaseReport::Search);
    ASSERT(homing_core::phaseReport(Phase::RaiseWait) == PhaseReport::Search);
    ASSERT(homing_core::phaseReport(Phase::StopWait) == PhaseReport::Search);

    // every fault string is non-null; None is empty
    ASSERT(homing_core::faultReasonString(FaultReason::None)[0] == '\0');
    ASSERT(homing_core::faultReasonString((FaultReason)999)[0] == '\0');
    const FaultReason all[] = {
        FaultReason::SearchStart, FaultReason::PreDownStart,
        FaultReason::TravelLimit, FaultReason::Timeout, FaultReason::NoProgress,
        FaultReason::CurrentRaise, FaultReason::SearchRestart,
        FaultReason::BackoffStart, FaultReason::RestoreAfterHome,
        FaultReason::RestoreFailed, FaultReason::CancelRestoreFailed,
        FaultReason::DriverFault, FaultReason::Mode, FaultReason::Current,
        FaultReason::StallGuardThreshold, FaultReason::Tcoolthrs,
        FaultReason::MeasureStart, FaultReason::AdjustBackoff,
        FaultReason::AdjustLimit, FaultReason::RetractStart,
    };
    for (uint32_t i = 0; i < sizeof(all) / sizeof(all[0]); ++i) {
        ASSERT(homing_core::faultReasonString(all[i]) != nullptr);
        ASSERT(homing_core::faultReasonString(all[i])[0] != '\0');
    }
    return 0;
}

static int reg_ph1 = add_test("phase continue/idle/predown", test_phase_continue_noop);
static int reg_ph2 = add_test("phase span cap", test_phase_span_cap);
static int reg_ph3 = add_test("phase elapsed saturate", test_phase_elapsed_saturate);
static int reg_ph4 = add_test("phase raise wait", test_phase_raise_wait);
static int reg_ph5 = add_test("phase stop wait", test_phase_stop_wait);
static int reg_ph6 = add_test("phase backoff", test_phase_backoff);
static int reg_ph7 = add_test("phase fault wait", test_phase_fault_wait);
static int reg_ph8 = add_test("phase cancel", test_phase_cancel);
static int reg_ph9 = add_test("phase restore pending", test_phase_restore_pending);
static int reg_ph10 = add_test("phase reporting", test_phase_reporting);


// R2 — a stale DIAG edge must not accept after an SGTHRS write.
// Ordering: roll -> decision -> write -> clear -> sample latch -> sg_read.
static int test_r2_stale_edge_no_accept(void) {
    // pure ordering: pre-write edge dropped; edge during sg_read still counts
    ASSERT(!homing_core::diagForEval(false, false));
    ASSERT(homing_core::diagForEval(true, false));
    ASSERT(homing_core::diagForEval(false, true));
    ASSERT(homing_core::diagForEval(true, true));

    // a ring roll produces a Write candidate (the SGTHRS write would run)...
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    // fill 100 buckets of SG 220 in 10 ms steps
    for (uint32_t t = 0; t <= 1000; t += 10) {
        homing_core::sg_ring_sample(&ring, 220, t);
        homing_core::sg_ring_roll(&ring, t + 10);
    }
    uint16_t delayed = 0;
    ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
    homing_core::SgthrsDecision d = homing_core::sgthrs_decision(90, delayed);
    ASSERT(d.action == homing_core::SgthrsAction::Write);  // SGTHRS would write

    // ...but after roll+decision+write, a pre-write latch is cleared and not
    // passed to evaluate: no Accept on this poll.
    bool diag = homing_core::diagForEval(/*latched_after_write=*/false,
                                         /*sg_aborted=*/false);
    ASSERT(!diag);

    homing_core::Params p;
    p.max_travel_steps = 128000;
    p.timeout_ms = 90000;
    p.accel_blank_ms = 0;
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1000;
    homing_core::State ev;
    homing_core::reset(&ev, 0);
    // elapsed + traveled would otherwise accept; diag=false keeps it Continue
    ASSERT(homing_core::evaluate(p, &ev, 2000, 2000, 3000, diag, 300, 300) ==
           homing_core::Action::Continue);

    // an edge arriving during the following sg_read is still DiagAbort->accept
    bool diag2 = homing_core::diagForEval(false, /*sg_aborted=*/true);
    ASSERT(diag2);
    homing_core::State ev2;
    homing_core::reset(&ev2, 0);
    ASSERT(homing_core::evaluate(p, &ev2, 2000, 2000, 3000, diag2, 300, 300) ==
           homing_core::Action::Accept);
    return 0;
}

static int reg_r2 = add_test("R2 stale edge no accept after SGTHRS write", test_r2_stale_edge_no_accept);

/* A minimal Ops table of this file's own, for the two cases that must prove
 * what happens when an operation is absent. It is a table the test declares,
 * not a field of the table it got from stub::ops(): the API holds no data
 * member but `ctx` and function pointers (doc/todo/hostgate-03). */
namespace {

int g_clear_calls = 0;
void clear_cb(void*, uint8_t) { ++g_clear_calls; }

}  // namespace

/* R3 — the window-clear and Measure/Search observation edges that the phase
 * machine must distinguish: pre-down along the search, a not-yet-open window,
 * an ops table without a clear or without a pending read, an invalid SG
 * sample, an unconfirmed DIAG and a still-moving retract. */
static int test_r3_window_and_retract_edges(void) {
    // pre_down_along_search = true reverses the pre-down sign.
    PhaseConfig pd = cfg(true);
    pd.pre_down_along_search = true;
    PhaseState spd;
    PhaseResult rp = homing_core::startPhase(&spd, pd, 100, 300);
    ASSERT(rp.phase == Phase::PreDown);
    ASSERT(rp.fx.start_steps == -1000);

    // Elapsed past the blank but travel below settle_steps: window stays shut.
    PhaseConfig slow = cfg(false);
    slow.settle_steps = 5000;
    PhaseState s1;
    homing_core::startPhase(&s1, slow, 0, 300);
    PhaseInput in;
    in.now_ms = 1100;
    homing_core::stepPhase(&s1, in);
    ASSERT(!s1.window_cleared);

    // Window opens, but the ops table has no diag_clear.
    PhaseState s2;
    homing_core::startPhase(&s2, slow, 0, 300);
    fly_bsp::Ops no_clear = {};
    PhaseInput in2;
    in2.now_ms = 4000;
    in2.ops = &no_clear;
    homing_core::stepPhase(&s2, in2);
    ASSERT(s2.window_cleared);
    ASSERT(g_clear_calls == 0);

    // diag_clear present, diag_pending absent.
    PhaseState s3;
    homing_core::startPhase(&s3, slow, 0, 300);
    fly_bsp::Ops clear_only = {};
    clear_only.diag_clear = clear_cb;
    PhaseInput in3;
    in3.now_ms = 4000;
    in3.ops = &clear_only;
    homing_core::stepPhase(&s3, in3);
    ASSERT(g_clear_calls == 1);

    // A Measure poll with an invalid SG sample (band open) is ignored.
    PhaseConfig m = cfg(false);
    m.measure_steps = 6000;
    PhaseState s4;
    homing_core::startPhase(&s4, m, 100, 300);
    ASSERT(s4.phase == Phase::Measure);
    PhaseInput in4;
    in4.now_ms = 1200;
    in4.sg_valid = false;
    homing_core::stepPhase(&s4, in4);
    ASSERT(s4.phase == Phase::Measure);
    // A valid SG sample of zero during the band is excluded too.
    PhaseInput in5;
    in5.now_ms = 1300;
    in5.sg_valid = true;
    in5.sg = 0;
    homing_core::stepPhase(&s4, in5);
    ASSERT(s4.phase == Phase::Measure);

    // A clean Measure retracts; a still-moving retract stays in Retract.
    PhaseInput stop;
    stop.now_ms = 4000;
    stop.stepper_stopped = true;
    PhaseResult rr = homing_core::stepPhase(&s4, stop);
    ASSERT(rr.phase == Phase::Retract);
    PhaseInput moving;
    moving.now_ms = 4100;
    moving.stepper_stopped = false;
    rr = homing_core::stepPhase(&s4, moving);
    ASSERT(rr.phase == Phase::Retract);
    ASSERT(s4.phase == Phase::Retract);

    // The retract finishes -> Search with the measured prefix confirming.
    PhaseInput search;
    search.now_ms = 6000;
    search.stepper_stopped = true;
    rr = homing_core::stepPhase(&s4, search);
    ASSERT(rr.phase == Phase::Search);
    ASSERT(s4.confirm_steps == 6000);

    // DIAG during the accel blank in the confirming prefix is not a trip.
    PhaseInput early;
    early.now_ms = 6010;
    early.diag = true;
    rr = homing_core::stepPhase(&s4, early);
    ASSERT(rr.phase == Phase::Search);

    // DIAG false after the blank: the prefix check falls through to evaluate.
    PhaseInput clean;
    clean.now_ms = 7100;
    clean.diag = false;
    rr = homing_core::stepPhase(&s4, clean);
    ASSERT(rr.phase == Phase::Search);
    return 0;
}

static int reg_r3 = add_test("R3 window and retract edges", test_r3_window_and_retract_edges);
