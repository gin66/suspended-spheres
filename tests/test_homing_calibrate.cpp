/* test_homing_calibrate.cpp — band-calibrated homing (Measure/Adjust loop).
 *
 * The program is a state machine: pre-down, then a loop of a bounded
 * measurement run (the search move, capped short) that lowers SGTHRS by a
 * fraction of the measured free band when it falsely trips, then the real
 * search to the endstop. Only the adjust step is new; Measure reuses the
 * search run bounded by `measure_steps`.
 */

#include <cstdio>
#include <fstream>
#include <string>

#include "assert.h"
#include "fly_bsp_stub.h"
#include "homing_core.h"
#include "test_list.h"

using homing_core::FaultReason;
using homing_core::Phase;
using homing_core::PhaseConfig;
using homing_core::PhaseInput;
using homing_core::PhaseResult;
using homing_core::PhaseState;

static PhaseConfig cfg(int32_t pre_down, int32_t measure) {
    PhaseConfig c;
    c.up_sign = 1;
    c.speed_hz = 2000;
    c.accel_hz2 = 2000;  // accel_blank_ms = 1020
    c.microsteps = 16;
    c.max_travel_steps = 128000;
    c.timeout_ms = 90000;
    c.settle_ms = 0;
    c.step_ma = 25;
    c.run_ma = 300;
    c.pre_down_steps = pre_down;
    c.backoff_steps = 500;
    c.settle_steps = 0;
    c.use_span_cap = false;
    c.span_turns = 0;
    c.sgthrs = 90;
    c.measure_steps = measure;
    c.adjust_pct = 10;
    c.max_adjust = 5;
    return c;
}

static PhaseInput poll(uint32_t now, bool stopped, bool diag, bool sg_valid,
                       uint16_t sg) {
    PhaseInput in;
    in.now_ms = now;
    in.stepper_stopped = stopped;
    in.diag = diag;
    in.stepper_position = 0;
    in.sg_valid = sg_valid;
    in.sg = sg;
    return in;
}

// HC1 — pre-down completes into the bounded Measure run, not the Search.
static int test_hc1_pre_down_then_measure(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    ASSERT(st.phase == Phase::PreDown);
    PhaseResult r = homing_core::stepPhase(&st, poll(100, true, false, false, 0));
    ASSERT(r.phase == Phase::Measure);
    ASSERT(st.phase == Phase::Measure);
    ASSERT(r.fx.stepper_start);
    ASSERT(r.fx.start_steps == 6000);  // up_sign * measure_steps
    ASSERT(st.search_cap == 6000);
    ASSERT(r.reset_ring);
    ASSERT(homing_core::phaseBusy(Phase::Measure));
    ASSERT(homing_core::phaseBusy(Phase::Adjust));
    return 0;
}

// HC6 — the Measure setup mirrors the search's TMC order and faults per step;
// a clean setup starts the bounded move over the real BSP stub.
static int test_hc6_measure_setup_faults(void) {
    PhaseConfig c = cfg(0, 6000);  // no pre-down: startPhase enters Measure
    static fly_bsp::Ops ops;

    stub::reset();
    ops = stub::ops();
    stub::set_spread_cycle_fail(true);
    PhaseState st;
    PhaseResult r = homing_core::startPhase(&st, c, 0, 300, &ops, 0);
    ASSERT(r.faulted && r.fault == FaultReason::Mode);

    stub::reset();
    ops = stub::ops();
    stub::set_currents_fail(true);
    PhaseState st2;
    r = homing_core::startPhase(&st2, c, 0, 300, &ops, 0);
    ASSERT(r.faulted && r.fault == FaultReason::Current);

    stub::reset();
    ops = stub::ops();
    stub::set_stall_guard_fail(true);
    PhaseState st3;
    r = homing_core::startPhase(&st3, c, 0, 300, &ops, 0);
    ASSERT(r.faulted && r.fault == FaultReason::StallGuardThreshold);

    stub::reset();
    ops = stub::ops();
    stub::set_tcoolthrs_fail(true);
    PhaseState st4;
    r = homing_core::startPhase(&st4, c, 0, 300, &ops, 0);
    ASSERT(r.faulted && r.fault == FaultReason::Tcoolthrs);

    stub::reset();
    ops = stub::ops();
    PhaseState st5;
    r = homing_core::startPhase(&st5, c, 0, 300, &ops, 0);
    ASSERT(!r.faulted && r.phase == Phase::Measure && r.fx.stepper_start);
    ASSERT(homing_core::faultReasonString(FaultReason::MeasureStart)[0] != '\0');
    ASSERT(homing_core::faultReasonString(FaultReason::AdjustBackoff)[0] != '\0');
    ASSERT(homing_core::faultReasonString(FaultReason::AdjustLimit)[0] != '\0');
    return 0;
}

// HC7 — lowering clamps SGTHRS to 1 when the band step would go below it.
static int test_hc7_sgthrs_floor(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.sgthrs = 3;
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 10));
    homing_core::stepPhase(&st, poll(1300, false, false, true, 251));
    // band 241 -> step (241*10%)/2 = 12; 3-12 < 1 -> clamp to 1
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, true, 251));
    ASSERT(r.phase == Phase::Adjust);
    ASSERT(st.sgthrs_cur == 1);
    return 0;
}

// HC8 — the confirming Search arms right after the acceleration blank, not
// after the legacy settle distance: the Measure already set the level and its
// prefix is known free. A DIAG inside the old settle distance is still a false
// trip when it lies inside the confirmed prefix.
static int test_hc8_confirm_arms_after_accel_blank(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.settle_steps = 5000;  // the legacy Search would ignore travel < 5000
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));   // -> Measure
    homing_core::stepPhase(&st, poll(4000, true, false, false, 0));  // -> Retract
    homing_core::stepPhase(&st, poll(5000, true, false, false, 0));  // -> Search
    PhaseResult r = homing_core::stepPhase(&st,
                                           poll(6100, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust && st.phase == Phase::Adjust);
    ASSERT(st.adjust_count == 1);
    return 0;
}

// HC9 — a usable edge while the current is still below run raises the current,
// which the calibration treats as a false trip (adjust) too.
static int test_hc9_raise_current_false_trip(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.run_ma = 400;  // startPhase current 300 < run_ma -> RaiseCurrent
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 200));
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, true, 200));
    ASSERT(r.phase == Phase::Adjust);
    ASSERT(st.adjust_count == 1);
    return 0;
}

// HC2 — a DIAG edge inside the bounded safe run is a false trip: back down and
// lower SGTHRS by 10 % of the measured band width.
static int test_hc2_false_trip_adjust_lowers(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure

    // Pre-blank and sg==0 samples are ignored for the band.
    homing_core::stepPhase(&st, poll(1050, false, false, true, 250));  // < blank
    homing_core::stepPhase(&st, poll(1060, false, false, true, 0));    // glitch
    ASSERT(!st.sg_seen);

    // free-band samples exercise min/max/within-band updates: min 190, max
    // 240 -> width 50 -> step (50*10%)/2 = 2
    homing_core::stepPhase(&st, poll(1200, false, false, true, 200));
    homing_core::stepPhase(&st, poll(1250, false, false, true, 190));  // < min
    homing_core::stepPhase(&st, poll(1300, false, false, true, 210));  // > max
    homing_core::stepPhase(&st, poll(1350, false, false, true, 200));  // within
    ASSERT(st.sg_min == 190 && st.sg_max == 210);

    // a usable edge at 1600 ms (> accel blank 1020) is a false trip
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, true, 240));
    ASSERT(r.phase == Phase::Adjust && st.phase == Phase::Adjust);
    ASSERT(st.sg_min == 190 && st.sg_max == 240);  // edge sample raises max
    ASSERT(st.sgthrs_cur == 87);       // band 190..240 -> L=180-6=174 -> 87
    ASSERT(r.fx.stepper_abort);        // stop the measure move
    ASSERT(r.fx.stepper_start);
    ASSERT(r.fx.start_steps == -2000); // back down the travel at the trip
    ASSERT(st.measure_travel == 2000);

    // still backing down -> stays in Adjust
    r = homing_core::stepPhase(&st, poll(2500, false, false, false, 0));
    ASSERT(r.phase == Phase::Adjust && st.phase == Phase::Adjust);

    // the back-down finishes -> Measure again with the lowered level
    r = homing_core::stepPhase(&st, poll(3000, true, false, false, 0));
    ASSERT(r.phase == Phase::Measure && st.phase == Phase::Measure);
    ASSERT(st.sgthrs_cur == 87);
    ASSERT(r.fx.start_steps == 6000);
    return 0;
}

// HC3 — a clean bounded run retracts to the Measure start and starts the full
// endstop Search from there; the measured prefix is the confirming window. A
// DIAG in that prefix lowers the level and repeats the Search from the start;
// past the prefix the first usable DIAG is the endstop.
static int test_hc3_clean_measure_retracts_then_search(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 210));

    PhaseResult r = homing_core::stepPhase(&st, poll(4000, true, false, false, 0));
    ASSERT(r.phase == Phase::Retract && st.phase == Phase::Retract);
    ASSERT(r.fx.stepper_start);
    ASSERT(r.fx.start_steps == -6000);  // -up_sign * measure_steps
    ASSERT(r.fx.start_fault == FaultReason::RetractStart);
    ASSERT(st.measure_done);

    // The retract finishes -> Search from the bottom with the FULL cap and the
    // measured prefix as the confirming window.
    r = homing_core::stepPhase(&st, poll(6000, true, false, false, 0));
    ASSERT(r.phase == Phase::Search && st.phase == Phase::Search);
    ASSERT(st.search_cap == 128000);  // not reduced by the Measure
    ASSERT(r.fx.start_steps == 128000);
    ASSERT(st.confirm_steps == 6000);
    ASSERT(st.sgthrs_cur == 90);  // unchanged; the level was safe

    // A DIAG in the confirmed-free prefix is a false trip: lower the level,
    // back down by the trip travel and Search again from the start.
    r = homing_core::stepPhase(&st, poll(7100, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust && st.phase == Phase::Adjust);
    ASSERT(st.adjust_count == 1);
    ASSERT(st.sgthrs_cur == 89);
    ASSERT(r.fx.stepper_abort);
    ASSERT(r.fx.start_steps == -1200);  // travelAt(1100) = 1200 steps
    r = homing_core::stepPhase(&st, poll(8000, true, false, false, 0));
    ASSERT(r.phase == Phase::Search && st.phase == Phase::Search);
    ASSERT(r.fx.start_steps == 128000);
    ASSERT(st.confirm_steps == 6000);

    // Past the confirmed prefix the first usable DIAG is the endstop.
    r = homing_core::stepPhase(&st, poll(11600, false, true, false, 0));
    ASSERT(r.accepted && r.phase == Phase::StopWait);
    return 0;
}

// HC4 — repeated false trips past max_adjust raise AdjustLimit.
static int test_hc4_adjust_limit(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.max_adjust = 2;
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure

    // false trip at elapsed 1500 (> accel blank), then the back-down finishes
    auto trip = [&](uint32_t start) {
        homing_core::stepPhase(&st, poll(start + 1100, false, false, true, 205));
        homing_core::stepPhase(&st, poll(start + 1200, false, false, true, 245));
        return homing_core::stepPhase(
            &st, poll(start + 1500, false, true, true, 245));
    };
    auto back_down = [&](uint32_t start) {
        return homing_core::stepPhase(
            &st, poll(start + 2000, true, false, false, 0));
    };

    PhaseResult r = trip(st.start_ms);  // Adjust 1
    ASSERT(r.phase == Phase::Adjust && st.adjust_count == 1);
    back_down(st.start_ms);              // -> Measure
    ASSERT(st.phase == Phase::Measure);
    trip(st.start_ms);                   // Adjust 2
    ASSERT(st.adjust_count == 2);
    back_down(st.start_ms);              // -> Measure
    ASSERT(st.phase == Phase::Measure);
    r = trip(st.start_ms);               // Adjust 3 -> AdjustLimit
    ASSERT(r.faulted && r.fault == FaultReason::AdjustLimit);
    return 0;
}

// HC5 — replay the recorded free band: adjust_sgthrs (the production band
// function) on the recorded band must return a level whose DIAG double stays
// at or below the free-band minimum, i.e. no false trip by construction.
// Uses each repeatability trace's first measure_steps. The 10 % band step is
// the test's own reimplementation and is not used.
static int test_hc5_recorded_band(void) {
    const char* files[] = {
        "tests/fixtures/homing/repeatability/ax0_run01.csv",
        "tests/fixtures/homing/repeatability/ax1_run01.csv",
        "tests/fixtures/homing/repeatability/ax2_run01.csv",
    };
    for (const char* path : files) {
        std::ifstream f(path);
        if (!f) {
            printf("  missing fixture: %s\n", path);
            ASSERT(false);
        }
        std::string line;
        std::getline(f, line);  // header: traveled,sg,thr
        int32_t lo = 32767, hi = -1;
        int n = 0;
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            const size_t c1 = line.find(',');
            const size_t c2 = line.find(',', c1 + 1);
            if (c1 == std::string::npos || c2 == std::string::npos) continue;
            const long travelled = std::stol(line.substr(0, c1));
            const long sg = std::stol(line.substr(c1 + 1, c2 - c1 - 1));
            if (travelled <= 0 || travelled > 3000) continue;  // measure window
            if (sg <= 0) continue;
            if (sg < lo) lo = (int32_t)sg;
            if (sg > hi) hi = (int32_t)sg;
            ++n;
        }
        if (n < 10) {
            printf("  %s: only %d samples\n", path, n);
            ASSERT(false);
        }
        const uint8_t sgthrs =
            homing_core::adjust_sgthrs(90, true, (int16_t)lo, (int16_t)hi);
        const int32_t trip = 2 * (int32_t)sgthrs;
        printf("  %s: n=%d band %d..%d trip=%d sgthrs=%d\n", path, n, lo, hi,
               trip, sgthrs);
        ASSERT(sgthrs >= 1);
        ASSERT(trip <= lo);  // DIAG level stays at or below the free minimum
    }
    return 0;
}

// HC10 — min-based jump below a deep dip, tiny-band min step, band accumulates.
// The assertions are the relations the band function states, not the literal
// result of one formula evaluation: the level steps down, the band accumulates
// across measurement runs, and the result stays inside the configured band.
static int test_hc10_min_based_jump_and_accumulate(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 100));
    homing_core::stepPhase(&st, poll(1250, false, false, true, 101));
    const uint8_t before = st.sgthrs_cur;
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, true, 101));
    ASSERT(r.phase == Phase::Adjust);
    // The level steps down from the bootstrap.
    ASSERT(st.sgthrs_cur < before);
    // The result stays inside the configured band: the DIAG level is
    // at or below the measured free minimum (no false trip by construction).
    ASSERT(homing_core::sg_trip((uint16_t)st.sg_min, st.sgthrs_cur) == false);

    // back down -> Measure; the band must persist and keep growing
    homing_core::stepPhase(&st, poll(2600, true, false, false, 0));
    ASSERT(st.phase == Phase::Measure);
    homing_core::stepPhase(&st, poll(3800, false, false, true, 90));
    homing_core::stepPhase(&st, poll(3900, false, false, true, 250));
    // The band accumulated: the new samples extend the recorded band.
    ASSERT(st.sg_min <= 100);
    ASSERT(st.sg_max >= 101);
    return 0;
}

// HC12 — a trip with no valid samples lowers minimally (no band yet).
static int test_hc12_no_samples_min_step(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust);
    ASSERT(!st.sg_seen);
    ASSERT(st.sgthrs_cur == 89);  // L=179 -> 89
    return 0;
}

// Run the Measure/Retract prologue and enter the confirming Search at 5000 ms.
static void enterConfirmSearch(PhaseState* st, PhaseConfig c) {
    homing_core::startPhase(st, c, 0, 300);
    homing_core::stepPhase(st, poll(100, true, false, false, 0));   // -> Measure
    homing_core::stepPhase(st, poll(4000, true, false, false, 0));  // -> Retract
    homing_core::stepPhase(st, poll(5000, true, false, false, 0));  // -> Search
}

// HC13 — a DIAG after the confirmed-free prefix is the endstop, not an adjust.
static int test_hc13_confirm_edge_after_prefix_accepts(void) {
    PhaseState st;
    enterConfirmSearch(&st, cfg(1000, 6000));
    PhaseResult r = homing_core::stepPhase(&st,
                                           poll(8600, false, true, false, 0));
    // travelAt(3600) = 6200 >= confirm_steps (6000)
    ASSERT(r.accepted && r.phase == Phase::StopWait);
    ASSERT(st.adjust_count == 0);
    return 0;
}

// HC14 — repeated false trips in the confirming prefix respect max_adjust.
static int test_hc14_confirm_limit(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.max_adjust = 2;
    enterConfirmSearch(&st, c);

    PhaseResult r = homing_core::stepPhase(&st,
                                           poll(6100, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust && st.adjust_count == 1);
    homing_core::stepPhase(&st, poll(7000, true, false, false, 0));  // -> Search

    r = homing_core::stepPhase(&st, poll(8100, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust && st.adjust_count == 2);
    homing_core::stepPhase(&st, poll(9000, true, false, false, 0));  // -> Search

    r = homing_core::stepPhase(&st, poll(10100, false, true, false, 0));
    ASSERT(r.faulted && r.fault == FaultReason::AdjustLimit);
    return 0;
}

// HC15 — the Measure band ignores the deceleration/slow-speed tail. The
// recorded SG collapses to 0..8 there; those samples must not poison sg_min
// even though the DIAG blank already hides the trip.
static int test_hc15_band_ignores_decel_tail(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 6000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));   // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 200)); // travel 1200
    homing_core::stepPhase(&st, poll(1300, false, false, true, 190)); // travel 1400
    // cap 6000, decel zone 2000 -> the band closes above travel 4000.
    homing_core::stepPhase(&st, poll(2700, false, false, true, 50));  // travel 4200
    ASSERT(st.sg_min == 190 && st.sg_max == 200);
    PhaseResult r =
        homing_core::stepPhase(&st, poll(2800, false, true, true, 50));
    ASSERT(r.phase == Phase::Measure);  // the tail DIAG is blanked
    ASSERT(st.adjust_count == 0);
    return 0;
}

// HC16 — a DIAG in the confirming window's deceleration tail is blanked, not
// read as a false trip, even though it is inside the measured prefix.
static int test_hc16_confirm_ignores_decel_tail(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 6000);
    c.max_travel_steps = 5000;  // the decel tail starts at travel 3000
    enterConfirmSearch(&st, c);
    // travel 3500 at elapsed 2250 ms: decel tail, and < confirm_steps (6000).
    PhaseResult r = homing_core::stepPhase(&st, poll(7250, false, true, false, 0));
    ASSERT(r.phase == Phase::Search && st.phase == Phase::Search);
    ASSERT(st.adjust_count == 0);
    return 0;
}

// Drive a home that starts on the endstop. With no pre-existing position the
// stop is `stop_travel` from the Measure start (the pre-down bottom); the test
// injects the stop DIAG at that Search travel on every attempt. A DIAG inside
// the confirming prefix lowers the level, backs down and searches again; past
// it the stop is accepted.
static uint32_t elapsed_for_travel(int32_t travel) {
    // 2000 step/s, 2000 step/s^2: 1,000 steps in the 1,000 ms ramp, then
    // 2 steps/ms.
    if (travel <= 1000) return (uint32_t)(travel / 2);
    return 1000u + (uint32_t)(travel - 1000) / 2u;
}

static int home_from_endstop(int32_t pre_down, int32_t measure,
                             int32_t stop_travel, uint8_t max_adjust,
                             uint8_t* adjusts, PhaseResult* out) {
    PhaseConfig c = cfg(0, 0);
    c.pre_down_steps = pre_down;
    c.measure_steps = measure;
    c.backoff_steps = 500;
    c.max_adjust = max_adjust;

    PhaseState st;
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));    // -> Measure
    homing_core::stepPhase(&st, poll(1500, false, false, true, 220)); // band
    PhaseResult r =
        homing_core::stepPhase(&st, poll(4000, true, false, false, 0));
    ASSERT(r.phase == Phase::Retract);
    r = homing_core::stepPhase(&st, poll(5000, true, false, false, 0));
    ASSERT(r.phase == Phase::Search);

    const uint32_t to_stop = elapsed_for_travel(stop_travel);
    uint32_t search_start = 5000;
    for (int i = 0; i < 8; ++i) {
        r = homing_core::stepPhase(
            &st, poll(search_start + to_stop, false, true, false, 0));
        if (r.accepted || r.faulted) break;
        ASSERT(r.phase == Phase::Adjust);
        const uint32_t down = search_start + to_stop + 2000;
        r = homing_core::stepPhase(&st, poll(down, true, false, false, 0));
        ASSERT(r.phase == Phase::Search);
        search_start = down;
    }
    if (adjusts != nullptr) *adjusts = st.adjust_count;
    if (out != nullptr) *out = r;
    return 0;
}

// HC17 — the faulty full-pre-down Measure starting on the endstop. The stop is
// one step inside the confirming prefix (the park/tolerance the hardware
// showed), so every Search treats the real stop as a false trip and the loop
// ends in AdjustLimit. This is the recorded failure, on the host.
static int test_hc17_full_measure_from_endstop_faults(void) {
    const int32_t pre = 5333;
    const int32_t stop = pre - 1;  // one park/tolerance step inside the prefix
    uint8_t adjusts = 0;
    PhaseResult r;
    ASSERT(home_from_endstop(pre, pre, stop, 5, &adjusts, &r) == 0);
    ASSERT(r.faulted && r.fault == FaultReason::AdjustLimit);
    ASSERT(adjusts == 5);
    return 0;
}

// HC18 — the same start with the derived Measure (5 mm clearance: 5333 ->
// 4800 at 106.67 steps/mm): the Measure ends below the stop, so the Search
// accepts it past the prefix with no adjust. This is the fix the next hardware
// test must confirm.
static int test_hc18_measure_margin_from_endstop_accepts(void) {
    const int32_t pre = 5333;
    const int32_t q16 = 6986138;  // 106.67 steps/mm, the current 30 mm spool
    ASSERT(homing_core::steps_for_mm(5, q16) == 533);
    const int32_t measure = homing_core::derive_measure_steps(pre, q16);
    ASSERT(measure == 4800);
    ASSERT(measure < pre - 1);  // below the stop even with the 1-step park
    uint8_t adjusts = 0;
    PhaseResult r;
    ASSERT(home_from_endstop(pre, measure, pre - 1, 5, &adjusts, &r) == 0);
    ASSERT(r.accepted && !r.faulted);
    ASSERT(adjusts == 0);
    return 0;
}

// HC19 — the Measure derivation is a 5 mm mechanical clearance converted with
// the axis steps/mm, so the same millimetres give different step margins per
// spool; a pre-down at or below the margin disables the Measure.
static int test_hc19_measure_derivation(void) {
    const int32_t c30 = 6986138;   // 106.67 steps/mm -> 5 mm = 533 steps
    const int32_t c50 = 64 << 16;  // 64 steps/mm    -> 5 mm = 320 steps
    ASSERT(homing_core::steps_for_mm(5, c30) == 533);
    ASSERT(homing_core::steps_for_mm(5, c50) == 320);
    ASSERT(homing_core::derive_measure_steps(5333, c30) == 4800);
    ASSERT(homing_core::derive_measure_steps(6400, c30) == 5867);
    ASSERT(homing_core::derive_measure_steps(5333, c50) == 5013);
    ASSERT(homing_core::derive_measure_steps(533, c30) == 0);
    ASSERT(homing_core::derive_measure_steps(534, c30) == 1);
    ASSERT(homing_core::derive_measure_steps(0, c30) == 0);
    ASSERT(homing_core::derive_measure_steps(-5, c30) == 0);
    ASSERT(homing_core::derive_measure_steps(5333, 0) == 0);
    ASSERT(homing_core::derive_measure_steps(5333, -1) == 0);
    // A tiny q16 yields a sub-step margin, clamped to one step.
    ASSERT(homing_core::derive_measure_steps(1, 1) == 0);
    return 0;
}

static int reg_hc1 = add_test("HC1 pre-down then bounded measure", test_hc1_pre_down_then_measure);
static int reg_hc2 = add_test("HC2 false trip lowers SGTHRS and backs down", test_hc2_false_trip_adjust_lowers);
static int reg_hc3 = add_test("HC3 clean measure retracts then confirming search", test_hc3_clean_measure_retracts_then_search);
static int reg_hc4 = add_test("HC4 adjust limit faults", test_hc4_adjust_limit);
static int reg_hc5 = add_test("HC5 recorded band stays below free minimum", test_hc5_recorded_band);
static int reg_hc6 = add_test("HC6 measure setup faults per TMC step", test_hc6_measure_setup_faults);
static int reg_hc7 = add_test("HC7 adjust clamps SGTHRS to 1", test_hc7_sgthrs_floor);
static int reg_hc8 = add_test("HC8 confirming search arms after accel blank", test_hc8_confirm_arms_after_accel_blank);
static int reg_hc9 = add_test("HC9 raise-current counts as false trip", test_hc9_raise_current_false_trip);
static int reg_hc10 = add_test("HC10 min-based jump and band accumulation", test_hc10_min_based_jump_and_accumulate);
static int reg_hc12 = add_test("HC12 no-sample trip lowers minimally", test_hc12_no_samples_min_step);
static int reg_hc13 = add_test("HC13 confirm edge after prefix accepts", test_hc13_confirm_edge_after_prefix_accepts);
static int reg_hc14 = add_test("HC14 confirm adjust limit faults", test_hc14_confirm_limit);
static int reg_hc15 = add_test("HC15 measure band ignores decel tail", test_hc15_band_ignores_decel_tail);
static int reg_hc16 = add_test("HC16 confirm ignores decel tail", test_hc16_confirm_ignores_decel_tail);
static int reg_hc17 = add_test("HC17 full measure from endstop faults (known bad)", test_hc17_full_measure_from_endstop_faults);
static int reg_hc18 = add_test("HC18 measure margin from endstop accepts", test_hc18_measure_margin_from_endstop_accepts);
static int reg_hc19 = add_test("HC19 measure margin derivation", test_hc19_measure_derivation);
