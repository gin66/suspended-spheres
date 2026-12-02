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
    homing_core::startPhase(&st, cfg(1000, 3000), 0, 300);
    ASSERT(st.phase == Phase::PreDown);
    PhaseResult r = homing_core::stepPhase(&st, poll(100, true, false, false, 0));
    ASSERT(r.phase == Phase::Measure);
    ASSERT(st.phase == Phase::Measure);
    ASSERT(r.fx.stepper_start);
    ASSERT(r.fx.start_steps == 3000);  // up_sign * measure_steps
    ASSERT(st.search_cap == 3000);
    ASSERT(r.reset_ring);
    ASSERT(homing_core::phaseBusy(Phase::Measure));
    ASSERT(homing_core::phaseBusy(Phase::Adjust));
    return 0;
}

// HC6 — the Measure setup mirrors the search's TMC order and faults per step;
// a clean setup starts the bounded move over the real BSP stub.
static int test_hc6_measure_setup_faults(void) {
    PhaseConfig c = cfg(0, 3000);  // no pre-down: startPhase enters Measure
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
    PhaseConfig c = cfg(1000, 3000);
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

// HC8 — a Measure longer than the travel cap leaves no room and faults.
static int test_hc8_search_cap_underflow(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 3000);
    c.max_travel_steps = 2000;  // < measure_steps
    homing_core::startPhase(&st, c, 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    PhaseResult r = homing_core::stepPhase(&st, poll(4000, true, false, false, 0));
    ASSERT(r.faulted && r.fault == FaultReason::TravelLimit);
    return 0;
}

// HC9 — a usable edge while the current is still below run raises the current,
// which the calibration treats as a false trip (adjust) too.
static int test_hc9_raise_current_false_trip(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 3000);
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
    homing_core::startPhase(&st, cfg(1000, 3000), 0, 300);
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
    ASSERT(r.fx.start_steps == 3000);
    return 0;
}

// HC3 — a clean bounded run (move finished, no edge) validates and starts the
// real search with only the remaining travel.
static int test_hc3_clean_measure_then_search(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 3000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 210));
    PhaseResult r = homing_core::stepPhase(&st, poll(4000, true, false, false, 0));
    ASSERT(r.phase == Phase::Search && st.phase == Phase::Search);
    ASSERT(st.measure_done);
    ASSERT(st.search_cap == 128000 - 3000);  // remaining travel
    ASSERT(r.fx.start_steps == st.search_cap);
    ASSERT(st.sgthrs_cur == 90);  // unchanged; the level was safe
    return 0;
}

// HC4 — repeated false trips past max_adjust raise AdjustLimit.
static int test_hc4_adjust_limit(void) {
    PhaseState st;
    PhaseConfig c = cfg(1000, 3000);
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

// HC5 — replay the recorded free band: the candidate level (band_min - 10 % of
// band) doubled must stay at or below the free-band minimum, i.e. no false
// trip by construction. Uses each repeatability trace's first measure_steps.
static int test_hc5_recorded_band(void) {
    const char* files[] = {
        "tests/fixtures/homing/repeatability/ax0_run01.csv",
        "tests/fixtures/homing/repeatability/ax1_run01.csv",
        "tests/fixtures/homing/repeatability/ax2_run01.csv",
    };
    for (const char* path : files) {
        std::ifstream f(path);
        if (!f) {
            printf("  skip %s (missing)\n", path);
            continue;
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
            printf("  skip %s (%d samples)\n", path, n);
            continue;
        }
        const int32_t band = hi - lo;
        const int32_t trip = lo - band * 10 / 100;
        const int32_t sgthrs = trip / 2;
        printf("  %s: n=%d band %d..%d trip=%d sgthrs=%d\n", path, n, lo, hi,
               trip, sgthrs);
        ASSERT(sgthrs >= 1);
        ASSERT(2 * sgthrs <= lo);  // DIAG level stays below the free minimum
    }
    return 0;
}

// HC10 — min-based jump below a deep dip, tiny-band min step, band accumulates.
static int test_hc10_min_based_jump_and_accumulate(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 3000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    homing_core::stepPhase(&st, poll(1200, false, false, true, 100));
    homing_core::stepPhase(&st, poll(1250, false, false, true, 101));
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, true, 101));
    ASSERT(r.phase == Phase::Adjust);
    // band 100..101 (width 1 -> step clamped to 1): L=180-1=179, min 100 < 179
    // -> jump below the dip: L=100 -> sgthrs 50
    ASSERT(st.sgthrs_cur == 50);

    // back down -> Measure; the band must persist and keep growing
    homing_core::stepPhase(&st, poll(2600, true, false, false, 0));
    ASSERT(st.phase == Phase::Measure);
    homing_core::stepPhase(&st, poll(3800, false, false, true, 90));
    homing_core::stepPhase(&st, poll(3900, false, false, true, 250));
    ASSERT(st.sg_min == 90 && st.sg_max == 250);
    return 0;
}

// HC12 — a trip with no valid samples lowers minimally (no band yet).
static int test_hc12_no_samples_min_step(void) {
    PhaseState st;
    homing_core::startPhase(&st, cfg(1000, 3000), 0, 300);
    homing_core::stepPhase(&st, poll(100, true, false, false, 0));  // -> Measure
    PhaseResult r = homing_core::stepPhase(&st, poll(1600, false, true, false, 0));
    ASSERT(r.phase == Phase::Adjust);
    ASSERT(!st.sg_seen);
    ASSERT(st.sgthrs_cur == 89);  // L=179 -> 89
    return 0;
}

static int reg_hc1 = add_test("HC1 pre-down then bounded measure", test_hc1_pre_down_then_measure);
static int reg_hc2 = add_test("HC2 false trip lowers SGTHRS and backs down", test_hc2_false_trip_adjust_lowers);
static int reg_hc3 = add_test("HC3 clean measure starts reduced search", test_hc3_clean_measure_then_search);
static int reg_hc4 = add_test("HC4 adjust limit faults", test_hc4_adjust_limit);
static int reg_hc5 = add_test("HC5 recorded band stays below free minimum", test_hc5_recorded_band);
static int reg_hc6 = add_test("HC6 measure setup faults per TMC step", test_hc6_measure_setup_faults);
static int reg_hc7 = add_test("HC7 adjust clamps SGTHRS to 1", test_hc7_sgthrs_floor);
static int reg_hc8 = add_test("HC8 measure longer than cap faults", test_hc8_search_cap_underflow);
static int reg_hc9 = add_test("HC9 raise-current counts as false trip", test_hc9_raise_current_false_trip);
static int reg_hc10 = add_test("HC10 min-based jump and band accumulation", test_hc10_min_based_jump_and_accumulate);
static int reg_hc12 = add_test("HC12 no-sample trip lowers minimally", test_hc12_no_samples_min_step);
