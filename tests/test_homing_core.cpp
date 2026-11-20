/* test_homing_core.cpp — pure homing decision logic.
 *
 * Regression: a queued FastAccelStepper move can report isRunning() == false
 * before it starts. The core therefore has no running input and faults only
 * when commanded travel reaches the cap or stops advancing entirely.
 */

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

using homing_core::Action;

static homing_core::Params params() {
    homing_core::Params p;
    p.min_travel_steps = 4000;
    p.max_travel_steps = 51200;
    p.timeout_ms = 90000;
    p.stall_hold_ms = 40;
    p.immediate_hold_ms = 500;
    p.min_free_ms = 1000;
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1200;
    return p;
}

static Action step(homing_core::State* s, uint32_t t, int32_t traveled,
                   bool diag, uint16_t ma = 100, uint16_t run_ma = 300) {
    return homing_core::step(params(), s, t, t, traveled, diag, ma, run_ma);
}

static int test_hc1_free_run_continues(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 2000; ++t) {
        ASSERT(step(&s, t, (int32_t)(t * 4), false) == Action::Continue);
    }
    return 0;
}

static int test_hc2_no_progress_faults_late_not_early(void) {
    /* A move that has not started is not "ended" after 250 ms. It faults only
       after the progress timeout, and the finite move still bounds travel. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 500; ++t) {
        ASSERT(step(&s, t, 0, false) == Action::Continue);
    }
    ASSERT(step(&s, 2001, 0, false) == Action::FaultNoProgress);
    return 0;
}

static int test_hc3_progress_then_stop(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 100; ++t) {
        ASSERT(step(&s, t, (int32_t)t, false) == Action::Continue);
    }
    for (uint32_t t = 101; t <= 2100; ++t) {
        ASSERT(step(&s, t, 100, false) == Action::Continue);
    }
    ASSERT(step(&s, 2101, 100, false) == Action::FaultNoProgress);
    return 0;
}

static int test_hc4_travel_limit(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    ASSERT(step(&s, 10, 51200, false) == Action::FaultTravel);
    return 0;
}

static int test_hc5_timeout(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    homing_core::Params p = params();
    ASSERT(homing_core::step(p, &s, 90001, 90001, 1000, false, 100, 300) ==
           Action::FaultTimeout);
    return 0;
}

static int test_hc6_accept_after_free_and_travel(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, (int32_t)(t * 4), false) == Action::Continue);
    }
    Action a = Action::Continue;
    for (uint32_t t = 1201; t <= 1250; ++t) {
        a = step(&s, t, 5000, true);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc7_short_diag_ignored(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, 5000, false) == Action::Continue);
    }
    for (uint32_t t = 1201; t <= 1220; ++t) {
        ASSERT(step(&s, t, 5000, true) == Action::Continue);
    }
    ASSERT(step(&s, 1221, 5000, false) == Action::Continue);
    return 0;
}

static int test_hc8_early_diag_raises_current(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    Action a = Action::Continue;
    for (uint32_t t = 1; t <= 600; ++t) {
        a = step(&s, t, 0, true, 100, 300);
    }
    ASSERT(a == Action::RaiseCurrent);
    ASSERT(s.free_ms == 0);
    return 0;
}

static int test_hc9_early_diag_at_run_current_accepts(void) {
    /* Starting on the top stop is a valid reference for the doubled drive:
       a sustained stall present from the start is the stop, not a fault. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    Action a = Action::Continue;
    for (uint32_t t = 1; t <= 600; ++t) {
        a = step(&s, t, 0, true, 300, 300);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc15_intermittent_start_stall_accepts(void) {
    /* The stop SG is not bit-perfect; a sustained majority is enough. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    Action a = Action::Continue;
    for (uint32_t t = 1; t <= 640; ++t) {
        const bool diag = ((t / 20u) % 5u) < 3u; /* 60 % duty */
        a = step(&s, t, 0, diag, 300, 300);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc17_stall_below_min_travel_after_free_accepts(void) {
    /* Close to the top: the axis runs free for >1 s, then meets the stop
       before the old five-turn minimum. It must accept, not grind. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, 100, false) == Action::Continue);
    }
    Action a = Action::Continue;
    for (uint32_t t = 1201; t <= 1250; ++t) {
        a = step(&s, t, 100, true, 300, 300);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc16_brief_start_stall_is_not_a_stop(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    Action a = Action::Continue;
    for (uint32_t t = 1; t <= 600; ++t) {
        const bool diag = ((t / 20u) % 10u) < 3u; /* 30 % duty */
        a = step(&s, t, 0, diag, 300, 300);
    }
    ASSERT(a != Action::Accept);
    return 0;
}

static int test_hc18_single_late_sample_is_not_a_stop(void) {
    /* One stray SG sample must not latch the reference. The production hold
       is 150 ms, i.e. seven 20 ms reads; a single sample is noise. */
    homing_core::Params p = params();
    p.stall_hold_ms = 150;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(homing_core::step(p, &s, t, t, 5000, false, 300, 300) ==
               Action::Continue);
    }
    ASSERT(homing_core::step(p, &s, 1220, 1220, 5000, true, 300, 300) ==
           Action::Continue);
    ASSERT(homing_core::step(p, &s, 1240, 1240, 5000, false, 300, 300) ==
           Action::Continue);
    return 0;
}

static int test_hc19_sustained_late_stall_accepts(void) {
    homing_core::Params p = params();
    p.stall_hold_ms = 150;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(homing_core::step(p, &s, t, t, 5000, false, 300, 300) ==
               Action::Continue);
    }
    Action a = Action::Continue;
    for (uint32_t t = 1201; t <= 1400; ++t) {
        a = homing_core::step(p, &s, t, t, 5000, true, 300, 300);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc10_free_time_only_while_diag_low(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 300; ++t) {
        ASSERT(step(&s, t, 5000, false) == Action::Continue);
    }
    ASSERT(s.free_ms >= 299);
    const uint32_t free_before = s.free_ms;
    for (uint32_t t = 301; t <= 340; ++t) {
        (void)step(&s, t, 5000, true);
    }
    ASSERT(s.free_ms == free_before);
    return 0;
}

static int test_hc11_brief_stop_is_not_a_fault(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    ASSERT(step(&s, 1, 1000, false) == Action::Continue);
    ASSERT(step(&s, 1000, 1000, false) == Action::Continue);
    ASSERT(step(&s, 1500, 1001, false) == Action::Continue);
    return 0;
}

static int test_hc12_decel_zone_ignores_diag(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, (int32_t)(t * 4), false) == Action::Continue);
    }
    /* max 51200 - 1200 = 50000; 51000 is inside the deceleration tail. */
    Action a = Action::Continue;
    for (uint32_t t = 1201; t <= 1300; ++t) {
        a = step(&s, t, 51000, true);
    }
    ASSERT(a == Action::Continue);
    return 0;
}


static int test_hc22_adaptive_sgthrs(void) {
    /* 20 % of the measured span below the free minimum; the threshold is
       2*SGTHRS. AX0 214..252 -> 208; AX2 58..92 -> 52. */
    ASSERT(homing_core::adaptive_sgthrs(214, 252) == 104);
    ASSERT(homing_core::adaptive_sgthrs(58, 92) == 26);
    ASSERT(homing_core::adaptive_sgthrs(2, 10) == 1);
    ASSERT(homing_core::adaptive_sgthrs(100, 100) == 0);
    ASSERT(homing_core::adaptive_sgthrs(0, 0) == 0);
    return 0;
}

static int test_hc20_settle_ignores_diag(void) {
    /* DIAG is not usable until the search has covered settle_steps: the
       acceleration ramp can look like a stall. */
    homing_core::Params p = params();
    p.settle_steps = 2000;
    p.stall_hold_ms = 10;
    p.min_free_ms = 0;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1900; ++t) {
        ASSERT(homing_core::step(p, &s, t, t, (int32_t)t, true, 300, 300) ==
               Action::Continue);
    }
    Action a = Action::Continue;
    for (uint32_t t = 2001; t <= 2050; ++t) {
        a = homing_core::step(p, &s, t, t, 2500, true, 300, 300);
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int test_hc21_ten_ms_hold(void) {
    /* A 1 ms DIAG spike is rejected; a 20 ms stall is accepted after 10 ms. */
    homing_core::Params p = params();
    p.stall_hold_ms = 10;
    p.settle_steps = 0;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(homing_core::step(p, &s, t, t, 5000, false, 300, 300) ==
               Action::Continue);
    }
    ASSERT(homing_core::step(p, &s, 1220, 1220, 5000, true, 300, 300) ==
           Action::Continue);
    ASSERT(homing_core::step(p, &s, 1221, 1221, 5000, false, 300, 300) ==
           Action::Continue);
    Action a = Action::Continue;
    for (uint32_t t = 1300; t <= 1330; ++t) {
        a = homing_core::step(p, &s, t, t, 5000, true, 300, 300);
        if (t < 1310) {
            ASSERT(a == Action::Continue);
        }
    }
    ASSERT(a == Action::Accept);
    return 0;
}

static int reg_hc1 = add_test("HC1", test_hc1_free_run_continues);
static int reg_hc2 = add_test("HC2", test_hc2_no_progress_faults_late_not_early);
static int reg_hc3 = add_test("HC3", test_hc3_progress_then_stop);
static int reg_hc4 = add_test("HC4", test_hc4_travel_limit);
static int reg_hc5 = add_test("HC5", test_hc5_timeout);
static int reg_hc6 = add_test("HC6", test_hc6_accept_after_free_and_travel);
static int reg_hc7 = add_test("HC7", test_hc7_short_diag_ignored);
static int reg_hc8 = add_test("HC8", test_hc8_early_diag_raises_current);
static int reg_hc9 = add_test("HC9", test_hc9_early_diag_at_run_current_accepts);
static int reg_hc10 = add_test("HC10", test_hc10_free_time_only_while_diag_low);
static int reg_hc15 = add_test("HC15", test_hc15_intermittent_start_stall_accepts);
static int reg_hc16 = add_test("HC16", test_hc16_brief_start_stall_is_not_a_stop);
static int reg_hc17 = add_test("HC17", test_hc17_stall_below_min_travel_after_free_accepts);
static int reg_hc18 = add_test("HC18", test_hc18_single_late_sample_is_not_a_stop);
static int reg_hc19 = add_test("HC19", test_hc19_sustained_late_stall_accepts);
static int reg_hc11 = add_test("HC11", test_hc11_brief_stop_is_not_a_fault);
static int reg_hc12 = add_test("HC12", test_hc12_decel_zone_ignores_diag);
static int reg_hc20 = add_test("HC20", test_hc20_settle_ignores_diag);
static int reg_hc22 = add_test("HC22", test_hc22_adaptive_sgthrs);
static int reg_hc21 = add_test("HC21", test_hc21_ten_ms_hold);

static int test_hc13_travel_at(void) {
    /* 1000 step/s, 500 step/s^2: 2 s to speed, 1000 steps during the ramp. */
    ASSERT(homing_core::travelAt(0, 1000, 500, 59200) == 0);
    ASSERT(homing_core::travelAt(1000, 1000, 500, 59200) == 250);
    ASSERT(homing_core::travelAt(2000, 1000, 500, 59200) == 1000);
    ASSERT(homing_core::travelAt(3000, 1000, 500, 59200) == 2000);
    ASSERT(homing_core::travelAt(600000, 1000, 500, 59200) == 59200);
    ASSERT(homing_core::travelAt(1000, 1000, 500, 100) == 100);
    ASSERT(homing_core::travelAt(1000, 0, 500, 59200) == 0);
    return 0;
}

static int reg_hc13 = add_test("HC13", test_hc13_travel_at);
