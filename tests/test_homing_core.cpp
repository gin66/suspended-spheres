/* test_homing_core.cpp — pure homing decision logic.
 *
 * Regression: a queued FastAccelStepper move can report isRunning() == false
 * before it starts. The core therefore has no running input and faults only
 * when commanded travel reaches the cap or stops advancing entirely.
 *
 * The stop is the first usable DIAG edge after the acceleration blank and the
 * settle window: no hold, no duty count.
 */

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

using homing_core::Action;

static homing_core::Params params() {
    homing_core::Params p;
    p.max_travel_steps = 51200;
    p.timeout_ms = 90000;
    p.accel_blank_ms = 0;
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1200;
    return p;
}

static Action step(homing_core::State* s, uint32_t t, int32_t traveled,
                   bool diag, uint16_t ma = 100, uint16_t run_ma = 300) {
    return homing_core::evaluate(params(), s, t, t, traveled, diag, ma, run_ma);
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
    ASSERT(homing_core::evaluate(p, &s, 90001, 90001, 1000, false, 100, 300) ==
           Action::FaultTimeout);
    return 0;
}

static int test_hc6_first_edge_accepts(void) {
    /* The accept is the first usable DIAG edge, not a sustained level. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, (int32_t)(t * 4), false, 300, 300) ==
               Action::Continue);
    }
    ASSERT(step(&s, 1201, 5000, true, 300, 300) == Action::Accept);
    return 0;
}

static int test_hc7_single_sample_accepts(void) {
    /* One edge is enough; there is no hold to wait out. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, 5000, false, 300, 300) == Action::Continue);
    }
    ASSERT(step(&s, 1220, 5000, true, 300, 300) == Action::Accept);
    return 0;
}

static int test_hc8_early_diag_raises_current(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    ASSERT(step(&s, 1, 100, true, 100, 300) == Action::RaiseCurrent);
    return 0;
}

static int test_hc9_early_diag_at_run_current_accepts(void) {
    /* Starting on the top stop is a valid reference for the doubled drive:
       a DIAG present from the start is the stop, not a fault. */
    homing_core::State s;
    homing_core::reset(&s, 0);
    ASSERT(step(&s, 1, 100, true, 300, 300) == Action::Accept);
    return 0;
}

static int test_hc10_accel_blank_ignores_diag(void) {
    /* DIAG during the acceleration ramp is not a stop. */
    homing_core::Params p = params();
    p.accel_blank_ms = 1000;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 999; ++t) {
        ASSERT(homing_core::evaluate(p, &s, t, t, 5000, true, 300, 300) ==
               Action::Continue);
    }
    ASSERT(homing_core::evaluate(p, &s, 1000, 1000, 5000, true, 300, 300) ==
           Action::Accept);
    return 0;
}

static int test_hc11_settle_ignores_diag(void) {
    /* DIAG is not usable until the search has covered settle_steps. */
    homing_core::Params p = params();
    p.settle_steps = 2000;
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1900; ++t) {
        ASSERT(homing_core::evaluate(p, &s, t, t, (int32_t)t, true, 300, 300) ==
               Action::Continue);
    }
    ASSERT(homing_core::evaluate(p, &s, 2000, 2000, 2000, true, 300, 300) ==
           Action::Accept);
    return 0;
}

static int test_hc12_decel_zone_ignores_diag(void) {
    homing_core::State s;
    homing_core::reset(&s, 0);
    for (uint32_t t = 1; t <= 1200; ++t) {
        ASSERT(step(&s, t, (int32_t)(t * 4), false, 300, 300) ==
               Action::Continue);
    }
    /* max 51200 - 1200 = 50000; 51000 is inside the deceleration tail. */
    ASSERT(step(&s, 1300, 51000, true, 300, 300) == Action::Continue);
    return 0;
}

static int test_hc22_adaptive_sgthrs(void) {
    /* DIAG threshold = 2*SGTHRS is half the free mean. Recorded free means
       AX0/AX1/AX2 are 226/180/103. */
    ASSERT(homing_core::adaptive_sgthrs_free_mean(226) == 57);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(180) == 45);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(103) == 26);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(4) == 1);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(3) == 0);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(0) == 0);
    ASSERT(homing_core::adaptive_sgthrs_free_mean(2000) == 255);
    return 0;
}

static int reg_hc1 = add_test("HC1", test_hc1_free_run_continues);
static int reg_hc2 = add_test("HC2", test_hc2_no_progress_faults_late_not_early);
static int reg_hc3 = add_test("HC3", test_hc3_progress_then_stop);
static int reg_hc4 = add_test("HC4", test_hc4_travel_limit);
static int reg_hc5 = add_test("HC5", test_hc5_timeout);
static int reg_hc6 = add_test("HC6", test_hc6_first_edge_accepts);
static int reg_hc7 = add_test("HC7", test_hc7_single_sample_accepts);
static int reg_hc8 = add_test("HC8", test_hc8_early_diag_raises_current);
static int reg_hc9 = add_test("HC9", test_hc9_early_diag_at_run_current_accepts);
static int reg_hc10 = add_test("HC10", test_hc10_accel_blank_ignores_diag);
static int reg_hc11 = add_test("HC11", test_hc11_settle_ignores_diag);
static int reg_hc12 = add_test("HC12", test_hc12_decel_zone_ignores_diag);
static int reg_hc22 = add_test("HC22", test_hc22_adaptive_sgthrs);

static int test_hc13_travel_at(void) {
    /* 1000 step/s, 500 step/s^2: 2 s to speed, 1000 steps during the ramp. */
    ASSERT(homing_core::travelAt(0, 1000, 500, 59200) == 0);
    ASSERT(homing_core::travelAt(1000, 1000, 500, 59200) == 250);
    ASSERT(homing_core::travelAt(2000, 1000, 500, 59200) == 1000);
    ASSERT(homing_core::travelAt(3000, 1000, 500, 59200) == 2000);
    ASSERT(homing_core::travelAt(600000, 1000, 500, 59200) == 59200);
    ASSERT(homing_core::travelAt(1000, 1000, 500, 100) == 100);
    ASSERT(homing_core::travelAt(1000, 0, 500, 59200) == 0);
    ASSERT(homing_core::travelAt(1000, 1000, 0, 59200) == 0);
    ASSERT(homing_core::travelAt(1000, 1000, 500, 0) == 0);
    return 0;
}

static int reg_hc13 = add_test("HC13", test_hc13_travel_at);

/* HC14 — derived homing geometry. q16 = 65536 is 1 step/mm. */
static int test_hc14_geometry(void) {
    ASSERT(homing_core::steps_for_mm(50, 65536) == 50);
    ASSERT(homing_core::steps_for_mm(1, 32768) == 1);   // rounds up
    ASSERT(homing_core::steps_for_mm(1, 1) == 0);       // rounds down
    ASSERT(homing_core::steps_for_mm(0, 65536) == 0);

    ASSERT(homing_core::derive_pre_down_steps(-1, 65536) == 50);
    ASSERT(homing_core::derive_pre_down_steps(0, 65536) == 0);
    ASSERT(homing_core::derive_pre_down_steps(7, 65536) == 7);

    ASSERT(homing_core::derive_backoff_steps(-1, 65536) == 60);
    ASSERT(homing_core::derive_backoff_steps(0, 65536) == 60);
    ASSERT(homing_core::derive_backoff_steps(9, 65536) == 9);

    ASSERT(homing_core::derive_settle_steps(-1, 65536) == 40);
    ASSERT(homing_core::derive_settle_steps(0, 65536) == 0);
    ASSERT(homing_core::derive_settle_steps(3, 65536) == 3);

    ASSERT(homing_core::settle_blank_steps(2000) == 40);
    ASSERT(homing_core::settle_blank_steps(0) == 0);

    /* 1 step/mm: 2 × 3 m of thread is 6000 steps. An explicit cap is kept.
     * 1668861 is the 40 mm drum at 1/16 (3200 steps / 125.7 mm): the same
     * 6000 mm of thread is 152789 steps, which is 2 × 3 m / C × 200 × 16. */
    ASSERT(homing_core::derive_max_travel_steps(0, 65536) == 6000);
    ASSERT(homing_core::derive_max_travel_steps(-1, 65536) == 6000);
    ASSERT(homing_core::derive_max_travel_steps(42, 65536) == 42);
    ASSERT(homing_core::derive_max_travel_steps(0, 0) == 0);
    ASSERT(homing_core::derive_max_travel_steps(0, 1668861) == 152789);
    return 0;
}

static int reg_hc14 = add_test("HC14", test_hc14_geometry);

/* HC15 — per-axis span store bounds. */
static int test_hc15_span_store(void) {
    homing_core::SpanStore s;
    for (uint8_t a = 0; a < homing_core::kMaxAxes; ++a) {
        ASSERT(homing_core::span_turns(&s, a) == 0);
    }
    ASSERT(homing_core::set_span_turns(&s, 0, 12));
    ASSERT(homing_core::set_span_turns(&s, 3, 400));
    ASSERT(homing_core::span_turns(&s, 0) == 12);
    ASSERT(homing_core::span_turns(&s, 3) == 400);
    ASSERT(homing_core::span_turns(&s, 1) == 0);
    ASSERT(!homing_core::set_span_turns(&s, homing_core::kMaxAxes, 1));
    ASSERT(homing_core::span_turns(&s, homing_core::kMaxAxes) == 0);
    ASSERT(!homing_core::set_span_turns(nullptr, 0, 1));
    ASSERT(homing_core::span_turns(nullptr, 0) == 0);
    return 0;
}

static int reg_hc15 = add_test("HC15", test_hc15_span_store);

/* HC16 — adaptive SGTHRS write backoff gate. */
static int test_hc16_sg_write_gate(void) {
    homing_core::SgWriteGate g;
    ASSERT(homing_core::sg_write_allowed(g, 0));
    homing_core::sg_write_record(&g, false, 100);
    ASSERT(!homing_core::sg_write_allowed(g, 1099));
    ASSERT(homing_core::sg_write_allowed(g, 1100));
    homing_core::sg_write_record(&g, true, 5000);
    ASSERT(!homing_core::sg_write_allowed(g, 5999));
    ASSERT(homing_core::sg_write_allowed(g, 6000));
    homing_core::sg_write_record(nullptr, true, 0);  // null guard
    return 0;
}
static int reg_hc16 = add_test("HC16", test_hc16_sg_write_gate);
