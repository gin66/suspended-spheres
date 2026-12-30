/* test_span_measure.cpp — lib/span_measure over the host BSP. */

#include <string.h>

#include "assert.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "test_list.h"

namespace {

constexpr uint32_t kPerTurn = 3200;  // 200 * 16 microsteps

void reset() {
    span_measure::cancel();  // return the module to Idle
    span_fake::reset();
}

// Start and advance through HomeA so the module is in the HomeB branch.
int reach_home_b() {
    if (!span_measure::start(0, 10)) return 1;
    span_fake::now_ms = 1000;
    span_measure::poll();  // HomeA -> HomeB
    if (span_fake::starts != 2) return 1;
    if (!span_fake::start_search_down) return 1;
    return 0;
}

}  // namespace

static int test_start_rejections(void) {
    reset();
    ASSERT(!span_measure::start(4, 10));  // axis out of range
    ASSERT(!span_measure::start(0, 0));   // zero turns

    ASSERT(span_measure::start(0, 10));
    ASSERT(!span_measure::start(0, 10));  // not idle
    span_measure::cancel();

    reset();
    span_fake::homing_busy = true;
    ASSERT(!span_measure::start(0, 10));
    span_fake::homing_busy = false;

    span_fake::ready[0] = false;
    ASSERT(!span_measure::start(0, 10));
    span_fake::ready[0] = true;

    span_fake::valid[0] = false;
    ASSERT(!span_measure::start(0, 10));
    span_fake::valid[0] = true;

    span_fake::running[0] = true;
    ASSERT(!span_measure::start(0, 10));
    span_fake::running[0] = false;

    span_fake::backoff = span_fake::predown;
    ASSERT(!span_measure::start(0, 10));
    ASSERT(span_fake::reports == 0);
    return 0;
}

static int test_start_clears_a_prior_fault(void) {
    reset();
    span_fake::faulted = true;
    ASSERT(span_measure::start(1, 10));
    ASSERT(span_fake::cancels == 1);
    ASSERT(span_fake::starts == 1);
    ASSERT(span_fake::start_axis == 1);
    ASSERT(!span_fake::start_search_down);  // HomeA searches up
    ASSERT(span_fake::start_cap == (int32_t)(10 * kPerTurn));
    ASSERT(span_measure::busy());
    return 0;
}

static int test_start_failure_reports(void) {
    reset();
    span_fake::start_ok = false;
    ASSERT(!span_measure::start(2, 5));
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::reports == 1);
    ASSERT(span_fake::rep_status == 1);
    ASSERT(span_fake::rep_axis == 2);
    return 0;
}

static int test_cap_floor_and_clamp(void) {
    reset();
    span_fake::micro[0] = 0;
    ASSERT(span_measure::start(0, 1));
    ASSERT(span_fake::start_cap == 400);
    span_measure::cancel();

    reset();
    span_fake::micro[0] = 65535;
    ASSERT(span_measure::start(0, 65535));
    ASSERT(span_fake::start_cap == 2000000000);
    return 0;
}

static int test_poll_idle_and_busy(void) {
    reset();
    span_measure::poll();  // idle
    ASSERT(span_fake::reports == 0);

    ASSERT(span_measure::start(0, 10));
    span_fake::homing_busy = true;
    span_fake::now_ms = 100;
    span_measure::poll();
    ASSERT(span_measure::busy());
    ASSERT(span_fake::reports == 0);
    return 0;
}

static int test_poll_faulted_finishes(void) {
    reset();
    ASSERT(span_measure::start(0, 10));
    span_fake::faulted = true;
    span_measure::poll();
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::rep_status == 1);
    return 0;
}

static int test_poll_timeout_cancels(void) {
    reset();
    ASSERT(span_measure::start(0, 10));
    span_fake::now_ms = 50000;  // cap 32000 -> timeout 46000
    span_measure::poll();
    ASSERT(span_fake::cancels == 1);
    ASSERT(span_fake::stops == 1);
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::rep_status == 1);
    return 0;
}

static int test_home_b_full_excursion(void) {
    reset();
    ASSERT(reach_home_b() == 0);
    /* The reverse home's search starts backoff below the top (the first
     * home's rest) and pre-downs pre_down along the search, so its accept
     * is N - backoff - pre_down. Feed N = 10 turns' worth. */
    span_fake::last_accept =
        (int32_t)(10 * kPerTurn - span_fake::predown - span_fake::backoff);
    span_fake::now_ms = 1000;
    span_measure::poll();  // HomeB branch -> fast down
    ASSERT(span_fake::span_sets == 0);
    ASSERT(span_fake::moves == 1);
    /* After the reverse home the axis is in the wind-up wrap: the fast drop
     * pays out (negative steps) from backoff to the bottom at N/2:
     * N/2 - backoff = 15900 steps downward... in software-negative steps. */
    ASSERT(span_fake::move_steps == -15900);
    ASSERT(span_fake::set_hz == 3000);   // 300 mm/s x 10.0 steps/mm
    ASSERT(span_fake::set_hz2 == 5000);  // 500 mm/s^2 x 10.0 steps/mm
    ASSERT(span_measure::busy());

    span_measure::poll();  // fast down done -> fast up
    ASSERT(span_fake::moves == 2);
    /* The bottom turnaround flips the wrap; the rise continues in the same
     * direction: N/2 - pre_down = 15950 steps. */
    ASSERT(span_fake::move_steps == -15950);
    ASSERT(span_fake::set_hz == 3000);
    ASSERT(span_measure::busy());

    span_measure::poll();  // fast up done -> final home
    ASSERT(span_fake::starts == 3);
    ASSERT(!span_fake::start_search_down);  // final home searches up
    ASSERT(span_measure::busy());

    span_measure::poll();  // final home done -> store and report
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::span_sets == 1);
    ASSERT(span_fake::span_axis == 0);
    ASSERT(span_fake::span_turns == 10);
    ASSERT(span_fake::rep_status == 0);
    ASSERT(span_fake::rep_turns == 1000);
    ASSERT(span_fake::rep_accept == (int32_t)(10 * kPerTurn));
    return 0;
}

static int test_home_b_zero_excursion(void) {
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = 0;
    span_fake::now_ms = 1000;
    span_measure::poll();
    ASSERT(span_fake::rep_status == 1);
    ASSERT(!span_measure::busy());
    return 0;
}

static int test_home_b_short_excursion(void) {
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = 100;
    span_fake::now_ms = 1000;
    span_measure::poll();  // fast down
    ASSERT(span_fake::moves == 1);
    span_measure::poll();  // fast up
    ASSERT(span_fake::moves == 2);
    span_measure::poll();  // final home
    ASSERT(span_fake::starts == 3);
    span_measure::poll();  // done
    ASSERT(span_fake::rep_status == 0);
    ASSERT(!span_measure::busy());
    return 0;
}

static int test_home_b_move_failure(void) {
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = (int32_t)(10 * kPerTurn);
    span_fake::move_ok = false;
    span_fake::now_ms = 1000;
    span_measure::poll();
    ASSERT(span_fake::moves == 1);
    ASSERT(span_fake::rep_status == 1);
    return 0;
}

/* A runaway measurement is a failure, not a clamped success: the search is
 * capped at the configured travel cap, so an accept larger than the cap is
 * not a stroke measurement and must not store a plausible-looking span. */
static int test_home_b_runaway_is_a_failure(void) {
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::micro[0] = 0;         // per_turn = 200 -> cap = 2000 steps
    span_fake::last_accept = 200000000;
    span_fake::now_ms = 1000;
    span_measure::poll();
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::rep_status == 1);
    ASSERT(span_fake::moves == 0);
    ASSERT(span_fake::span_sets == 0);
    return 0;
}

static int test_cancel(void) {
    reset();
    span_measure::cancel();  // idle: no report
    ASSERT(span_fake::reports == 0);

    ASSERT(span_measure::start(0, 10));
    span_measure::cancel();
    ASSERT(span_fake::cancels == 1);
    ASSERT(span_fake::stops == 1);
    ASSERT(span_fake::rep_status == 2);
    ASSERT(!span_measure::busy());
    return 0;
}

static int reg_sm1 = add_test("SM1", test_start_rejections);
static int reg_sm2 = add_test("SM2", test_start_clears_a_prior_fault);
static int reg_sm3 = add_test("SM3", test_start_failure_reports);
static int reg_sm4 = add_test("SM4", test_cap_floor_and_clamp);
static int reg_sm5 = add_test("SM5", test_poll_idle_and_busy);
static int reg_sm6 = add_test("SM6", test_poll_faulted_finishes);
static int reg_sm7 = add_test("SM7", test_poll_timeout_cancels);
static int reg_sm8 = add_test("SM8", test_home_b_full_excursion);
static int reg_sm9 = add_test("SM9", test_home_b_zero_excursion);
static int reg_sm10 = add_test("SM10", test_home_b_short_excursion);
static int reg_sm11 = add_test("SM11", test_home_b_move_failure);
static int reg_sm12 = add_test("SM12", test_home_b_runaway_is_a_failure);
static int reg_sm13 = add_test("SM13", test_cancel);

/* SM14 — report line formatting. */
static int test_format_report(void) {
    char out[64];
    uint32_t n = span_measure::format_report(2, 0, 1234, 5678, out, sizeof(out));
    ASSERT(strcmp(out, "span: axis 2 turns=12.34 accept=5678") == 0);
    ASSERT(n == strlen(out));

    // Fractional part is not zero-padded (existing bench output).
    span_measure::format_report(0, 0, 1205, -42, out, sizeof(out));
    ASSERT(strcmp(out, "span: axis 0 turns=12.5 accept=-42") == 0);

    span_measure::format_report(3, 0, 5, 0, out, sizeof(out));
    ASSERT(strcmp(out, "span: axis 3 turns=0.5 accept=0") == 0);

    span_measure::format_report(1, 1, 9999, 0, out, sizeof(out));
    ASSERT(strcmp(out, "span: axis 1 failed") == 0);

    // cap must hold the text plus the terminator.
    ASSERT(span_measure::format_report(2, 0, 1234, 5678, out, 10) == 0);
    ASSERT(out[0] == '\0');
    ASSERT(span_measure::format_report(2, 0, 1234, 5678, nullptr, 64) == 0);
    ASSERT(span_measure::format_report(2, 0, 1234, 5678, out, 0) == 0);
    return 0;
}

static int reg_sm14 = add_test("SM14", test_format_report);

/* The sequence is uniform on every axis: HomeA searches up, HomeB the
 * opposite winding (down) with the pre-down away from the top, and the
 * final home searches up again. A per-axis direction fact would be a wiring
 * sign; the only direction fact is the DIR-pin polarity, applied at the
 * stepper boundary. */
static int test_span_axis_direction(void) {
    reset();
    ASSERT(span_measure::start(0, 10));
    ASSERT(!span_fake::start_search_down);  // HomeA up
    ASSERT(!span_fake::start_cfg.pre_down_along_search);
    span_fake::now_ms = 1000;
    span_measure::poll();  // HomeA -> HomeB
    ASSERT(span_fake::starts == 2);
    ASSERT(span_fake::start_search_down);  // HomeB down
    ASSERT(span_fake::start_cfg.pre_down_along_search);
    span_fake::last_accept = (int32_t)(10 * kPerTurn - span_fake::predown);
    span_measure::poll();  // -> fast down
    span_measure::poll();  // -> fast up
    span_measure::poll();  // -> final home
    ASSERT(span_fake::starts == 3);
    ASSERT(!span_fake::start_search_down);  // FinalHome up
    span_measure::cancel();
    reset();
    return 0;
}
static int reg_axis_direction = add_test("span axis direction",
                                         test_span_axis_direction);

/* The sequence's turns come from a recorded AX2 accept. The record is
 * doc/bench/homing_repeatability/20261122/results.txt: the AX2 clean family
 * mean is N = 28.744 turns (nominal 3200 steps/turn at 16 microsteps). Feed
 * the matching HomeB accept and assert the reported turns are that record,
 * not a height model. */
static int test_span_sequence_recorded_ax2(void) {
    reset();
    const int32_t per_turn = (int32_t)kPerTurn;  // 200 * 16
    const int32_t recorded_x100 = 2874;          // 28.74 turns, results.txt
    const int32_t excursion = recorded_x100 * per_turn / 100;

    span_fake::predown = per_turn;
    span_fake::backoff = 2 * per_turn;
    ASSERT(span_measure::start(0, 40));
    ASSERT(!span_fake::start_search_down);   // HomeA searches up

    span_fake::now_ms = 1000;
    span_measure::poll();                         // HomeA -> HomeB
    ASSERT(span_fake::start_search_down);

    /* HomeB's search starts at the first home's backoff rest and pre-downs
     * along the search, so its accept is N - backoff - pre_down. Feed the
     * matching accept; the node adds both distances back to recover N. */
    span_fake::last_accept =
        excursion - span_fake::predown - span_fake::backoff;
    span_measure::poll();                         // HomeB -> fast down
    span_measure::poll();                         // fast down -> fast up
    span_measure::poll();                         // fast up -> final home
    ASSERT(span_fake::starts == 3);
    span_measure::poll();                         // final home done

    ASSERT(!span_measure::busy());
    ASSERT(span_fake::reports == 1);
    ASSERT(span_fake::rep_status == 0);
    ASSERT(span_fake::rep_turns == recorded_x100);
    ASSERT(span_fake::rep_accept == excursion);
    ASSERT(span_fake::span_sets == 1);
    ASSERT(span_fake::span_turns == 29);          // ceil(28.74)
    return 0;
}
static int reg_sequence_recorded =
    add_test("span sequence recorded AX2", test_span_sequence_recorded_ax2);

/* Every span home carries the full band-calibrated configuration. This is
 * the host guard against a search-only final phase: pre-down must be > 0. */
static int test_span_home_config(void) {
    reset();
    span_fake::predown = 3200;
    span_fake::backoff = 6400;
    ASSERT(span_measure::start(0, 10));
    homing_core::Config a = span_fake::start_cfg;
    ASSERT(a.pre_down_steps == 3200);
    ASSERT(a.backoff_steps == 6400);
    ASSERT(!a.use_span_cap);

    span_fake::now_ms = 1000;
    span_measure::poll();  /* HomeA -> HomeB */
    homing_core::Config b = span_fake::start_cfg;
    ASSERT(b.pre_down_steps == 3200);
    ASSERT(b.search_down == !a.search_down);
    ASSERT(b.pre_down_along_search);  /* reverse home: pre-down away from top */

    span_fake::last_accept = (int32_t)(10 * kPerTurn);
    span_measure::poll();  /* fast down */
    span_measure::poll();  /* fast up */
    span_measure::poll();  /* final home */
    homing_core::Config f = span_fake::start_cfg;
    ASSERT(f.pre_down_steps == 3200);
    ASSERT(f.backoff_steps == 6400);
    ASSERT(f.settle_ms == span_fake::settle_ms);
    ASSERT(!f.use_span_cap);
    ASSERT(!f.pre_down_along_search);  /* final home is normal */

    span_measure::poll();  /* done */
    ASSERT(span_fake::span_sets == 1);
    return 0;
}
static int reg_home_config = add_test("span home config", test_span_home_config);

/* The fast-move mm/s -> Hz conversion lives in the library, not the BSP. The
 * host test passes a known steps/mm Q16 and mm/s and asserts the Hz, including
 * the 1000 Hz floor. */
static int test_fast_speed_conversion(void) {
    ASSERT(span_measure::fast_speed_hz(655360, 300) == 3000u);   /* 10/mm */
    ASSERT(span_measure::fast_accel_hz2(655360, 500) == 5000u);
    ASSERT(span_measure::fast_speed_hz(655360, 100) == 1000u);   /* clamped */
    ASSERT(span_measure::fast_accel_hz2(655360, 100) == 1000u);  /* clamped */
    ASSERT(span_measure::fast_speed_hz(65536, 10) == 1000u);     /* floor */
    ASSERT(span_measure::fast_accel_hz2(65536, 10) == 1000u);    /* floor */
    return 0;
}
static int reg_fast_speed = add_test("fast move mm/s to Hz",
                                     test_fast_speed_conversion);

/* SM15 — the remaining phase edges: negative/short excursions, a running
 * generator at the fast phases, and a failed fast-up move. */
static int test_span_phase_edges(void) {
    // A running generator holds the phase at fast down and fast up.
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = 10 * (int32_t)kPerTurn;
    span_fake::now_ms = 1000;
    span_measure::poll();  // -> fast down
    ASSERT(span_fake::moves == 1);
    span_fake::running[0] = true;
    span_measure::poll();
    ASSERT(span_measure::busy());
    ASSERT(span_fake::moves == 1);
    span_fake::running[0] = false;
    span_measure::poll();  // -> fast up
    ASSERT(span_fake::moves == 2);
    span_fake::running[0] = true;
    span_measure::poll();
    ASSERT(span_measure::busy());
    ASSERT(span_fake::moves == 2);

    // A one-step excursion is too short: the fast drop has no remainder
    // (half < backoff), so the sequence fails instead of moving.
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::micro[0] = 0;  // 200 steps/turn
    span_fake::predown = 0;
    span_fake::last_accept = 1;
    span_fake::now_ms = 1000;
    span_measure::poll();
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::rep_status == 1);
    ASSERT(span_fake::moves == 0);

    // Backoff at least half the excursion: the fast drop has no remainder.
    reset();
    span_fake::predown = 400;
    span_fake::backoff = 800;
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = 1;
    span_fake::now_ms = 1000;
    span_measure::poll();
    ASSERT(!span_measure::busy());
    ASSERT(span_fake::rep_status == 1);
    ASSERT(span_fake::moves == 0);

    // The fast-up move itself can be refused.
    reset();
    ASSERT(reach_home_b() == 0);
    span_fake::last_accept = 10 * (int32_t)kPerTurn;
    span_fake::fail_move_at = 2;
    span_fake::now_ms = 1000;
    span_measure::poll();  // fast down move succeeds
    span_measure::poll();  // fast up move fails
    ASSERT(span_fake::rep_status == 1);
    return 0;
}
static int reg_phase_edges = add_test("span phase edges", test_span_phase_edges);
