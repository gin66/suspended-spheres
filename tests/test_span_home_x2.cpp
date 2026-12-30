/* test_span_home_x2.cpp — HOME x2 on the simulated motor.
 *
 * The shaft count is the world's, not the firmware counter. The travel
 * between the two meetings of the one upper endstop is 80000 motor steps;
 * the fully unwound turnaround sits at 40000 and is not a stop. 0 and 80000
 * are the two ways of meeting the upper endstop. A shaft that runs far past
 * either meeting is the motor still winding into that endstop.
 *
 * The world is the corrected mechanism: the upper endstop is the only
 * StallGuard reference, the reverse home accepts at the same stop after the
 * full excursion, and the fast moves of the double home must stay inside the
 * measured stroke. The pump order mirrors fly_iterate: homing::poll, then
 * span_measure::poll. The start call is the one the bench `span run` console
 * command makes.
 */

#include "assert.h"
#include "homing.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "span_world.h"
#include "test_list.h"

#include <stdio.h>
#include <stdlib.h>

namespace {

constexpr int32_t kSpan = 80000;            // top-to-top travel, motor steps
constexpr int32_t kBackoffSteps = 600;      // 60 mm at 10 steps/mm
// Homing accepts press the endstop briefly. A search that meets the stop
// inside the acceleration blank is accepted by the held level only after the
// blank opens, which presses at most the blank's travel (~1040 steps at
// 2000 step/s). A fast move that presses more than this is the runaway this
// test exists for.
constexpr int32_t kRunOn = 1200;

int run_double_home(uint16_t max_turns, int32_t start_pos) {
    span_measure::cancel();  // clean slate if a previous case failed midway
    span_fake::world_mode = true;
    span_world::Config cfg;
    cfg.stroke = kSpan;
    cfg.start_pos = start_pos;
    span_world::reset(cfg);
    const bool started = span_measure::start(0, max_turns);
    const uint32_t limit_ms = 900000;  // generous: homes dwell and crawl
    while (span_measure::busy() && span_world::now_ms() < limit_ms) {
        span_world::tick(5);
        homing::poll(span_world::ctrl(), span_world::ops(),
                     span_world::now_ms());
        span_measure::poll();
    }
    const bool done = !span_measure::busy();
    if (getenv("SPAN_WORLD_DEBUG") != nullptr) {
        printf("span_world: done=%d report status=%u turns_x100=%u "
               "accept=%d slams=%d contacts=%d weight=%d wrap=%d shaft=%d "
               "shaft_min=%d shaft_max=%d\n",
               done ? 1 : 0,
               static_cast<unsigned>(span_world::report().status),
               static_cast<unsigned>(span_world::report().turns_x100),
               span_world::report().accept_steps, span_world::slam_count(),
               span_world::contact_count(), span_world::track_pos(0),
               span_world::wrap_pos(0), span_world::shaft_pos(0),
               span_world::shaft_min(0), span_world::shaft_max(0));
        for (int i = 0; i < span_world::press_count(); ++i) {
            const span_world::Press& p = span_world::press_at(i);
            printf("span_world: press[%d] %s side=%d shaft=%d "
                   "pressed=%d shaft_end=%d\n",
                   i, p.fast ? "fast" : "home", p.side, p.shaft_at_contact,
                   p.pressed_steps, p.shaft_at_end);
        }
        for (int i = 0; i < span_world::fast_move_count(); ++i) {
            const span_world::MoveRecord& m = span_world::fast_move_at(i);
            printf("span_world: fast[%d] steps=%d from=%d to=%d\n", i, m.steps,
                   m.from_track, m.to_track);
        }
    }
    span_measure::cancel();
    span_fake::world_mode = false;
    if (!started || !done) return 1;
    return 0;
}

}  // namespace

/* SX1 — the double home completes and reports ok. */
static int test_sx1_completes(void) {
    ASSERT(run_double_home(80, kSpan / 2) == 0);
    ASSERT(span_world::report().count == 1);
    ASSERT(span_world::report().status == 0);
    ASSERT(span_world::bootloader_requests() == 0);
    return 0;
}

/* SX2 — from each start the sequence never drives a fast move into the upper
 * endstop, and the shaft never winds up past one meeting of it. The runaway
 * signature is a shaft far beyond 80000: the motor turning into the stop. */
static int test_sx2_no_fast_endstop_contact(void) {
    const int32_t starts[] = {0, 2000, 40000, 78000};
    struct Row {
        int32_t start;
        int done;
        uint8_t status;
        int32_t shaft_min;
        int32_t shaft_max;
        int presses;
        int fast_presses;
        int32_t max_home_press;
        int slams;
    };
    Row rows[4];
    bool bad = false;
    for (int i = 0; i < 4; ++i) {
        rows[i].start = starts[i];
        rows[i].done = run_double_home(80, starts[i]) == 0;
        rows[i].status = span_world::report().status;
        rows[i].shaft_min = span_world::shaft_min(0);
        rows[i].shaft_max = span_world::shaft_max(0);
        rows[i].presses = span_world::press_count();
        rows[i].slams = span_world::slam_count();
        rows[i].fast_presses = 0;
        rows[i].max_home_press = 0;
        for (int p = 0; p < span_world::press_count(); ++p) {
            const span_world::Press& pr = span_world::press_at(p);
            if (pr.fast) {
                ++rows[i].fast_presses;
            } else if (pr.pressed_steps > rows[i].max_home_press) {
                rows[i].max_home_press = pr.pressed_steps;
            }
        }
        if (!rows[i].done || rows[i].status != 0 ||
            rows[i].fast_presses != 0 || rows[i].slams != 0 ||
            rows[i].max_home_press > kRunOn ||
            rows[i].shaft_max > kSpan + kRunOn ||
            rows[i].shaft_min < -kRunOn) {
            bad = true;
        }
    }
    if (bad) {
        for (int i = 0; i < 4; ++i) {
            fprintf(stderr,
                    "start=%ld done=%d status=%u shaft_min=%ld shaft_max=%ld "
                    "presses=%d fast_presses=%d max_home_press=%ld slams=%d\n",
                    static_cast<long>(rows[i].start), rows[i].done,
                    static_cast<unsigned>(rows[i].status),
                    static_cast<long>(rows[i].shaft_min),
                    static_cast<long>(rows[i].shaft_max), rows[i].presses,
                    rows[i].fast_presses,
                    static_cast<long>(rows[i].max_home_press), rows[i].slams);
        }
    }
    for (int i = 0; i < 4; ++i) {
        ASSERT(rows[i].done);
        ASSERT(rows[i].status == 0);
        ASSERT(rows[i].fast_presses == 0);
        ASSERT(rows[i].slams == 0);
        ASSERT(rows[i].max_home_press <= kRunOn);
        ASSERT(rows[i].shaft_max <= kSpan + kRunOn);
        ASSERT(rows[i].shaft_min >= -kRunOn);
    }
    return 0;
}

/* SX3 — the measured span is the physical stroke, not travel garbage. */
static int test_sx3_measured_span_is_the_stroke(void) {
    ASSERT(run_double_home(80, kSpan / 2) == 0);
    const span_world::Report& r = span_world::report();
    ASSERT(r.status == 0);
    /* HomeB's accept is the travel from one endstop contact to the other:
     * the reverse home's search starts backoff + pre_down below the top and
     * accepts after N - backoff - pre_down free steps plus the accept
     * run-on. The node adds both distances back, so the reported excursion
     * is N = 80000 steps = 25.00 turns, plus the accept run-on only. */
    ASSERT(r.accept_steps >= kSpan && r.accept_steps <= kSpan + kRunOn);
    ASSERT(r.turns_x100 >= 2500 && r.turns_x100 <= 2500 + kRunOn / 32 + 4);
    return 0;
}

/* SX4 — the double home ends where a single home ends: at the backoff below
 * the top stop, in the normal (unwound) wrap, so the next normal home is a
 * short home. */
static int test_sx4_final_rest_at_top(void) {
    ASSERT(run_double_home(80, kSpan / 2) == 0);
    const int32_t rest = span_world::track_pos(0);
    ASSERT(rest >= 0 && rest <= 2 * kBackoffSteps);
    ASSERT(span_world::wrap_pos(0) == 1);
    return 0;
}

static int reg_sx1 = add_test("SX1 double home completes", test_sx1_completes);
static int reg_sx2 =
    add_test("SX2 no fast endstop contact", test_sx2_no_fast_endstop_contact);
static int reg_sx3 = add_test("SX3 measured span is the stroke", test_sx3_measured_span_is_the_stroke);
static int reg_sx4 = add_test("SX4 final rest at top backoff", test_sx4_final_rest_at_top);