/* test_span_home_x2.cpp — HOME x2 on the simulated motor.
 *
 * The shaft count is the world's, not the firmware counter. 0 and 80000
 * are the two ways of meeting the one upper endstop. A shaft that runs on
 * toward 160000 is the motor still turning into that stop.
 *
 * A start already at 80000 makes the first back-down, the positive
 * pre-down, run into the stop. That contact is expected, so the scenarios
 * start at 78000, short of that stroke.
 *
 * Pump order mirrors fly_iterate: homing::poll, then span_measure::poll.
 * The start call is the one the bench `span run` console command makes.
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

constexpr int32_t kSpan = 80000;            // endstop to endstop, motor steps
constexpr int32_t kBackoffSteps = 600;      // 60 mm at 10 steps/mm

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
               "accept=%d slams=%d contacts=%d weight=%d shaft=%d "
               "shaft_min=%d shaft_max=%d\n",
               done ? 1 : 0,
               static_cast<unsigned>(span_world::report().status),
               static_cast<unsigned>(span_world::report().turns_x100),
               span_world::report().accept_steps, span_world::slam_count(),
               span_world::contact_count(), span_world::track_pos(0),
               span_world::shaft_pos(0), span_world::shaft_min(0),
               span_world::shaft_max(0));
        const int32_t origin =
            span_world::press_count() > 0
                ? span_world::press_at(0).shaft_at_contact
                : 0;
        printf("span_world: shaft=%d cmd=%d origin=%d\n",
               span_world::shaft_pos(0), span_world::cmd_pos(0), origin);
        for (int i = 0; i < span_world::press_count(); ++i) {
            const span_world::Press& p = span_world::press_at(i);
            printf("span_world: press[%d] %s side=%d shaft=%d "
                   "pressed=%d shaft_end=%d rel=%d rel_end=%d\n",
                   i, p.fast ? "fast" : "home", p.side, p.shaft_at_contact,
                   p.pressed_steps, p.shaft_at_end,
                   p.shaft_at_contact - origin, p.shaft_at_end - origin);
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

/* SX2 — from each start, the world's shaft stays inside the endstop
 * travel. The production fast moves after the second home drive it past
 * 80000 toward 160000. A few hundred steps covers a homing accept. */
static int test_sx2_shaft_stays_inside_the_endstops(void) {
    const int32_t starts[] = {0, 2000, 40000, 78000};
    struct Row {
        int32_t start;
        int done;
        uint8_t status;
        int32_t shaft_min;
        int32_t shaft_max;
        int presses;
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
        if (!rows[i].done || rows[i].status != 0 ||
            rows[i].shaft_max > kSpan + 400) {
            bad = true;
        }
    }
    if (bad) {
        for (int i = 0; i < 4; ++i) {
            fprintf(stderr,
                    "start=%ld done=%d status=%u shaft_min=%ld shaft_max=%ld "
                    "presses=%d\n",
                    static_cast<long>(rows[i].start), rows[i].done,
                    static_cast<unsigned>(rows[i].status),
                    static_cast<long>(rows[i].shaft_min),
                    static_cast<long>(rows[i].shaft_max), rows[i].presses);
        }
    }
    for (int i = 0; i < 4; ++i) {
        ASSERT(rows[i].done);
        ASSERT(rows[i].status == 0);
        ASSERT(rows[i].shaft_max <= kSpan + 400);
    }
    return 0;
}

/* SX3 — the measured span is the physical stroke, not travel garbage. */
static int test_sx3_measured_span_is_the_stroke(void) {
    ASSERT(run_double_home(80, kSpan / 2) == 0);
    const span_world::Report& r = span_world::report();
    ASSERT(r.status == 0);
    /* HomeB's accept is the travel from one endstop contact to the other.
     * 80000 steps is 25.00 turns. The backoff and the accept latency sit
     * inside the band. */
    ASSERT(r.turns_x100 >= 2300 && r.turns_x100 <= 2700);
    ASSERT(r.accept_steps >= kSpan - 8000 && r.accept_steps <= kSpan + 2000);
    return 0;
}

/* SX4 — the final home leaves the axis resting at the backoff below the top
 * stop: the double home ends where a single home ends. */
static int test_sx4_final_rest_at_top(void) {
    ASSERT(run_double_home(80, kSpan / 2) == 0);
    const int32_t rest = span_world::track_pos(0);
    ASSERT(rest >= 0 && rest <= 2 * kBackoffSteps);
    return 0;
}

static int reg_sx1 = add_test("SX1 double home completes", test_sx1_completes);
static int reg_sx2 =
    add_test("SX2 shaft stays inside the endstops",
             test_sx2_shaft_stays_inside_the_endstops);
static int reg_sx3 =
    add_test("SX3 measured span is the stroke", test_sx3_measured_span_is_the_stroke);
static int reg_sx4 =
    add_test("SX4 final rest at top backoff", test_sx4_final_rest_at_top);