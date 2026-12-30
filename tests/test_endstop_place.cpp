/* test_endstop_place.cpp — the simulated motor's own mechanics.
 *
 * The shaft count is not the firmware counter. The travel between the two
 * meetings of the one upper endstop is 80000 steps: shaft 0 meets it from
 * negative steps, shaft 80000 from positive steps. The fully unwound
 * turnaround at 40000 is not a stop: any rotation from it winds the thread
 * back up. Steps past a meeting of the endstop keep moving the shaft while
 * the weight stays on the stop, and SG_RESULT falls while that happens.
 *
 * The placement homes run the production homing policy from 0, 1000, 40000
 * and 80000. Whatever the placement and the search direction, the home
 * accepts at the one upper endstop. It does not keep turning through
 * another 80000 steps.
 */

#include "assert.h"
#include "homing.h"
#include "span_world.h"
#include "test_list.h"

namespace {

constexpr int32_t kSpan = 80000;
constexpr int32_t kBottom = 40000;
constexpr uint16_t kSgFree = 230;
constexpr uint16_t kSgStall = 20;
// A home accepts at the endstop and halts; the steps between the SG collapse
// and the stop are the run-on. A search that starts at the stop in the
// winding direction presses through the acceleration blank first.
constexpr int32_t kRunOn = 3200;

void boot(int32_t pos) {
    span_world::Config cfg;
    cfg.stroke = kSpan;
    cfg.start_pos = pos;
    cfg.sg_free = kSgFree;
    cfg.sg_stall = kSgStall;
    span_world::reset(cfg);
}

int pump_move(int32_t steps) {
    ASSERT(span_world::command(0, steps));
    int guard = 0;
    while (span_world::moving(0) && guard < 200000) {
        span_world::tick(5);
        uint16_t sg = 0;
        span_world::ops().sg_read(nullptr, 0, true, &sg);
        ++guard;
    }
    ASSERT(!span_world::moving(0));
    return 0;
}

/* A move in open travel does not touch an endstop. SG stays free. */
static int test_ew_free_move(void) {
    boot(20000);
    ASSERT(pump_move(10000) == 0);
    ASSERT(span_world::shaft_pos(0) == 30000);
    ASSERT(span_world::track_pos(0) == 30000);  // paid out, weight lower
    ASSERT(span_world::wrap_pos(0) == 1);
    ASSERT(span_world::press_count() == 0);
    ASSERT(span_world::sg_stall_reads(0) == 0);
    ASSERT(span_world::sg_free_reads(0) > 0);
    ASSERT(span_world::sg_now(0) == kSgFree);
    return 0;
}

/* The bottom turnaround is not a stop: any rotation from it winds back up. */
static int test_ew_bottom_turnaround(void) {
    boot(kBottom);
    ASSERT(span_world::track_pos(0) == kBottom);
    ASSERT(pump_move(5000) == 0);  // either direction winds up
    ASSERT(span_world::shaft_pos(0) == 45000);
    ASSERT(span_world::track_pos(0) == kBottom - 5000);
    ASSERT(span_world::wrap_pos(0) == -1);  // now winding on negative steps
    ASSERT(span_world::press_count() == 0);
    ASSERT(span_world::sg_stall_reads(0) == 0);

    // A move that crosses the bottom turns around inside the move.
    boot(39000);
    ASSERT(pump_move(2000) == 0);
    ASSERT(span_world::shaft_pos(0) == 41000);
    ASSERT(span_world::track_pos(0) == 39000);  // down 1000, up 1000
    ASSERT(span_world::wrap_pos(0) == -1);
    ASSERT(span_world::press_count() == 0);
    return 0;
}

/* Past the negative meeting of the endstop the weight stays on it and the
 * shaft keeps turning. SG is the stall value for that part of the move. */
static int test_ew_past_negative_meeting(void) {
    boot(0);
    ASSERT(span_world::wrap_pos(0) == 1);
    ASSERT(pump_move(-5000) == 0);
    ASSERT(span_world::shaft_pos(0) == -5000);
    ASSERT(span_world::track_pos(0) == 0);
    ASSERT(span_world::press_count() == 1);
    const span_world::Press& p = span_world::press_at(0);
    ASSERT(p.shaft_at_contact == 0);
    ASSERT(p.pressed_steps == 5000);
    ASSERT(p.shaft_at_end == -5000);
    ASSERT(p.side == -1);
    ASSERT(span_world::sg_stall_reads(0) > 0);
    return 0;
}

/* Past the positive meeting: the same stop from the other direction. */
static int test_ew_past_positive_meeting(void) {
    boot(kSpan);
    ASSERT(span_world::wrap_pos(0) == -1);
    ASSERT(pump_move(5000) == 0);
    ASSERT(span_world::shaft_pos(0) == 85000);
    ASSERT(span_world::track_pos(0) == 0);
    ASSERT(span_world::press_count() == 1);
    const span_world::Press& p = span_world::press_at(0);
    ASSERT(p.shaft_at_contact == kSpan);
    ASSERT(p.pressed_steps == 5000);
    ASSERT(p.shaft_at_end == 85000);
    ASSERT(p.side == 1);
    ASSERT(span_world::sg_stall_reads(0) > 0);
    return 0;
}

/* The firmware rebase must not move the simulated shaft. */
static int test_ew_set_position_leaves_the_shaft(void) {
    boot(20000);
    span_world::ops().stepper_set_position(nullptr, 0, 0);
    ASSERT(span_world::cmd_pos(0) == 0);
    ASSERT(span_world::shaft_pos(0) == 20000);
    ASSERT(span_world::track_pos(0) == 20000);
    return 0;
}

/* Production homing from a placed shaft. The search runs in the configured
 * direction; the stop it can accept at is the one upper endstop, so the
 * track ends at the backoff below it. A search that starts paying out runs
 * the full excursion down, through the turnaround and back up. */
int home_from(int32_t place_at, bool search_down) {
    boot(place_at);
    const int32_t track0 = span_world::track_pos(0);
    const int wrap0 = span_world::wrap_pos(0);
    homing::Config c;
    c.pre_down_steps = 0;
    c.settle_steps = 0;
    c.settle_ms = 0;
    c.crawl_steps = 0;
    c.backoff_steps = 200;
    c.max_travel_steps = 200000;
    c.use_span_cap = false;
    c.search_down = search_down;
    c.speed_hz = 2000;
    c.accel_hz2 = 2000;
    c.timeout_ms = 180000;
    ASSERT(homing::start(span_world::ctrl(), span_world::ops(), 0x1, &c));
    int guard = 0;
    while (homing::busy(span_world::ctrl()) && span_world::now_ms() < 180000 &&
           guard < 100000) {
        span_world::tick(5);
        uint16_t sg = 0;
        span_world::ops().sg_read(nullptr, 0, true, &sg);
        homing::poll(span_world::ctrl(), span_world::ops(),
                     span_world::now_ms());
        ++guard;
    }
    ASSERT(!homing::faulted(span_world::ctrl()));
    ASSERT(!homing::busy(span_world::ctrl()));
    ASSERT((homing::homedMask(span_world::ctrl()) & 1u) != 0);
    /* The backoff leaves the axis 200 steps below the top, in either
     * winding: the backoff direction is away from the accepted stop. */
    ASSERT(span_world::track_pos(0) >= 0);
    ASSERT(span_world::track_pos(0) <= 200 + kRunOn);
    /* Steps past a meeting of the endstop are the accept run-on only. */
    for (int i = 0; i < span_world::press_count(); ++i) {
        ASSERT(span_world::press_at(i).pressed_steps <= kRunOn);
    }
    ASSERT(span_world::shaft_max(0) <= kSpan + kRunOn);
    ASSERT(span_world::shaft_min(0) >= -kRunOn);
    /* The free travel the search covers before it first meets the endstop:
     * winding up runs straight to the top; paying out runs down through the
     * turnaround and back up. A long search samples the free SG on the way. */
    const int dir = search_down ? 1 : -1;
    int32_t free_travel;
    if (track0 >= kBottom || dir == -wrap0) {
        free_travel = track0;  // winds up to the top (any way at the bottom)
    } else {
        free_travel = (kBottom - track0) + kBottom;  // down, then up
    }
    if (free_travel > 5000) {
        ASSERT(span_world::sg_free_reads(0) > 0);
    }
    return 0;
}

static int test_ew_home_0_toward_0(void) { return home_from(0, false); }
static int test_ew_home_0_toward_far(void) { return home_from(0, true); }
static int test_ew_home_1000_toward_0(void) { return home_from(1000, false); }
static int test_ew_home_1000_toward_far(void) { return home_from(1000, true); }
static int test_ew_home_40000_toward_0(void) { return home_from(40000, false); }
static int test_ew_home_40000_toward_far(void) {
    return home_from(40000, true);
}
static int test_ew_home_80000_toward_0(void) { return home_from(80000, false); }
static int test_ew_home_80000_toward_far(void) {
    return home_from(80000, true);
}

static int reg_free = add_test("EW free move", test_ew_free_move);
static int reg_turn = add_test("EW bottom turnaround", test_ew_bottom_turnaround);
static int reg_near = add_test("EW past the negative endstop meeting",
                               test_ew_past_negative_meeting);
static int reg_far = add_test("EW past the positive endstop meeting",
                              test_ew_past_positive_meeting);
static int reg_rebase =
    add_test("EW set_position leaves the shaft", test_ew_set_position_leaves_the_shaft);
static int reg_h0 = add_test("EW home 0 toward 0", test_ew_home_0_toward_0);
static int reg_h0f = add_test("EW home 0 toward 80000", test_ew_home_0_toward_far);
static int reg_h1 = add_test("EW home 1000 toward 0", test_ew_home_1000_toward_0);
static int reg_h1f =
    add_test("EW home 1000 toward 80000", test_ew_home_1000_toward_far);
static int reg_h4 =
    add_test("EW home 40000 toward 0", test_ew_home_40000_toward_0);
static int reg_h4f =
    add_test("EW home 40000 toward 80000", test_ew_home_40000_toward_far);
static int reg_h8 = add_test("EW home 80000 toward 0", test_ew_home_80000_toward_0);
static int reg_h8f =
    add_test("EW home 80000 toward 80000", test_ew_home_80000_toward_far);

}  // namespace