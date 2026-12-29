/* test_endstop_place.cpp — the simulated motor's own endstop.
 *
 * The shaft count is not the firmware counter. Travel is 80000 steps from
 * one meeting of the upper endstop to the other. The weight clamps there.
 * Steps past either end keep moving the shaft, and SG_RESULT falls while
 * the motor is still turning into the stop.
 *
 * The placement homes run the production homing policy from 0, 1000, 40000
 * and 80000. A home stops at the endstop. It does not keep turning through
 * another 80000 steps.
 */

#include "assert.h"
#include "homing.h"
#include "span_world.h"
#include "test_list.h"

namespace {

constexpr int32_t kSpan = 80000;
constexpr uint16_t kSgFree = 230;
constexpr uint16_t kSgStall = 20;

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
    boot(40000);
    ASSERT(pump_move(10000) == 0);
    ASSERT(span_world::shaft_pos(0) == 50000);
    ASSERT(span_world::track_pos(0) == 50000);
    ASSERT(span_world::press_count() == 0);
    ASSERT(span_world::sg_stall_reads(0) == 0);
    ASSERT(span_world::sg_free_reads(0) > 0);
    ASSERT(span_world::sg_now(0) == kSgFree);
    return 0;
}

/* Past 80000 the weight stays on the stop and the shaft keeps turning.
 * SG is the stall value for that part of the move. */
static int test_ew_past_far_stop(void) {
    boot(79000);
    ASSERT(pump_move(5000) == 0);
    ASSERT(span_world::shaft_pos(0) == 84000);
    ASSERT(span_world::track_pos(0) == kSpan);
    ASSERT(span_world::press_count() == 1);
    const span_world::Press& p = span_world::press_at(0);
    ASSERT(p.shaft_at_contact == kSpan);
    ASSERT(p.pressed_steps == 4000);
    ASSERT(p.shaft_at_end == 84000);
    ASSERT(span_world::sg_free_reads(0) > 0);
    ASSERT(span_world::sg_stall_reads(0) > 0);
    return 0;
}

/* Past 0, the same stop from the other direction. */
static int test_ew_past_near_stop(void) {
    boot(1000);
    ASSERT(pump_move(-5000) == 0);
    ASSERT(span_world::shaft_pos(0) == -4000);
    ASSERT(span_world::track_pos(0) == 0);
    ASSERT(span_world::press_count() == 1);
    const span_world::Press& p = span_world::press_at(0);
    ASSERT(p.shaft_at_contact == 0);
    ASSERT(p.pressed_steps == 4000);
    ASSERT(p.shaft_at_end == -4000);
    ASSERT(span_world::sg_stall_reads(0) > 0);
    return 0;
}

/* The firmware rebase must not move the simulated shaft. */
static int test_ew_set_position_leaves_the_shaft(void) {
    boot(40000);
    span_world::ops().stepper_set_position(nullptr, 0, 0);
    ASSERT(span_world::cmd_pos(0) == 0);
    ASSERT(span_world::shaft_pos(0) == 40000);
    ASSERT(span_world::track_pos(0) == 40000);
    return 0;
}

/* Production homing from a placed shaft. search_down runs toward 80000.
 * The other direction runs toward 0. */
int home_from(int32_t place_at, bool search_down) {
    boot(place_at);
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
    const int32_t stop = search_down ? kSpan : 0;
    const int32_t dist = search_down ? (kSpan - place_at) : place_at;
    const int32_t press_limit = dist > 5000 ? 400 : 3000;
    /* A clean accept lands on the stop and halts, so there may be no steps
     * past it. Steps past it are the motor still turning into the stop. */
    for (int i = 0; i < span_world::press_count(); ++i) {
        ASSERT(span_world::press_at(i).pressed_steps <= press_limit);
    }
    ASSERT(span_world::shaft_max(0) <= kSpan + press_limit);
    ASSERT(span_world::shaft_min(0) >= -press_limit);
    if (search_down) {
        ASSERT(span_world::track_pos(0) > stop - 500);
        ASSERT(span_world::track_pos(0) <= stop);
    } else {
        ASSERT(span_world::track_pos(0) >= stop);
        ASSERT(span_world::track_pos(0) < stop + 500);
    }
    if (dist > 5000) {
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
static int reg_far = add_test("EW past 80000 turns into the stop",
                              test_ew_past_far_stop);
static int reg_near = add_test("EW past 0 turns into the stop",
                               test_ew_past_near_stop);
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
static int reg_h8 =
    add_test("EW home 80000 toward 0", test_ew_home_80000_toward_0);
static int reg_h8f =
    add_test("EW home 80000 toward 80000", test_ew_home_80000_toward_far);

}  // namespace
