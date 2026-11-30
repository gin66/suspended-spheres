/* test_status_led.cpp — lib/status_led over the host BSP. */

#include "assert.h"
#include "motion_core.h"
#include "status_led.h"
#include "status_led_bsp_pc.h"
#include "test_list.h"

using status_led::State;

static int test_init(void) {
    status_led_fake::reset();
    status_led_fake::pin = true;
    status_led::init();
    ASSERT(status_led_fake::init_calls == 1);
    ASSERT(!status_led_fake::pin);
    return 0;
}

static int test_boot_non_repeating(void) {
    status_led_fake::reset();
    status_led::init();
    status_led_fake::now_ms = 100;
    status_led::set(State::Boot);
    ASSERT(status_led_fake::pin);

    status_led::tick(50);    // wrapped elapsed: wait
    ASSERT(status_led_fake::pin);
    status_led::tick(599);   // 499 ms into the 500 ms segment
    ASSERT(status_led_fake::pin);
    status_led::tick(600);   // advance to the 1 ms off segment
    ASSERT(!status_led_fake::pin);
    status_led::tick(601);   // finish the non-repeating pattern
    ASSERT(!status_led_fake::pin);
    status_led::tick(100000);  // stopped
    ASSERT(!status_led_fake::pin);
    return 0;
}

static int test_idle_repeats_and_wraps(void) {
    status_led_fake::reset();
    status_led::init();
    status_led::set(State::Idle);
    ASSERT(status_led_fake::pin);
    status_led::tick(50);
    ASSERT(!status_led_fake::pin);
    status_led::tick(2000);
    ASSERT(status_led_fake::pin);  // wrapped to segment 0
    return 0;
}

static int test_same_state_is_idempotent(void) {
    status_led_fake::reset();
    status_led::init();
    status_led_fake::now_ms = 10;
    status_led::set(State::Homing);
    const int calls = status_led_fake::set_calls;
    status_led_fake::now_ms = 99;
    status_led::set(State::Homing);  // started and same: no restart
    ASSERT(status_led_fake::set_calls == calls);
    return 0;
}

static int test_fault_latch_blocks_other_states(void) {
    status_led_fake::reset();
    status_led::init();
    status_led::set(State::Fault);
    ASSERT(status_led_fake::pin);
    const int calls = status_led_fake::set_calls;

    status_led::set(State::Idle);  // ignored
    ASSERT(status_led_fake::set_calls == calls);
    ASSERT(status_led_fake::pin);

    status_led::set(State::Fault);  // already running Fault: no restart
    ASSERT(status_led_fake::set_calls == calls);

    status_led::clear_fault();
    status_led::set(State::Idle);
    ASSERT(status_led_fake::set_calls == calls + 1);  // idle start applies once
    return 0;
}

static int test_restart_after_stop(void) {
    status_led_fake::reset();
    status_led::init();
    status_led::set(State::Boot);
    status_led::tick(501);
    status_led::tick(502);
    ASSERT(!status_led_fake::pin);

    status_led_fake::now_ms = 900;
    status_led::set(State::Boot);
    ASSERT(status_led_fake::pin);
    return 0;
}

static int test_set_mc_state_mapping(void) {
    status_led_fake::reset();
    status_led::init();
    status_led::set_mc_state(MC_STATUS_HOMING);
    status_led::set_mc_state(MC_STATUS_PRIMED);
    status_led::set_mc_state(MC_STATUS_PLAYING);
    status_led::set_mc_state(MC_STATUS_HOLDING);
    status_led::set_mc_state(MC_STATUS_FAULT);
    ASSERT(status_led_fake::pin);
    status_led::clear_fault();
    status_led::set_mc_state(MC_STATUS_WAIT_DRIVER);
    status_led::set_mc_state(MC_STATUS_IDLE);
    status_led::set_mc_state(200);  // default -> Idle (already running)
    ASSERT(status_led_fake::pin);
    return 0;
}

static int test_primed_uses_idle_pattern(void) {
    status_led_fake::reset();
    status_led::init();
    status_led::set_mc_state(MC_STATUS_PRIMED);
    ASSERT(status_led_fake::pin);
    status_led::tick(50);
    ASSERT(!status_led_fake::pin);
    status_led::tick(2000);
    ASSERT(status_led_fake::pin);
    return 0;
}

static int reg_sl1 = add_test("SL1", test_init);
static int reg_sl2 = add_test("SL2", test_boot_non_repeating);
static int reg_sl3 = add_test("SL3", test_idle_repeats_and_wraps);
static int reg_sl4 = add_test("SL4", test_same_state_is_idempotent);
static int reg_sl5 = add_test("SL5", test_fault_latch_blocks_other_states);
static int reg_sl6 = add_test("SL6", test_restart_after_stop);
static int reg_sl7 = add_test("SL7", test_set_mc_state_mapping);
static int reg_sl8 = add_test("SL8", test_primed_uses_idle_pattern);
