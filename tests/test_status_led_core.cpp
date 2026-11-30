/* test_status_led_core.cpp — the pure status-LED pattern engine. */

#include "assert.h"
#include "motion_core.h"
#include "status_led_core.h"
#include "test_list.h"

using status_led_core::Machine;
using status_led_core::State;

static int test_init_clears_progress(void) {
    Machine m;
    m.fault_latched = true;
    m.started = true;
    m.level = true;
    m.index = 3;
    status_led_core::init(&m);
    ASSERT(!m.fault_latched);
    ASSERT(!m.started);
    ASSERT(!m.level);
    ASSERT(m.index == 3);  // init does not reset the pattern cursor
    return 0;
}

static int test_boot_non_repeating(void) {
    Machine m;
    status_led_core::init(&m);
    ASSERT(status_led_core::set(&m, State::Boot, 100));
    ASSERT(m.started);
    ASSERT(m.index == 0);

    // A timestamp before the segment start waits (wrapped elapsed is negative).
    ASSERT(status_led_core::tick(&m, 50));
    ASSERT(m.index == 0);

    // 499 ms into the 500 ms segment stays on.
    ASSERT(status_led_core::tick(&m, 599));
    ASSERT(m.index == 0);

    // At 500 ms it advances to the 1 ms off segment.
    ASSERT(!status_led_core::tick(&m, 600));
    ASSERT(m.index == 1);
    ASSERT(m.segment_start_ms == 600);

    // One more millisecond finishes the non-repeating pattern.
    ASSERT(!status_led_core::tick(&m, 601));
    ASSERT(!m.started);
    ASSERT(!m.level);

    // A stopped machine does not advance or change the level.
    ASSERT(!status_led_core::tick(&m, 100000));
    ASSERT(m.index == 1);
    return 0;
}

static int test_idle_repeats_and_wraps(void) {
    Machine m;
    status_led_core::init(&m);
    ASSERT(status_led_core::set(&m, State::Idle, 0));
    ASSERT(m.level);  // 50 ms on

    ASSERT(!status_led_core::tick(&m, 50));
    ASSERT(m.index == 1);  // 1950 ms off

    ASSERT(status_led_core::tick(&m, 2000));
    ASSERT(m.index == 0);  // wrapped
    ASSERT(m.started);
    return 0;
}

static int test_same_state_is_idempotent(void) {
    Machine m;
    status_led_core::init(&m);
    ASSERT(status_led_core::set(&m, State::Homing, 10));
    ASSERT(m.segment_start_ms == 10);
    ASSERT(status_led_core::set(&m, State::Homing, 99));
    ASSERT(m.segment_start_ms == 10);  // no restart while started

    // After the pattern has advanced (it repeats), still no restart.
    ASSERT(!status_led_core::tick(&m, 300));
    (void)status_led_core::set(&m, State::Homing, 400);
    ASSERT(m.segment_start_ms != 400);
    return 0;
}

static int test_fault_latch_blocks_other_states(void) {
    Machine m;
    status_led_core::init(&m);
    ASSERT(status_led_core::set(&m, State::Fault, 0));
    ASSERT(m.fault_latched);
    const uint32_t fault_start = m.segment_start_ms;

    // Ignored: the level is unchanged and the state stays Fault.
    ASSERT(status_led_core::set(&m, State::Idle, 10));
    ASSERT(m.state == State::Fault);
    ASSERT(m.segment_start_ms == fault_start);

    // Re-selecting Fault while started is idempotent.
    status_led_core::set(&m, State::Fault, 20);
    ASSERT(m.segment_start_ms == fault_start);

    status_led_core::clear_fault(&m);
    ASSERT(!m.fault_latched);
    status_led_core::set(&m, State::Idle, 30);
    ASSERT(m.state == State::Idle);
    return 0;
}

static int test_restart_after_stop(void) {
    Machine m;
    status_led_core::init(&m);
    status_led_core::set(&m, State::Boot, 0);
    status_led_core::tick(&m, 501);
    status_led_core::tick(&m, 502);
    ASSERT(!m.started);

    ASSERT(status_led_core::set(&m, State::Boot, 900));
    ASSERT(m.started);
    ASSERT(m.segment_start_ms == 900);
    return 0;
}

static int test_set_mc_state_mapping(void) {
    Machine m;
    status_led_core::init(&m);

    status_led_core::set_mc_state(&m, MC_STATUS_HOMING, 0);
    ASSERT(m.state == State::Homing);
    status_led_core::set_mc_state(&m, MC_STATUS_PRIMED, 0);
    ASSERT(m.state == State::Primed);
    status_led_core::set_mc_state(&m, MC_STATUS_PLAYING, 0);
    ASSERT(m.state == State::Playing);
    status_led_core::set_mc_state(&m, MC_STATUS_HOLDING, 0);
    ASSERT(m.state == State::Holding);
    status_led_core::set_mc_state(&m, MC_STATUS_FAULT, 0);
    ASSERT(m.state == State::Fault);
    ASSERT(m.fault_latched);
    status_led_core::clear_fault(&m);
    status_led_core::set_mc_state(&m, MC_STATUS_WAIT_DRIVER, 0);
    ASSERT(m.state == State::Waiting);
    status_led_core::set_mc_state(&m, MC_STATUS_IDLE, 0);
    ASSERT(m.state == State::Idle);
    status_led_core::set_mc_state(&m, 200, 0);  // default
    ASSERT(m.state == State::Idle);
    return 0;
}

static int test_primed_uses_idle_pattern(void) {
    Machine m;
    status_led_core::init(&m);
    status_led_core::set(&m, State::Primed, 0);
    ASSERT(m.level);
    ASSERT(!status_led_core::tick(&m, 50));
    ASSERT(status_led_core::tick(&m, 2000));
    return 0;
}

static int reg_sl1 = add_test("SL1", test_init_clears_progress);
static int reg_sl2 = add_test("SL2", test_boot_non_repeating);
static int reg_sl3 = add_test("SL3", test_idle_repeats_and_wraps);
static int reg_sl4 = add_test("SL4", test_same_state_is_idempotent);
static int reg_sl5 = add_test("SL5", test_fault_latch_blocks_other_states);
static int reg_sl6 = add_test("SL6", test_restart_after_stop);
static int reg_sl7 = add_test("SL7", test_set_mc_state_mapping);
static int reg_sl8 = add_test("SL8", test_primed_uses_idle_pattern);
