/* test_fly_loop.cpp — VM-loss guard on the host. */

#include "assert.h"
#include "fly_loop.h"
#include "test_list.h"

static fly_loop::Facts idle_ready(uint8_t lost) {
    fly_loop::Facts facts;
    facts.tmc_ready = fly_loop::kTmcAll;
    facts.supply_lost_mask = lost;
    return facts;
}

static int test_loss_edge(void) {
    fly_loop::State state;
    const fly_loop::Effects e = fly_loop::poll(1000, idle_ready(0x01), state);
    ASSERT(e.disable_axes);
    ASSERT(e.tmc_ready_changed);
    ASSERT(e.tmc_ready == 0);
    ASSERT(e.wait_driver);
    ASSERT(state.supply_lost);

    /* Repeat in the same lost state: nothing emitted */
    const fly_loop::Effects e2 = fly_loop::poll(2000, idle_ready(0x01), state);
    ASSERT(!e2.disable_axes);
    ASSERT(!e2.tmc_ready_changed);
    ASSERT(!e2.wait_driver);
    return 0;
}

static int test_busy_emits_nothing(void) {
    fly_loop::State state;
    fly_loop::Facts facts = idle_ready(0x01);
    facts.homing_busy = true;
    const fly_loop::Effects e = fly_loop::poll(1000, facts, state);
    ASSERT(!e.disable_axes && !e.tmc_ready_changed && !e.wait_driver);
    ASSERT(!state.supply_lost);

    /* Each busy sub-case and a not-ready mask */
    for (int i = 0; i < 5; i++) {
        fly_loop::State s2;
        fly_loop::Facts f = idle_ready(0x01);
        f.homing_busy = (i == 0);
        f.span_busy = (i == 1);
        f.playback_active = (i == 2);
        f.sine_active = (i == 3);
        f.any_axis_running = (i == 4);
        const fly_loop::Effects e2 = fly_loop::poll(1000, f, s2);
        ASSERT(!e2.disable_axes && !e2.tmc_ready_changed && !e2.wait_driver);
        ASSERT(!s2.supply_lost);
    }

    fly_loop::State s3;
    fly_loop::Facts f3 = idle_ready(0x01);
    f3.tmc_ready = 0x0E;  /* one axis not ready: guard does not run */
    const fly_loop::Effects e3 = fly_loop::poll(1000, f3, s3);
    ASSERT(!e3.disable_axes && !e3.tmc_ready_changed && !e3.wait_driver);
    ASSERT(!s3.supply_lost);
    return 0;
}

static int test_recovery_clears_lost(void) {
    fly_loop::State state;
    (void)fly_loop::poll(1000, idle_ready(0x01), state);
    ASSERT(state.supply_lost);

    const fly_loop::Effects e = fly_loop::poll(2000, idle_ready(0x00), state);
    ASSERT(!e.disable_axes);
    ASSERT(e.tmc_ready_changed);
    ASSERT(e.tmc_ready == 0);
    ASSERT(!e.wait_driver);
    ASSERT(!state.supply_lost);

    /* A further sample with the mask still zero emits nothing */
    const fly_loop::Effects e2 = fly_loop::poll(3000, idle_ready(0x00), state);
    ASSERT(!e2.disable_axes && !e2.tmc_ready_changed && !e2.wait_driver);
    return 0;
}

static int test_cadence_and_quiet_sample(void) {
    fly_loop::State state;

    /* Inside the 1 s cadence: nothing runs, nothing advances */
    const fly_loop::Effects e0 = fly_loop::poll(500, idle_ready(0x01), state);
    ASSERT(!e0.disable_axes && !e0.tmc_ready_changed && !e0.wait_driver);
    ASSERT(state.last_check_ms == 0);

    /* First real sample, mask zero: nothing emitted, state untouched */
    const fly_loop::Effects e1 = fly_loop::poll(1000, idle_ready(0x00), state);
    ASSERT(!e1.disable_axes && !e1.tmc_ready_changed && !e1.wait_driver);
    ASSERT(state.last_check_ms == 1000);
    ASSERT(!state.supply_lost);
    return 0;
}

static int reg_fl1 = add_test("FL1", test_loss_edge);
static int reg_fl2 = add_test("FL2", test_busy_emits_nothing);
static int reg_fl3 = add_test("FL3", test_recovery_clears_lost);
static int reg_fl4 = add_test("FL4", test_cadence_and_quiet_sample);
