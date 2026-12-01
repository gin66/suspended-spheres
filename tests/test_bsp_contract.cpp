/* test_bsp_contract.cpp — the BSP timing contract shared by the RP2040 and
 * the PC. pc_wait16 must mirror rp_wait16: a deadline that is at or behind the
 * current tick returns false and does not advance virtual time; only a future
 * deadline spins. */

#include "assert.h"
#include "bsp.h"
#include "bsp_pc.h"
#include "test_list.h"
#include "uart_sim.h"

static int test_wait16_contract(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.advance_to(100);
    bsp_pc::bind(&sim);
    const bsp::Ops& o = bsp::ops();

    // Behind and equal: no spin, no time advance.
    ASSERT(!o.wait_until16(o.ctx, 50));
    ASSERT(sim.now() == 100);
    ASSERT(!o.wait_until16(o.ctx, 100));
    ASSERT(sim.now() == 100);

    // Ahead: advance exactly to the deadline.
    ASSERT(o.wait_until16(o.ctx, 150));
    ASSERT(sim.now() == 150);

    // Wrap: 65530 -> 20 is 26 cycles ahead.
    sim.reset();
    sim.advance_to(65530);
    ASSERT(o.wait_until16(o.ctx, 20));
    ASSERT(sim.now() == 65556);

    // Unbound: nothing to advance.
    bsp_pc::clear();
    ASSERT(!o.wait_until16(o.ctx, 10));
    return 0;
}

static int reg_bsp1 = add_test("BSP1", test_wait16_contract);
