/* test_bus_sweep.cpp — run the bus timing sweep on the simulator.
 *
 * The simulator counts a collision whenever the RP2040 and the TMC drive the
 * line at opposite levels, and aborts the test. So a clean run proves the
 * sweep never fights the TMC (the property we need before running it on the
 * board). The report lines are printed to stderr for the trace. */

#include <stdio.h>
#include <stdint.h>

#include "assert.h"
#include "bsp.h"
#include "bsp_pc.h"
#include "bus_sweep.h"
#include "test_list.h"
#include "tmc2209.h"
#include "tmc_log.h"
#include "uart_sim.h"

namespace {

uart_sim::Sim g_sim;
int g_reports = 0;
void sink(const char*) {}

bool set_sd(void* ctx, uint8_t sd) {
    const uint8_t axis = (uint8_t)(uintptr_t)ctx;
    return tmc2209::setSendDelay(axis, sd);
}

void report(void*, uint8_t sd, int takeover_x10, int start_q) {
    ++g_reports;
    if (takeover_x10 == -2) {
        fprintf(stderr, "sweep sd=%u SLAVECONF write failed\n", sd);
    } else if (takeover_x10 < 0) {
        fprintf(stderr, "sweep sd=%u no takeover\n", sd);
    } else {
        fprintf(stderr, "sweep sd=%u takeover_x10=%d start_q=%d\n", sd,
                     takeover_x10, start_q);
    }
}

}  // namespace

static int test_bus_sweep(void) {
    g_sim.reset();
    g_sim.configure_tmc(true, 4);
    g_sim.enable_tmc_responder(true);
    bsp_pc::bind(&g_sim);
    bsp_pc::clear();
    bsp_pc::bind(&g_sim);
    tmc2209::set_log_sink(sink);
    ASSERT(tmc2209::begin() == 0x0F);

    const bsp::Ops& o = bsp::ops();
    bus_sweep::Io io;
    io.ops = &o;
    io.ctx = nullptr;
    io.pin = o.tmc_uart_pin;
    const uint32_t baud = tmc2209::uartBaud();
    io.bit_cycles = (uint16_t)(baud ? o.clock_hz(o.ctx) / baud : 0);
    io.address = o.uart_address(o.ctx, 0);
    io.set_send_delay = set_sd;

    ASSERT(io.bit_cycles > 0);
    bus_sweep::run(io, report);
    ASSERT(g_reports >= 16);

    bsp_pc::clear();
    tmc2209::set_log_sink(nullptr);
    return 0;
}

static int reg_sweep = add_test("BSWEEP", test_bus_sweep);
