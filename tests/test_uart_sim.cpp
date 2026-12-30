/* test_uart_sim.cpp - PC harness for the TMC2209 half-duplex UART.
 *
 * Exercises the timing model, the TMC reply simulator, the shared line with
 * collision detection, and the production per-bit 8N1 reader fed from that
 * simulation. The first config disables IDLE and sets SENDDELAY; the
 * calibration then finds the output hold that releases the line after the
 * TMC has taken it high and before the start bit. */

#include "assert.h"
#include "bsp_pc.h"
#include "test_list.h"
#include "tmc_uart_bits.h"
#include "tmc_wire.h"
#include "uart_sim.h"

#include <string.h>

namespace {

void make_reply(uint8_t reply[8]) {
    const uint8_t head[7] = {0x05, 0xFF, 0x6C, 0x53, 0x00, 0x00, 0x10};
    memcpy(reply, head, 7);
    reply[7] = tmc_uart_bits::crc8(reply, 7);
}

// SampleIo over the simulation: advance to the 16-bit deadline, return the
// resolved line level.
bool sim_at(void* ctx, uint16_t deadline) {
    auto* sim = static_cast<uart_sim::Sim*>(ctx);
    const uint16_t delta = (uint16_t)(deadline - (uint16_t)sim->now());
    sim->advance_to(sim->now() + delta);
    return sim->read();
}

}  // namespace

// Call the production wait_start through the shared BSP harness: byte 0 with
// require_high=true, later bytes false, both over the production window.
static bool production_wait_start(uart_sim::Sim* sim, uint8_t n,
                                  uint16_t* start) {
    bsp_pc::bind(sim);
    const uint16_t max_steps = (uint16_t)((n == 0) ? tmc_wire::kByte0StartWindowBits
                                             : tmc_wire::kLaterByteStartWindowBits) * 4u;
    const bool ok = tmc_wire::wait_start(uart_sim::kBit250k, max_steps,
                                         n == 0, start);
    bsp_pc::clear();
    return ok;
}

static int test_sim_wait_until(void) {
    uart_sim::Sim sim;
    sim.reset();

    ASSERT(sim.wait_until((uint16_t)1000));      // deadline ahead
    ASSERT(sim.now() == 1000);

    ASSERT(!sim.wait_until((uint16_t)999));       // already passed
    ASSERT(sim.take_late());
    ASSERT(sim.late_count() == 1);

    // Near the 16-bit wrap: now 65530, target 5 is 11 cycles ahead.
    sim.reset();
    sim.advance_to(65530);
    ASSERT(sim.wait_until((uint16_t)5));
    ASSERT(sim.now() == 65541);
    return 0;
}

static int test_sim_pull_down(void) {
    uart_sim::Sim sim;
    sim.reset();
    ASSERT(!sim.read());                          // no driver: pull-down
    sim.rp_drive(true, true);
    ASSERT(sim.read());
    sim.rp_drive(false, true);
    ASSERT(!sim.read());
    return 0;
}

static int test_sim_configure_needed(void) {
    // With IDLE enabled the TMC does not drive high before the start bit, so
    // releasing early leaves the pull-down in charge and no edge is visible.
    uart_sim::Sim sim;
    const uint8_t request[4] = {0x05, 0x00, 0x6C, 0x11};
    uint8_t reply[8];
    make_reply(reply);

    for (uint32_t bits = 0; bits < 4; ++bits) {
        sim.reset();
        const uint32_t end =
            sim.drive_request(request, 4, uart_sim::kBit250k, 0);
        sim.schedule_reply(end, reply, 8);
        sim.hold_then_release(end, bits * uart_sim::kBit250k);
        ASSERT(!sim.read());
    }
    return 0;
}

static int test_sim_calibrate_takeover(void) {
    uart_sim::Sim sim;
    const uint8_t request[4] = {0x05, 0x00, 0x6C, 0x11};
    uint8_t reply[8];
    make_reply(reply);

    // IDLE disabled, SENDDELAY = 4 bits: the TMC takes the line high one bit
    // after the request and holds it until the start bit.
    uint32_t first_high = 0xFFFFFFFFu;
    bool saw_high = false;
    uart_sim::set_collision_fatal(false);   // this test probes the collision
    for (uint32_t bits = 0; bits < 6; ++bits) {
        sim.reset();
        sim.configure_tmc(true, 4);
        const uint32_t end =
            sim.drive_request(request, 4, uart_sim::kBit250k, 0);
        sim.schedule_reply(end, reply, 8);
        sim.hold_then_release(end, bits * uart_sim::kBit250k);

        const bool high = sim.read();
        if (high && !saw_high) {
            first_high = bits;
            saw_high = true;
        }
        // Holding past the start bit drives into the TMC low: collision.
        if (bits > 4) {
            ASSERT(sim.line().collision_events() > 0);
        } else {
            ASSERT(sim.line().collision_events() == 0);
        }
    }
    uart_sim::set_collision_fatal(true);
    ASSERT(saw_high);
    ASSERT(first_high == 1);                      // takeover = request end + 1 bit
    return 0;
}

static int test_sim_read_bytes(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 4);

    const uint8_t request[4] = {0x05, 0x00, 0x6C, 0x11};
    uint8_t reply[8];
    make_reply(reply);
    const uint32_t end = sim.drive_request(request, 4, uart_sim::kBit250k, 0);
    sim.schedule_reply(end, reply, 8);
    sim.hold_then_release(end, 3 * uart_sim::kBit250k);
    ASSERT(sim.read());                           // TMC is driving high

    const tmc_uart_bits::SampleIo io = {&sim, sim_at};
    uint8_t out[8] = {};
    for (uint8_t n = 0; n < 8; ++n) {
        uint16_t start = 0;
        ASSERT(production_wait_start(&sim, n, &start));
        ASSERT(tmc_uart_bits::read_byte_8n1(io, start, uart_sim::kBit250k,
                                            &out[n]));
    }
    ASSERT(memcmp(out, reply, 8) == 0);
    ASSERT(sim.line().collision_events() == 0);
    ASSERT(sim.line().collision_cycles() == 0);
    return 0;
}

static int test_sim_no_reply(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 4);
    const uint8_t request[4] = {0x05, 0x00, 0x6C, 0x11};
    const uint32_t end = sim.drive_request(request, 4, uart_sim::kBit250k, 0);
    sim.hold_then_release(end, 3 * uart_sim::kBit250k);

    uint16_t start = 0;
    ASSERT(!production_wait_start(&sim, 0, &start));  // pull-down, no edge
    return 0;
}

/* US7 — the production 64-bit start window. Release the RP2040 high lead so
 * the reply start bit arrives `delay_bits` after the release: at the edge,
 * 3, 63 and 65 bits late, plus a slow reply. 63 must be found, 65 must not;
 * narrowing the window to two bits would lose the 3-bit and 63-bit cases. */
static bool reply_start_after(uint32_t delay_bits, uint32_t reply_num,
                              uint16_t* start_out) {
    uart_sim::TmcConfig cfg;
    cfg.reply_num = reply_num;
    cfg.idle_enabled = false;
    cfg.send_delay_bits = 66;
    /* The TMC takes the line high at the request end so the RP release below
     * leaves a driven high line; the start bit then arrives `delay_bits`
     * later. */
    cfg.takeover_bits = 0;
    uart_sim::Sim sim;
    sim.reset(cfg);
    const uint8_t request[4] = {0x05, 0x00, 0x6C, 0x11};
    uint8_t reply[8];
    make_reply(reply);
    const uint32_t end = sim.drive_request(request, 4, uart_sim::kBit250k, 0);
    sim.schedule_reply(end, reply, 8);
    sim.hold_then_release(end, (66u - delay_bits) * uart_sim::kBit250k);
    return production_wait_start(&sim, 1, start_out);
}

static int test_start_window(void) {
    uint16_t start = 0;
    ASSERT(reply_start_after(0, 97, &start));    // at the edge
    ASSERT(reply_start_after(3, 97, &start));    // 3 bits late
    ASSERT(reply_start_after(63, 97, &start));   // 63 bits late: inside 64
    ASSERT(!reply_start_after(65, 97, &start));  // 65 bits late: outside 64
    ASSERT(reply_start_after(3, 94, &start));    // slow (6 %) reply
    return 0;
}

static int reg_us1 = add_test("US1", test_sim_wait_until);
static int reg_us2 = add_test("US2", test_sim_pull_down);
static int reg_us3 = add_test("US3", test_sim_configure_needed);
static int reg_us4 = add_test("US4", test_sim_calibrate_takeover);
static int reg_us5 = add_test("US5", test_sim_read_bytes);
static int reg_us6 = add_test("US6", test_sim_no_reply);
static int reg_us7 = add_test("US7", test_start_window);
