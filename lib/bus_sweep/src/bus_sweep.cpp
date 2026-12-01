#include "bus_sweep.h"

#include "tmc_uart_bits.h"
#include "tmc_wire.h"

namespace bus_sweep {

namespace {

// Wait `cycles` 16-bit SysTick cycles, chunked under the signed half-wrap a
// single deadline can decode.
void wait_cycles(const bsp::Ops& o, uint32_t cycles) {
    while (cycles > 0) {
        const uint16_t chunk = cycles > 30000u ? 30000u : (uint16_t)cycles;
        o.wait_until16(o.ctx, (uint16_t)(o.cycles_now16(o.ctx) + chunk));
        cycles -= chunk;
    }
}

}  // namespace

void run(const Io& io, Report report) {
    const bsp::Ops& o = *io.ops;
    const uint8_t address = io.address;
    const uint16_t bit = io.bit_cycles;
    const uint32_t hz = o.clock_hz(o.ctx);
    const uint32_t pre_idle = hz / 1000u ? hz / 1000u : 1000u;  // 1 ms
    const uint16_t settle =
        (uint16_t)((hz / 100000u) ? (hz / 100000u) : 1u);       // 10 us

    uint8_t req[8];
    const uint32_t len = tmc_uart_bits::encode(address, 0x00, 0, false, req);
    uint8_t bits[8 * 10];
    const size_t nbits = tmc_wire::build_bits(req, len, bits);
    constexpr uint16_t kMaxHalfBits = 80;  // x up to 40 bits, 0.5 step
    constexpr uint16_t kMonitorQ = 512;    // up to 128 bits to the start

    for (uint8_t sd = 0; sd <= 15; ++sd) {
        if (!io.set_send_delay(io.ctx, sd)) {
            report(io.ctx, sd, -2, -1);
            continue;
        }
        bool found = false;
        for (uint16_t half = 1; half <= kMaxHalfBits && !found; ++half) {
            const uint32_t hold = (uint32_t)bit * half / 2u;
            o.gpio_drive(o.ctx, io.pin, true, true);
            wait_cycles(o, pre_idle);
            const uint32_t irq = o.irq_save(o.ctx);
            uint16_t t = o.cycles_now16(o.ctx);
            for (size_t k = 0; k < nbits; ++k) {
                o.gpio_drive(o.ctx, io.pin, true, bits[k] != 0);
                t = (uint16_t)(t + bit);
                o.wait_until16(o.ctx, t);
            }
            t = (uint16_t)(t + (uint16_t)hold);
            o.wait_until16(o.ctx, t);
            // Release with the internal pull-up off, so a high means the TMC
            // is driving and a low means it is not (the external network pulls
            // down); the internal pull would otherwise mask "not driving".
            o.gpio_pull_none(o.ctx, io.pin);
            o.gpio_drive(o.ctx, io.pin, false, true);
            t = (uint16_t)(t + settle);
            o.wait_until16(o.ctx, t);
            const bool driving = o.gpio_read(o.ctx, io.pin);
            int to_start = -1;
            if (driving) {
                for (uint16_t q = 0; q < kMonitorQ; ++q) {
                    t = (uint16_t)(t + (bit >> 2));
                    o.wait_until16(o.ctx, t);
                    if (!o.gpio_read(o.ctx, io.pin)) {
                        to_start = (int)(q + 1u);
                        break;
                    }
                }
            }
            // Let the TMC finish any reply it is still clocking before taking
            // the line back; driving high over its low data bits would clash.
            wait_cycles(o, (uint32_t)bit * 120u);
            o.irq_restore(o.ctx, irq);
            o.gpio_pull_up(o.ctx, io.pin);
            o.gpio_drive(o.ctx, io.pin, true, true);
            if (driving) {
                report(io.ctx, sd, (int)half * 5, to_start);
                found = true;
            }
        }
        if (!found) {
            report(io.ctx, sd, -1, -1);
        }
    }
}

}  // namespace bus_sweep
