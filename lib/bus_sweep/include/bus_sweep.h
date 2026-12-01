#pragma once

#include <stdint.h>

#include "bsp.h"

// Bench-only bus timing sweep. It sends a read request and releases the line
// after x = 0.5, 1.0, 1.5, ... bit times, looking for the point where the TMC
// starts driving the line (high takeover) and then when its start bit falls
// (low). It never raises x while the line is seen high, so it does not drive
// against the TMC. The same source runs on the PC simulator (whose collision
// detector rejects any RP2040/TMC opposite-drive) and on the RP2040.
namespace bus_sweep {

struct Io {
    const bsp::Ops* ops;
    void* ctx;                // passed to set_send_delay and report
    uint8_t pin;              // the TMC single-wire pad
    uint16_t bit_cycles;      // one bit, clk_sys cycles
    uint8_t address;          // TMC UART address
    bool (*set_send_delay)(void* ctx, uint8_t sd);  // 0..15, verified write
};

// takeover_x10: x*10 bits at the takeover, or -1 when no takeover was seen.
// start_q: quarter-bit steps from the release sample to the start low, or -1.
using Report = void (*)(void* ctx, uint8_t sd, int takeover_x10, int start_q);

void run(const Io& io, Report report);

}  // namespace bus_sweep
