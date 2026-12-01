#pragma once

#include <stdint.h>

#include "bsp.h"

// Rising-edge DIAG latch policy. The platform BSP exposes only the raw
// registers (diag_pin, gpio_irq_events, gpio_irq_ack); this module owns the
// watch/take decision and the latch state. The state is passed in, never held
// in a module-global, so the host tests exercise the same code the firmware
// runs and `lib/bsp` stays stateless.
namespace diag_latch {

struct State {
    int8_t watch = -1;  // axis under observation; < 0 is disarmed
    bool trip = false;  // latched edge, consumed by take()
};

// Select the observed axis (-1 disarms). A pending trip is NOT cleared: the
// caller may not have taken it yet, and the hardware edge is already
// acknowledged, so clearing would lose it for good.
void arm(State& s, int8_t axis);

// Poll the armed axis for a rising edge. Acknowledges the register and latches
// the trip on the first edge. Returns true on this poll. Kept in RAM on the
// RP2040 because the wire engine calls it inside its bit-bang loop.
bool poll(State& s, const bsp::Ops& o);

// Return and clear the latched trip.
bool take(State& s);

}  // namespace diag_latch
