#include "bsp.h"

// Shared DIAG watch/latch policy. The platforms expose only the raw registers
// (diag_pin, gpio_irq_events, gpio_irq_ack); this is the one implementation of
// the rising-edge latch, compiled for the RP2040 and the host tests alike.

namespace bsp {

namespace {

int8_t s_watch = -1;
bool s_trip = false;

}  // namespace

void BSP_RAM(diag_watch)(int8_t axis) {
    // Only select the observed axis. A pending trip is NOT cleared here: the
    // caller may not have taken it yet, and the hardware edge is already
    // acknowledged, so clearing would lose the edge for good.
    s_watch = axis;
}

bool BSP_RAM(diag_tripped)() {
    if (s_watch < 0) {
        return false;
    }
    const Ops& o = ops();
    const uint8_t pin = o.diag_pin(o.ctx, (uint8_t)s_watch);
    if (pin == 0xFFu) {
        return false;
    }
    const uint32_t events = o.gpio_irq_events(o.ctx, pin);
    if ((events & kEdgeRise) == 0) {
        return false;
    }
    o.gpio_irq_ack(o.ctx, pin, events);
    s_trip = true;
    return true;
}

bool BSP_RAM(diag_trip_taken)() {
    const bool tripped = s_trip;
    s_trip = false;
    return tripped;
}

}  // namespace bsp
