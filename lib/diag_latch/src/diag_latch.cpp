#include "diag_latch.h"

namespace diag_latch {

void arm(State& s, int8_t axis) {
    s.watch = axis;
}

bool BSP_RAM(poll)(State& s, const bsp::Ops& o) {
    if (s.watch < 0) {
        return false;
    }
    const uint8_t pin = o.diag_pin(o.ctx, (uint8_t)s.watch);
    if (pin == 0xFFu) {
        return false;
    }
    const uint32_t events = o.gpio_irq_events(o.ctx, pin);
    if ((events & bsp::kEdgeRise) == 0) {
        return false;
    }
    o.gpio_irq_ack(o.ctx, pin, events);
    s.trip = true;
    return true;
}

bool take(State& s) {
    const bool tripped = s.trip;
    s.trip = false;
    return tripped;
}

}  // namespace diag_latch
