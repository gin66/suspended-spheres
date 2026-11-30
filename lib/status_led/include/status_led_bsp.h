#pragma once

#include <stdint.h>

// Platform boundary for the status-LED module. rp2040 implements it with the
// LED GPIO; the host tests implement it with a fake.

namespace status_led_bsp {

struct Ops {
    void (*init_pin)();          // configure the LED pin as an output, low
    void (*set_pin)(bool on);
    uint32_t (*now_ms)();
};

const Ops& ops();

}  // namespace status_led_bsp
