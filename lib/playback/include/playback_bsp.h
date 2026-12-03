#pragma once

#include <stdint.h>

// The playback module's platform boundary. `rp2040/src/hw_untested/
// playback_bsp.cpp` implements it with FastAccelStepper and the CAN driver;
// `tests/playback_bsp_pc.cpp` implements it against a fake for the host tests.
//
// Only hardware lives here. The show timeline, the miss report and the fault
// policy are in lib/playback.

namespace playback_bsp {

struct Ops {
    // FastAccelStepper (through stepper_axes).
    bool (*axis_enabled)(uint8_t axis);
    void (*set_axis_enabled)(uint8_t axis, bool enable);
    int (*timed_chunk)(uint8_t axis, int16_t steps, uint16_t ticks);

    // CAN driver.
    int (*motor_for_field)(int field);
    bool (*send_miss)(const uint8_t out[8]);

    // Other firmware modules, until they own a lib API.
    void (*sine_stop)();

    int64_t (*now_us)();

    /* Bring every axis to rest with a decelerating stop. Used on a lost
     * frame/master so the node stops within the configured acceleration and
     * keeps its position reference. */
    void (*decelerate_all)();
};

const Ops& ops();

}  // namespace playback_bsp
