#pragma once

#include <stdint.h>

// Platform boundary for the bench-cosine module. rp2040 implements it with
// FastAccelStepper, tmc2209 and homing/playback state; the host tests
// implement it with a fake.

namespace sine_bsp {

struct Ops {
    uint16_t (*microsteps)(uint8_t axis);
    bool (*driver_ready)(uint8_t axis);
    bool (*axis_running)(uint8_t axis);
    int32_t (*axis_position)(uint8_t axis);
    void (*set_axis_enabled)(uint8_t axis, bool enable);
    void (*abort_all)();
    int (*timed_chunk)(uint8_t axis, int16_t steps, uint16_t ticks);

    bool (*homing_busy)();
    uint16_t (*span_turns)(uint8_t axis);
    bool (*playback_active)();

    void (*log)(const char* text);
};

const Ops& ops();

}  // namespace sine_bsp
