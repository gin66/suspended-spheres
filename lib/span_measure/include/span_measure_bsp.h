#pragma once

#include <stdint.h>

// Platform boundary for the span-measurement module. rp2040 implements it
// with homing, FastAccelStepper and the CAN span report; the host tests
// implement it with a fake.

namespace span_measure_bsp {

struct HomingDefaults {
    int32_t backoff_steps;
    int32_t pre_down_steps;
    uint32_t speed_hz;
    uint32_t accel_hz2;
    uint32_t fast_speed_hz;   /* nominal fast move, not the search speed */
    uint32_t fast_accel_hz2;
    int8_t up_sign;   /* mechanical step sign toward the top stop */
};

struct Ops {
    uint32_t (*now_ms)();
    uint16_t (*microsteps)(uint8_t axis);
    bool (*driver_ready)(uint8_t axis);
    bool (*stepper_axis_valid)(uint8_t axis);
    bool (*stepper_running)(uint8_t axis);
    void (*stepper_stop)(uint8_t axis);
    bool (*stepper_move)(uint8_t axis, int32_t steps);
    void (*stepper_set_speed)(uint8_t axis, uint32_t hz);
    void (*stepper_set_accel)(uint8_t axis, uint32_t hz2);

    bool (*homing_faulted)();
    bool (*homing_busy)();
    void (*homing_cancel)();
    bool (*homing_start)(uint8_t axis, int8_t up_sign, int32_t max_travel_steps);
    /* Final forward search from just below the top: no pre-down/Measure, the
     * SGTHRS calibrated by the preceding reverse home. */
    bool (*homing_start_final)(uint8_t axis, int8_t up_sign,
                               int32_t max_travel_steps);
    int32_t (*homing_last_accept_position)();
    HomingDefaults (*homing_defaults)(uint8_t axis);
    bool (*homing_set_span_turns)(uint8_t axis, uint16_t turns);

    // Print and send the final status (0 = ok, 1 = failed, 2 = cancelled).
    void (*send_report)(uint8_t axis, uint8_t status, uint16_t turns_x100,
                        int32_t accept_steps);
};

const Ops& ops();

}  // namespace span_measure_bsp
