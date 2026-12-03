#include "playback_bsp.h"

#include <pico/stdlib.h>

#include "can_node.h"
#if !defined(SS_RELEASE)
#include "sine.h"
#endif
#include "stepper_axes.h"

// Platform implementation of the playback BSP. No show policy here: the
// module in lib/playback owns it. The stepper calls go through stepper_axes
// (FastAccelStepper); the CAN calls are the driver.

namespace playback_bsp {
namespace {

bool op_axis_enabled(uint8_t axis) { return stepper_axes::isAxisEnabled(axis); }
void op_set_axis_enabled(uint8_t axis, bool enable) {
    stepper_axes::setAxisEnabled(axis, enable);
}
int op_timed_chunk(uint8_t axis, int16_t steps, uint16_t ticks) {
    return stepper_axes::timedChunk(axis, steps, ticks);
}
int op_motor_for_field(int field) { return can_node::motor_for_field(field); }
bool op_send_miss(const uint8_t out[8]) {
    const int bid = can_node::assigned_board_id();
    if (bid < 0) return false;
    const int id = mc_id_make(bid, MC_TYPE_MISS);
    if (id < 0) return false;
    return can_node::send((uint16_t)id, out, 8);
}
#if !defined(SS_RELEASE)
void op_sine_stop() { sine::stop(); }
#else
void op_sine_stop() {}
#endif
int64_t op_now_us() { return time_us_64(); }
void op_decelerate_all() {
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        stepper_axes::decelerate(i, (uint32_t)mc_stop_decel_steps_s2(i));
    }
}

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {
        op_axis_enabled,
        op_set_axis_enabled,
        op_timed_chunk,
        op_motor_for_field,
        op_send_miss,
        op_sine_stop,
        op_now_us,
        op_decelerate_all,
    };
    return s_ops;
}

}  // namespace playback_bsp
