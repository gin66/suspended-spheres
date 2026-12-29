#include "playback_bsp_pc.h"

#include <string.h>

#include "playback_bsp.h"

namespace playback_fake {

int decel_calls = 0;
bool enabled[4] = {false, false, false, false};
int enable_calls = 0;
int timed_calls = 0;
int timed_rc = 0;
int16_t last_steps = 0;
int32_t total_steps[4] = {0, 0, 0, 0};
uint8_t last_axis = 0;
uint16_t last_ticks = 0;
bool send_ok = true;
int send_calls = 0;
uint8_t last_out[8] = {};
int sine_stops = 0;
int64_t now_us = 0;

void reset() {
    decel_calls = 0;
    for (int i = 0; i < 4; ++i) enabled[i] = false;
    enable_calls = 0;
    timed_calls = 0;
    timed_rc = 0;
    last_steps = 0;
    for (int i = 0; i < 4; ++i) total_steps[i] = 0;
    last_axis = 0;
    last_ticks = 0;
    send_ok = true;
    send_calls = 0;
    memset(last_out, 0, sizeof(last_out));
    sine_stops = 0;
    now_us = 0;
}

}  // namespace playback_fake

namespace playback_bsp {
namespace {

bool op_axis_enabled(uint8_t axis) { return playback_fake::enabled[axis]; }
void op_set_axis_enabled(uint8_t axis, bool enable) {
    playback_fake::enabled[axis] = enable;
    ++playback_fake::enable_calls;
}
int op_timed_chunk(uint8_t axis, int16_t steps, uint16_t ticks) {
    ++playback_fake::timed_calls;
    playback_fake::last_steps = steps;
    playback_fake::last_ticks = ticks;
    playback_fake::last_axis = axis;
    if (axis < 4) playback_fake::total_steps[axis] += steps;
    return playback_fake::timed_rc;
}
int op_motor_for_field(int field) {
    return (field >= 0 && field < 4) ? field : -1;
}
bool op_send_miss(const uint8_t out[8]) {
    ++playback_fake::send_calls;
    memcpy(playback_fake::last_out, out, 8);
    return playback_fake::send_ok;
}
void op_sine_stop() { ++playback_fake::sine_stops; }
int64_t op_now_us() { return playback_fake::now_us; }
void op_decelerate_all() { ++playback_fake::decel_calls; }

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
