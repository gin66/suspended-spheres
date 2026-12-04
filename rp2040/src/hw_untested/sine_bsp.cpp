#include "sine_bsp.h"

#include <Arduino.h>

#include "homing.h"
#include "homing_ctrl.h"
#include "playback.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "fly_log.h"

// Platform implementation of the bench-cosine BSP. The waveform and chunk
// state live in lib/sine.

namespace sine_bsp {
namespace {

uint16_t op_microsteps(uint8_t axis) { return tmc2209::microsteps(axis); }
bool op_ready(uint8_t axis) { return tmc2209::ready(axis); }
bool op_running(uint8_t axis) { return stepper_axes::isRunning(axis); }
int32_t op_position(uint8_t axis) {
    return stepper_axes::currentPosition(axis);
}
void op_set_enabled(uint8_t axis, bool enable) {
    stepper_axes::setAxisEnabled(axis, enable);
}
void op_abort_all() { stepper_axes::abortAll(); }
int op_timed_chunk(uint8_t axis, int16_t steps, uint16_t ticks) {
    return stepper_axes::timedChunk(axis, steps, ticks);
}
bool op_homing_busy() { return homing::busy(homing_ctrl); }
uint16_t op_span_turns(uint8_t axis) {
    return homing::spanTurns(homing_ctrl, axis);
}
bool op_playback_active() { return playback::active(); }
void op_log(const char* text) { fly_log("%s\n", text); }

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {
        op_microsteps,     op_ready,       op_running,       op_position,
        op_set_enabled,    op_abort_all,   op_timed_chunk,   op_homing_busy,
        op_span_turns,     op_playback_active, op_log,
    };
    return s_ops;
}

}  // namespace sine_bsp
