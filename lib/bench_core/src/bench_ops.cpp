#include "bench_ops.h"

#include "playback.h"
#include "sine.h"
#include "span_measure.h"

namespace bench_ops {

bool homeStart(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl,
               const bench_core::HomeArg& arg, uint16_t microsteps) {
    homing::Config config =
        bench_core::home_config(arg, homing::defaults(homing_ctrl));
    config.microsteps = microsteps;
    playback::stop();
    sine::stop();
    return homing::start(homing_ctrl, ops, (uint8_t)(1u << arg.axis), &config);
}

void homeCancel(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl) {
    homing::cancel(homing_ctrl, ops);
}

bool spanRun(uint8_t axis, uint16_t turns) {
    playback::stop();
    sine::stop();
    return span_measure::start(axis, turns);
}

void stopAxis(const fly_bsp::Ops& ops, uint8_t axis) {
    ops.stepper_stop(ops.ctx, axis);
}

void stopAll(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl) {
    if (homing::busy(homing_ctrl)) homing::cancel(homing_ctrl, ops);
    span_measure::cancel();
    playback::stop();
    sine::stop();
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        ops.stepper_stop(ops.ctx, i);
    }
}

}  // namespace bench_ops
