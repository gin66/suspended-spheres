#include "fly_safety.h"

namespace fly_safety {

GuardAction guard_on_diag(uint8_t latch_mask, uint8_t running_mask) {
    GuardAction action = {};
    action.abort_mask = (uint8_t)(latch_mask & running_mask) &
                        (uint8_t)((1u << fly_bsp::kAxisCount) - 1u);
    action.invalidate_mask = action.abort_mask;
    action.stop_generators = action.abort_mask != 0;
    action.fault = action.abort_mask != 0;
    return action;
}

bool bootloader_step(const fly_bsp::Ops& ops) {
    uint8_t moving = 0;
    for (uint8_t axis = 0; axis < fly_bsp::kAxisCount; ++axis) {
        if (!ops.stepper_stopped(ops.ctx, axis)) {
            moving |= (uint8_t)(1u << axis);
        }
    }
    if (moving != 0) {
        for (uint8_t axis = 0; axis < fly_bsp::kAxisCount; ++axis) {
            if ((moving & (uint8_t)(1u << axis)) != 0) {
                ops.stepper_stop(ops.ctx, axis);
            }
        }
        return false;
    }
    ops.drivers_enable(ops.ctx, false);
    ops.request_bootloader_reset(ops.ctx);
    return true;
}

}  // namespace fly_safety
