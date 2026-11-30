#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Safety policy for the Fly node: the runtime endstop guard and the
// bootloader entry order. Pure over the BSP. No Arduino, no Pico SDK, no
// FastAccelStepper.

namespace fly_safety {

struct GuardAction {
    uint8_t abort_mask;       // running axes whose DIAG latch is set
    uint8_t invalidate_mask;  // the same axes: drop their home reference
    bool stop_generators;     // true when abort_mask is non-zero
    bool fault;               // true in the same case
};

// `latch_mask` is the set of DIAG rising-edge latches; `running_mask` is the
// set of axes whose stepper is running. An event on a non-running axis
// produces an empty action.
GuardAction guard_on_diag(uint8_t latch_mask, uint8_t running_mask);

// One poll of the "stop, wait until stopped, disable, then reset" order.
// Returns true only in the poll that disables the drivers and requests the
// reset (the hardware does not return from the reset).
bool bootloader_step(const fly_bsp::Ops& ops);

}  // namespace fly_safety
