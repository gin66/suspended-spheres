#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// The one hardware BSP instance. Only hw_untested/ may include this header.
const fly_bsp::Ops& fly_hw_bsp();

// Live DIAG pin level (1 = asserted) for the home trace. Read-only; it does
// not take the latch, so it is safe to call every poll.
bool fly_hw_diag_level(uint8_t axis);
