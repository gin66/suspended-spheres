#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// The one hardware BSP instance. Only hw_untested/ may include this header.
// fly_bsp::Ops is the whole interface: no other header here publishes a pin
// level, a latch, a position or a counter.
const fly_bsp::Ops& fly_hw_bsp();
