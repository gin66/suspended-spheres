#pragma once

#include "fly_bsp.h"

// The one hardware BSP instance. Only hw_untested/ may include this header.
const fly_bsp::Ops& fly_hw_bsp();
