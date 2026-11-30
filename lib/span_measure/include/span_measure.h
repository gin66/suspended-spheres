#pragma once

#include <stdint.h>

// Endstop-to-endstop span measurement module. It owns the double-home
// sequencer and calls the platform through `span_measure_bsp`.

namespace span_measure {

bool start(uint8_t axis, uint16_t max_turns);
void poll();
void cancel();
bool busy();

}  // namespace span_measure
