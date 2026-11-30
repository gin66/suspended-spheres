#pragma once

#include <stdint.h>

// Endstop-to-endstop span measurement module. It owns the double-home
// sequencer and calls the platform through `span_measure_bsp`.

namespace span_measure {

bool start(uint8_t axis, uint16_t max_turns);
void poll();
void cancel();
bool busy();

// Human-readable report line (no newline). status 0 is "ok"; any other value
// is "failed". The fractional turns part is printed without zero padding, as
// the bench console always did. Returns the length, or 0 when `cap` is too
// small (`out[0]` is then set to '\0').
uint32_t format_report(uint8_t axis, uint8_t status, uint16_t turns_x100,
                       int32_t accept_steps, char* out, uint32_t cap);

}  // namespace span_measure
