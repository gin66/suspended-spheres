#pragma once

#include <stdint.h>

// Endstop-to-endstop span measurement module. It owns the double-home
// sequencer and calls the platform through `span_measure_bsp`.

namespace span_measure {

// Time the final home holds at the stop before retract: two short homes per
// double-home. This is policy, so it is a lib value, not a BSP literal.
constexpr uint32_t kSettleMs = 1000;

// One axis as a mask bit and one CAN payload, named here so the BSP does not
// carry those literals.
inline uint8_t axisMask(uint8_t axis) { return (uint8_t)(1u << axis); }
constexpr uint8_t kPayloadBytes = 8;

bool start(uint8_t axis, uint16_t max_turns);

/* Nominal fast moves are in millimetres/second; convert with the axis
 * steps/mm (Q16.16) and floor at 1000 Hz. */
uint32_t fast_speed_hz(int32_t steps_per_mm_q16, uint16_t fast_speed_mm_s);
uint32_t fast_accel_hz2(int32_t steps_per_mm_q16, uint16_t fast_accel_mm_s2);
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
