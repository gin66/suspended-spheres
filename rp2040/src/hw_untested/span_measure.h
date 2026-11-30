#pragma once

#include <stdint.h>

// Double-home span measurement (motion_streaming_whitepaper.md §5.7).
//
// The doubled drive has one physical stop at the top.  A home in either
// direction goes down to the soft turnaround and back to that stop, so two
// homes in opposite directions measure the full endstop-to-endstop excursion.
// This module drives that sequence, stores the spool turns in homing, moves
// the axis to the bottom turnaround (turns / 2 from the top) and reports the
// result in a type-1 SPAN_REPORT frame.

namespace span_measure {

// Only one axis at a time. max_turns is the search cap for each of the two
// homes; it must exceed the expected endstop-to-endstop excursion.
bool start(uint8_t axis, uint16_t max_turns);

// Drive the sequence. Call from the main loop after homing::poll().
void poll();

// Abort a measurement in progress (STOP, re-identify, cancel).
void cancel();

bool busy();

}  // namespace span_measure
