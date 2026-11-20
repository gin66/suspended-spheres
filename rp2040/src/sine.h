#pragma once

#include <stdint.h>

// Local sine playback for the bench console. Starts at the current position
// as the upper crest and drives one axis with fixed-duration timed chunks, the
// same FasTimed path as HBP2. This is a bench tool, not the show path.
namespace sine {

void begin();

// amp_mm is the peak displacement below the start; the load spans 2*amp_mm.
// up_sign is the homing up direction (-1 or +1); the sine always moves down
// from the crest. Returns false with a printed reason when rejected.
bool start(uint8_t axis, uint32_t amp_mm, uint32_t period_ms, uint32_t circ_mm,
           int8_t up_sign, uint32_t cycles);

void stop();
void poll();
bool active();
uint8_t faultFlags();
void printState();

}  // namespace sine
