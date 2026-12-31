#pragma once

#include <stdint.h>

// Host fake for the playback BSP. The module under test is lib/playback; the
// test scripts these globals and inspects the recorded calls.

namespace playback_fake {

extern int decel_calls;
extern bool enabled[4];
extern int enable_calls;
extern int timed_calls;
extern int timed_rc;
extern int16_t last_steps;
/* Cumulative commanded steps per axis (todo/40-41 stroke repro): the precaution
 * property is about where the show commands the steppers to, not one chunk. */
extern int32_t total_steps[4];
extern uint8_t last_axis;
/* Last chunk's tick count. */
extern uint16_t last_ticks;
extern bool send_ok;
extern int send_calls;
extern uint8_t last_out[8];
extern int sine_stops;
extern int64_t now_us;

void reset();

}  // namespace playback_fake
