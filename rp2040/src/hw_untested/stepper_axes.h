#pragma once

#include <stdint.h>

class FastAccelStepper;

namespace stepper_axes {

void begin();
FastAccelStepper* axis(uint8_t index);
void setEnabled(bool enabled);
void setAxisEnabled(uint8_t index, bool enabled);
bool isAxisEnabled(uint8_t index);
bool isRunning(uint8_t index);
void setSpeed(uint8_t index, uint32_t speed_hz);
void setAcceleration(uint8_t index, uint32_t accel_steps_s2);
/* DIR-pin polarity for one axis. The panel stores it and pushes it as
 * PARAM/DIRPOL. Inverted swaps the DIR pin so a positive step count still
 * moves the load downward. Software does not carry a per-axis sign. */
void setDirPolarity(uint8_t index, bool inverted);
/* Decelerating stop that applies `accel_steps_s2` to this stop. FastAccelStepper
 * only adopts a new acceleration on the next move, so setAcceleration() alone
 * would leave stopMove() on the old ramp. */
void decelerate(uint8_t index, uint32_t accel_steps_s2);
bool move(uint8_t index, int32_t steps);
bool run(uint8_t index, bool forward);
void stop(uint8_t index);
void stopAll();
// Abrupt queue abort for the show path: no further timed command is added and
// the admission latch is rearmed so the next show can queue again.
void abortAll();
bool moveTo(uint8_t index, int32_t position);
int32_t currentPosition(uint8_t index);

// One fixed-duration chunk for the HBP2 playback path.  steps is signed and
// ticks is the chunk length in 16 MHz units.  Returns 0 when queued, a
// positive MoveTimedResultCode when the queue refused it, -1 when the axis is
// missing.  Direction-change pauses are retried here.
int timedChunk(uint8_t index, int16_t steps, uint16_t ticks);

}  // namespace stepper_axes
