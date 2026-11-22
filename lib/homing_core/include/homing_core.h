#pragma once

#include <stdint.h>

// Pure decision logic for the StallGuard homing search. No Arduino, no
// FastAccelStepper: the firmware feeds it the commanded travel, the DIAG
// level and the timers; the host tests drive it directly.
//
// There is deliberately no `isRunning()` input. FastAccelStepper can report
// not-running for a just-queued move, and treating that as "the move ended"
// put the firmware into FaultWait while the finite move kept running. The
// search is bounded by commanded travel instead: reach the cap, or stop
// making progress at all.
//
// DIAG is blanked through the acceleration ramp and the deceleration tail of
// the finite move. After that the *first* usable DIAG edge is the stop: there
// is no hold, duty count or majority test. The per-full-step torque ripple
// pulses DIAG every ~8 ms at 2000 µstep/s, so a sustained-low test can never
// be met.

namespace homing_core {

enum class Action : uint8_t {
    Continue,
    Accept,        // stop and record home
    RaiseCurrent,  // stop, raise the current and retry
    FaultTravel,   // commanded travel reached the cap
    FaultTimeout,  // search took too long
    FaultNoProgress,  // commanded travel stopped advancing before the cap
};

struct Params {
    int32_t max_travel_steps;
    uint32_t timeout_ms;
    uint32_t accel_blank_ms;   // blank DIAG through the acceleration ramp
    uint32_t progress_timeout_ms;
    int32_t settle_steps;      // ignore DIAG until this commanded travel
    int32_t decel_zone_steps;  // ignore DIAG here; the finite move is ending
};

struct State {
    uint32_t last_progress_ms;
    int32_t last_traveled;
};

// Reset the timers at the start of one search (or one current-retry).
void reset(State* state, uint32_t now_ms);

// Evaluate the search once. `elapsed_ms` is now_ms minus the search start;
// `traveled` is the commanded travel from the start; `diag` is the active-high
// DIAG level (the caller ORs the ISR-latched edge into it).
Action step(const Params& params, State* state, uint32_t now_ms,
            uint32_t elapsed_ms, int32_t traveled, bool diag,
            uint16_t current_ma, uint16_t run_ma);

// Pick SGTHRS from the free-running SG_RESULT mean measured over the
// calibration window. The DIAG/software threshold is 2*SGTHRS, placed at half
// the free mean: the sampled free dips stay above it (20 ms rows give minima
// 160/170/58 against means 228/183/100; the 8 ms ripple phase moves the sampled
// minimum, the mean is stable), while the stop falls below. 0 means the mean is
// unusable.
uint8_t adaptive_sgthrs_free_mean(uint16_t free_mean);

// Commanded travel of a trapezoidal FastAccelStepper move at `elapsed_ms`.
// Used instead of getCurrentPosition() in the search loop: that read drains the
// Pico PIO RX FIFO and can stall against the stepper task. The result is
// clamped to `cap`; the finite move itself is the hard bound.
int32_t travelAt(uint32_t elapsed_ms, uint32_t speed_hz, uint32_t accel_hz2,
                 int32_t cap);

}  // namespace homing_core
