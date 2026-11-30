#pragma once

#include <stdint.h>

// Pure decision logic for the StallGuard homing search. No Arduino, no
// FastAccelStepper: the firmware feeds it the commanded travel, the latched
// DIAG edge and the timers; the host tests drive it directly.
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
// `traveled` is the commanded travel from the start; `diag` is true for a
// latched DIAG rising edge (or a DIAG abort of the SG read).
Action evaluate(const Params& params, State* state, uint32_t now_ms,
            uint32_t elapsed_ms, int32_t traveled, bool diag,
            uint16_t current_ma, uint16_t run_ma);

// Pick SGTHRS from the free-running SG_RESULT mean measured over the
// calibration window. The DIAG/software threshold is 2*SGTHRS, placed at half
// the free mean: the sampled free dips stay above it (20 ms rows give minima
// 160/170/58 against means 228/183/100; the 8 ms ripple phase moves the sampled
// minimum, the mean is stable), while the stop falls below. 0 means the mean is
// unusable.
uint8_t adaptive_sgthrs_free_mean(uint16_t free_mean);

// ---------------------------------------------------------------------------
// SG ring: 100 buckets of 10 ms. The constants are sized from the spool
// table in doc/todo.md §0.1: a 10 ms bucket moves 0.1875 mm on the c30 spool
// and 0.50 mm on the c80 target spool, while one full step (8 ms) moves
// 0.15 mm and 0.40 mm. A bucket cannot smooth the 8 ms full-step ripple;
// the SGTHRS deadband does that.
constexpr uint32_t kBucketMs = 10;
constexpr uint8_t kRingBuckets = 100;
constexpr int32_t kSgthrsDeadband = 4;
static_assert(kBucketMs * kRingBuckets == 1000,
              "the SG ring must span one second");

struct SgRing {
    uint16_t buckets[kRingBuckets];
    uint32_t sum;
    uint16_t count;
    uint32_t bucket_start_ms;
    uint8_t head;      // next bucket to write
    uint8_t completed; // saturates at kRingBuckets
    bool started;      // false until the first sample
};

void sg_ring_reset(SgRing* ring);

// Record one successful SG_RESULT read into the open bucket. Do not call on a
// failed read or a DIAG abort.
void sg_ring_sample(SgRing* ring, uint16_t sg, uint32_t now_ms);

// Close every bucket whose 10 ms window has ended. Returns the number stored.
// An empty bucket copies the previous average once a bucket exists.
uint8_t sg_ring_roll(SgRing* ring, uint32_t now_ms);

// False until 100 buckets are complete. Then returns the oldest completed
// bucket: (head - kRingBuckets) mod kRingBuckets. It never returns the open
// bucket.
bool sg_ring_delayed(const SgRing& ring, uint16_t* sg);

enum class SgthrsAction : uint8_t {
    Hold,
    Write,
};

struct SgthrsDecision {
    SgthrsAction action;
    uint8_t candidate;
};

// One decision per roll. Hold while the free mean is unusable or the candidate
// moves the SGTHRS byte by 4 or less.
SgthrsDecision sgthrs_decision(uint8_t written, uint16_t delayed_sg);

// Commanded travel of a trapezoidal FastAccelStepper move at `elapsed_ms`.
// Used instead of getCurrentPosition() in the search loop: that read drains the
// Pico PIO RX FIFO and can stall against the stepper task. The result is
// clamped to `cap`; the finite move itself is the hard bound.
int32_t travelAt(uint32_t elapsed_ms, uint32_t speed_hz, uint32_t accel_hz2,
                 int32_t cap);

}  // namespace homing_core
