#pragma once

#include <stdint.h>

// StallGuard homing against the upper mechanical stop
// (doc/motion_streaming_whitepaper.md §5.7).
//
// The search uses the lowest current that reliably lifts the ball, StealthChop
// and a slow constant speed, and detects the stop from a StallGuard assert
// sustained over `stall_hold_ms` after a free-running interval (a single SG
// sample is noise). The latched DIAG edge and one SG_RESULT read per 20 ms
// feed the decision; the progress line logs the SG values for calibration. On
// an immediate assert the current is raised in small steps up to the normal
// run current. The bench parameters come from
// doc/bench/tmc2209/2026-11-15-M0-SC-300-16-01: 100 mA lifts, 30 mA slips,
// and on that rig negative steps raise while positive steps drive into the
// bottom stop.
//
// One axis is homed at a time. A CAN HOME mask is queued and homed
// sequentially. Homing owns the axis: do not command move/run/mode/current on
// it while busy(). A STOP cancels the search and restores the normal current.

namespace homing {

enum class State : uint8_t {
    Idle,
    Search,
    Backoff,
    Fault,
};

struct Config {
    uint16_t start_ma = 300;      // lowest current with a usable top SG signal
    uint16_t step_ma = 25;        // escalation step on an immediate assert
    /* Fixed homing stall level, SGTHRS = 90 so DIAG and the software compare
     * both trip at 180. Measured 2026-11-20 on AX0 (c50, 300 mA, 2000
     * step/s): free lift SG 212-256, top stop oscillates 48-166 with dips to
     * 0. Threshold 30 never saw a sustained stall; 180 sits 32 counts below
     * the free floor and 14 above the top peak. Tune only from a logged
     * `home` SG min/max. */
    uint8_t  sgthrs = 90;
    uint32_t speed_hz = 2000;     // 78 mm/s: SG amplitude and spot the top
    uint32_t accel_hz2 = 2000;    // reach 2000 step/s in 1 s
    int32_t  min_travel_steps = 16000;  // retired; accept is gated by min_free_ms
    int32_t  max_travel_steps = 128000; // 40 turns; N = 2L/C on the doubled drive
    int32_t  backoff_steps = 3200;      // one turn / 126 mm below the stop
    /* Reject a brief excursion: the stall must be present this long before
     * the stop is accepted. DIAG is latched in the ISR and polled every
     * ~1 ms; the 20 ms SG_RESULT read is only the fallback. At 2000 step/s
     * 10 ms is ~20 steps (0.31 mm at 64 steps/mm). */
    uint32_t stall_hold_ms = 10;
    /* The 30 mm pre-down plus the 40 mm DIAG-free window replace the old
     * free-running/early-stall gates: after the calibration a held DIAG is
     * the stop. */
    uint32_t min_free_ms = 0;
    uint32_t immediate_hold_ms = 0;
    int8_t   up_sign = -1;              // step sign toward the top stop
    /* Free path before the search: move this far down first. -1 derives
     * 30 mm from the per-axis calibration; 0 disables. */
    int32_t  pre_down_steps = -1;
    /* Ignore DIAG until the up search has covered this distance, so the
     * acceleration ramp and the calibration window cannot look like a stall.
     * -1 derives 40 mm; 0 off. The firmware adds a 2 mm blanking. */
    int32_t  settle_steps = -1;
    /* SG_RESULT measurement window inside the ignored distance. -1 derives
     * 30..40 mm; 0 disables the adaptive threshold. */
    int32_t  cal_start_steps = -1;
    int32_t  cal_end_steps = -1;
    uint32_t timeout_ms = 90000;        // search timeout
};

const Config& defaults();
void setDefaults(const Config& config);

/* Per-axis measured endstop-to-endstop span in spool rotations. 0 uses the
 * default cap. The homing cap and timeout are derived from it. */
bool setSpanTurns(uint8_t axis, uint16_t turns);
uint16_t spanTurns(uint8_t axis);

// Queue mask (bit 0 = axis 0). Returns false if busy, the mask is empty, or an
// axis is not ready/running. `override` may be null.
bool start(uint8_t axis_mask, const Config* override_config = nullptr);

// Drive the state machine. Call from the main loop after tmc2209::poll().
void poll(uint32_t now_ms);

// Stop the search and restore the normal current/mode. Safe when idle.
void cancel();

bool busy();
bool faulted();
State state();
uint8_t activeAxis();

// Steps from the last ok home: 0 at the stop, +backoff after the backoff move.
int32_t homePositionSteps();

void printState();

}  // namespace homing
