#pragma once

#include <stdint.h>

// StallGuard homing against the upper mechanical stop
// (doc/motion_streaming_whitepaper.md §5.7).
//
// The search uses the lowest current that reliably lifts the ball, StealthChop
// and a slow constant speed. DIAG is blanked through the acceleration ramp and
// the finite move's deceleration tail; after that the first usable DIAG edge
// is the stop (the per-full-step torque ripple pulses DIAG every ~8 ms at
// 2000 µstep/s, so no sustained-low hold is possible). The latched DIAG edge
// and one SG_RESULT read per 20 ms feed the decision; the progress line logs
// the SG values for calibration. On an immediate assert the current is raised
// in small steps up to the normal run current. The bench parameters come from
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
    uint16_t microsteps = 16;           // current driver setting for the cap
    int32_t  max_travel_steps = 128000; // 40 turns at 16 ustep; span overrides
    /* Backoff below the stop. 0 derives 60 mm from the per-axis calibration.
     * For the double home the reversed pre-retract moves toward the stop by
     * `pre_down_steps`, so keep backoff > pre-down. */
    int32_t  backoff_steps = 0;
    /* The 50 mm pre-down plus the 40 mm DIAG-free window replace the old
     * free-running/early-stall gates: after the calibration the first usable
     * DIAG edge is the stop. */
    int8_t   up_sign = 0;               // 0 = per-axis bench default; else +/-1
    /* Free path before the search: move this far down first. -1 derives
     * 50 mm from the per-axis calibration; 0 disables. The 50 mm keeps the
     * 30..40 mm calibration window clear of the stop when the ball starts at
     * the top. */
    int32_t  pre_down_steps = -1;
    /* Ignore DIAG until the up search has covered this distance, so the
     * acceleration ramp and the calibration window cannot look like a stall.
     * -1 derives 40 mm; 0 off. The firmware adds a 2 mm blanking. */
    int32_t  settle_steps = -1;
    /* SG_RESULT measurement window inside the ignored distance. -1 derives
     * 30..40 mm; 0 disables the adaptive threshold. */
    int32_t  cal_start_steps = -1;
    int32_t  cal_end_steps = -1;
    /* Read SG_RESULT for the whole search and record the trace. Off (the
     * production default) reads only `cal_start..cal_end` to set the per-axis
     * SGTHRS and then leaves the rest of the search and the stop UART-free. */
    bool     monitor_sg = false;
    uint32_t settle_ms = 10000;         // hold at the stop before retract
    uint32_t timeout_ms = 90000;        // search timeout
    /* When false, max_travel_steps is used verbatim and the per-axis span
     * turns are ignored. The double-home measurement sets this so it can
     * search the full endstop-to-endstop excursion even above the stored
     * span. */
    bool     use_span_cap = true;
};

const Config& defaults();
void setDefaults(const Config& config);

/* Derived default geometry in steps for this axis: r = 50 mm pre-down and
 * b = 60 mm backoff unless the Config overrides them. The double-home check
 * requires b > r. */
int32_t defaultPreDownSteps(uint8_t axis);
int32_t defaultBackoffSteps(uint8_t axis);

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

// Emergency/reinit escape: abandon the search/restore state without touching
// the TMC.  The caller reinitializes the driver and disables the axes.  The
// home reference is invalidated.
void abort();

bool busy();
bool faulted();

// Bit n is set when axis n has a valid home reference (top position).
uint8_t homedMask();
// Drop the home reference for the axes in mask (bit per axis) without touching
// the drivers. A DIAG hit outside homing uses this: the assertion is not proof
// that the axis reached the top, so the axis must be homed again.
void invalidate(uint8_t axis_mask);
State state();
uint8_t activeAxis();

// Steps from the last ok home: 0 at the stop, +backoff after the backoff move.
int32_t homePositionSteps();

// Step sign toward the top for this axis (+1/-1), including the bench override.
int8_t upSign(uint8_t axis);

// Commanded position at the last accepted stop, read before the position is
// zeroed. The double-home measurement uses the second home's value as N: the
// first home zeroed the stop, so the position at the next stop is the full
// excursion. 0 before the first home.
int32_t lastAcceptPositionSteps();

void printState();

/* Position-stamped SG_RESULT trace from the last search, ring buffer. Entries
 * are (commanded travel, SG_RESULT, DIAG threshold). Cleared at the start of
 * each axis home; dump with `home log` while idle. */
void logClear();
void logPrint();

}  // namespace homing
