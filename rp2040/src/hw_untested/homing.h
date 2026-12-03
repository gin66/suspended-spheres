#pragma once

#include <stdint.h>

#include "homing_core.h"

// StallGuard homing against the upper mechanical stop
// (doc/motion_streaming_whitepaper.md §5.7).
//
// The search uses the run current, StealthChop and a slow constant speed.
// DIAG is blanked through the acceleration ramp and the finite move's
// deceleration tail; after that the first usable DIAG edge is the stop (the
// per-full-step torque ripple pulses DIAG every ~8 ms at 2000 µstep/s, so no
// sustained-low hold is possible). The latched DIAG edge is the accept.
//
// With the band-calibrated Measure (bench `home`, measure_ms > 0) the axis
// first moves down the pre-down, runs a bounded Measure up over it less a 5 mm
// clearance converted with the axis steps/mm (5,333 -> 4,800 on the 30 mm
// spool; a full-length Measure would climb back to the stop when the ball
// starts there), retracts to the Measure start and only then runs the endstop
// Search from there. The Search prefix the Measure traversed is known free: a
// DIAG in it lowers SGTHRS and repeats the Search from the same start
// (max_adjust), so the first slow measurement is verified by the real search
// and the Search never accelerates into a stop that may be at the start.
//
// One SG_RESULT read per 20 ms fills the 1 s SG ring; with measure_ms == 0 the
// delayed mean adapts SGTHRS during the search. The progress line logs the SG
// values. The bench parameters come from
// doc/bench/tmc2209/2026-11-15-M0-SC-300-16-01: 100 mA lifts, 30 mA slips,
// and on that rig negative steps raise while positive steps drive into the
// bottom stop.
//
// One axis is homed at a time. A CAN HOME mask is queued and homed
// sequentially. Homing owns the axis: do not command move/run/mode/current on
// it while busy(). A STOP cancels the search and restores the normal current.

namespace homing {

// Bench: freeze the search SGTHRS (skip the adaptive rewrite) so a calibrated
// threshold can be tested. Not a production path.
void setSGHold(bool on);
bool sgHold();


enum class State : uint8_t {
    Idle,
    Search,
    Backoff,
    Fault,
};

// The bench/UI configuration is pure data; it lives in homing_core so the
// host tests can move and clamp it. The fixed SGTHRS = 90 bootstrap is
// calibrated on AX0 (c50, 300 mA, 2000 step/s): free lift SG 212-256, top stop
// 48-166 with dips to 0. Tune only from a logged `home` SG min/max.
using Config = homing_core::Config;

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
