#include "homing.h"
#include "motion_core.h"

#include <Arduino.h>
#include <FastAccelStepper.h>

#include "board_pins.h"
#include "homing_core.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace homing {
namespace {

// Measured 2026-11-15 (M0, NEMA-17 pancake, 40 mm spool): negative steps raise
// and positive steps drive into the bottom stop. Flip this for an axis wound
// the other way.

// One SG_RESULT read takes ~1.5-1.9 ms with interrupts masked. At 20 ms the
// search spends under 10 % in the read and has a fine enough grid for the
// sustained-stall filter. DIAG is latched in the GPIO ISR, so a pulse shorter
// than this interval is still seen.
constexpr uint32_t kSgSampleMs = 20;

// Search phases. FaultWait / CancelWait only wait for the axis to stop before
// restoring the normal current and chopper mode; the mode write is only legal
// with the axis stopped.
enum class Phase : uint8_t {
    Idle,
    PreDown,
    Search,
    RaiseWait,
    StopWait,
    Backoff,
    FaultWait,
    CancelWait,
    Fault,
};

Config s_defaults;
Config s_config;

/* Step sign toward the upper stop, per drive, measured on the bench:
 * AX0 = -1, AX1 = +1, AX2 = +1.  AX3 follows AX0's wiring until measured. */
constexpr int8_t kAxisUpSign[tmc2209::kDriverCount] = {-1, +1, +1, -1};
int8_t s_up_sign_override = 0;
uint8_t s_pending_mask = 0;
uint8_t s_axis = 0xFF;
uint8_t s_homed_mask = 0;
Phase s_phase = Phase::Idle;
const char* s_reason = "";

bool s_saved = false;
uint16_t s_normal_run_ma = 0;
uint16_t s_normal_hold_ma = 0;
uint8_t s_normal_sgthrs = 0;
uint32_t s_normal_tcoolthrs = 0;

uint16_t s_current_ma = 0;
int32_t s_search_cap = 0;
uint32_t s_search_timeout_ms = 0;
int32_t s_pre_down_steps = 0;
int32_t s_backoff_steps = 0;
int32_t s_settle_steps = 0;
int32_t s_cal_start_steps = 0;
int32_t s_cal_end_steps = 0;
uint16_t s_cal_min = 0;
uint16_t s_cal_max = 0;
uint32_t s_cal_sum = 0;
uint32_t s_cal_reads = 0;
bool s_cal_done = false;
/* Measured endstop-to-endstop span per axis, in spool rotations. 0 = use the
 * default cap. The panel sends it after the span test; the bench console can
 * set it directly. */
uint16_t s_span_turns[tmc2209::kDriverCount] = {0};
int32_t s_home_steps = 0;
constexpr uint32_t kRestoreGiveUpMs = 5000;
int32_t s_accept_position = 0;
uint32_t s_start_ms = 0;
uint32_t s_stop_ms = 0;
bool s_stop_timed = false;
uint32_t s_next_log_ms = 0;
uint32_t s_restore_start_ms = 0;
uint32_t s_last_sg_ms = 0;
bool s_sg_stall = false;
uint16_t s_sg_value = 0;
uint16_t s_sg_min = 0;
uint16_t s_sg_max = 0;
uint32_t s_sg_reads = 0;
uint32_t s_sg_fails = 0;
// Low-passed SG in Q8. The slipping stop swings between 2 and 322 between
// reads, so an instantaneous compare chatters; the EMA's ~80 ms lag is inside
// the 150 ms hold. -1 = no sample yet.
int32_t s_sg_ema_q8 = -1;
uint32_t s_detect_ms = 0;
int32_t s_detect_travel = 0;
bool s_detect_pin = false;
bool s_detected = false;
homing_core::State s_core;

/* Position-stamped SG_RESULT trace of the last search. One sample per
 * successful 20 ms SG read (~50/s). 10,000 entries cover 200 s, longer than
 * the 176 s AX0 span at 2,000 step/s; beyond that the ring keeps the newest.
 * 10,000 x 8 B = 80,000 B, leaving ~146 KiB of the 256 KiB app RAM for
 * stack/heap (doc/memory_map.md §6). */
constexpr uint32_t kSgLogSize = 10000;
struct SgLogEntry {
    int32_t traveled;
    uint16_t sg;
    uint16_t thr;
};
SgLogEntry s_sg_log[kSgLogSize];
uint32_t s_sg_log_head = 0;   // next write
uint32_t s_sg_log_count = 0;  // total samples ever written

void resetSgLog() {
    s_sg_log_head = 0;
    s_sg_log_count = 0;
}

void pushSgLog(int32_t traveled, uint16_t sg, uint16_t thr) {
    s_sg_log[s_sg_log_head].traveled = traveled;
    s_sg_log[s_sg_log_head].sg = sg;
    s_sg_log[s_sg_log_head].thr = thr;
    s_sg_log_head = (s_sg_log_head + 1u) % kSgLogSize;
    ++s_sg_log_count;
}

bool validAxis(uint8_t axis) {
    return axis < tmc2209::kDriverCount;
}

bool stopped(uint8_t axis) {
    FastAccelStepper* stepper = stepper_axes::axis(axis);
    return stepper != nullptr && !stepper->isRunning();
}

void printPrefix(uint8_t axis) {
    Serial.print("home: tmc");
    Serial.print(axis);
    Serial.print("@");
    Serial.print(axis);
    Serial.print(" ");
}

void resetSgStats() {
    s_sg_value = 0;
    s_sg_min = 0;
    s_sg_max = 0;
    s_sg_reads = 0;
    s_sg_fails = 0;
    s_sg_stall = false;
    s_sg_ema_q8 = -1;
}

void printSgStats(const char* tag) {
    printPrefix(s_axis);
    Serial.print(tag);
    Serial.print(" sg_read=");
    Serial.print(s_sg_reads);
    Serial.print(" sg_fail=");
    Serial.print(s_sg_fails);
    Serial.print(" sg_min=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_min);
    }
    Serial.print(" sg_max=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_max);
    }
    Serial.print(" sg_thr=");
    Serial.println((uint16_t)(2u * s_config.sgthrs));
}

bool setCurrentsRetry(uint8_t axis, uint16_t run_ma, uint16_t hold_ma) {
    for (uint8_t i = 0; i < 10; ++i) {
        if (tmc2209::setCurrents(axis, run_ma, hold_ma)) {
            return true;
        }
    }
    return false;
}

bool setSpreadCycleRetry(uint8_t axis, bool enable) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (tmc2209::setSpreadCycle(axis, enable)) {
            return true;
        }
    }
    return false;
}

bool setStallGuardRetry(uint8_t axis, uint8_t sgthrs) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (tmc2209::setStallGuard(axis, sgthrs)) {
            return true;
        }
    }
    return false;
}

bool setTcoolthrsRetry(uint8_t axis, uint32_t value) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (tmc2209::setTcoolthrs(axis, value)) {
            return true;
        }
    }
    return false;
}

bool restoreNormal() {
    if (!s_saved || !validAxis(s_axis)) {
        return false;
    }
    bool ok = setCurrentsRetry(s_axis, s_normal_run_ma, s_normal_hold_ma);
    ok = setStallGuardRetry(s_axis, s_normal_sgthrs) && ok;
    ok = setTcoolthrsRetry(s_axis, s_normal_tcoolthrs) && ok;
    // Motion runs in SpreadCycle; homing is the only StealthChop user.
    ok = setSpreadCycleRetry(s_axis, true) && ok;
    // Keep the saved values while a write is still failing so the caller can
    // retry; clearing them after a failed GCONF readback left the axis in
    // StealthChop with nobody noticing.
    if (ok) {
        s_saved = false;
    }
    return ok;
}

void fault(const char* reason) {
    s_reason = reason;
    if (s_axis < tmc2209::kDriverCount) s_homed_mask &= (uint8_t)~(1u << s_axis);
    s_pending_mask = 0;
    s_restore_start_ms = millis();
    if (validAxis(s_axis)) {
        stepper_axes::stop(s_axis);
        s_phase = Phase::FaultWait;
    } else {
        s_phase = Phase::Fault;
    }
}


int32_t stepsForMm(uint8_t axis, int32_t mm) {
    int32_t q = mc_axis_steps_per_mm_q16(axis);
    if (q <= 0) q = mc_steps_per_mm_q16();
    return (int32_t)(((int64_t)mm * q + 32768) >> 16);
}

void startSearch() {
    const uint8_t axis = s_axis;
    s_search_cap = s_config.max_travel_steps;
    s_search_timeout_ms = s_config.timeout_ms;
    if (s_config.use_span_cap && axis < tmc2209::kDriverCount &&
        s_span_turns[axis] > 0) {
        /* The doubled drive needs up to N rotations from any start; one turn
         * of margin, then derive the timeout from the search speed. */
        const int64_t steps = (int64_t)(s_span_turns[axis] + 1u) *
                              (int64_t)200 * s_config.microsteps;
        if (steps > 0 && steps <= INT32_MAX) {
            s_search_cap = (int32_t)steps;
            s_search_timeout_ms =
                (uint32_t)((steps * 1000) / s_config.speed_hz) + 10000u;
        }
    }
    s_start_ms = millis();
    s_stop_timed = false;
    s_next_log_ms = s_start_ms + 500;
    s_last_sg_ms = s_start_ms;
    resetSgStats();
    s_detected = false;
    s_detect_ms = 0;
    s_detect_travel = 0;
    s_accept_position = 0;
    homing_core::reset(&s_core, s_start_ms);
    s_phase = Phase::Search;

    printPrefix(axis);
    Serial.print("start ma=");
    Serial.print(s_current_ma);
    Serial.print(" hz=");
    Serial.print(s_config.speed_hz);
    Serial.print(" sgthrs=");
    Serial.print(s_config.sgthrs);
    Serial.print(" thr=");
    Serial.print((uint16_t)(2u * s_config.sgthrs));
    Serial.print(" settle=");
    Serial.print(s_settle_steps);
    Serial.print(" cal=");
    Serial.print(s_cal_start_steps);
    Serial.print("..");
    Serial.print(s_cal_end_steps);
    Serial.print(" cap=");
    Serial.print(s_search_cap);
    Serial.print(" timeout=");
    Serial.println(s_search_timeout_ms);

    // A finite move, not a continuous run: the PIO stops at the travel cap
    // even if the CPU wedges. Detection normally stops it much earlier.
    if (!stepper_axes::move(axis, s_config.up_sign * s_search_cap)) {
        fault("search start");
    }
}

void finishOk() {
    if (s_axis < tmc2209::kDriverCount) s_homed_mask |= (uint8_t)(1u << s_axis);
    printPrefix(s_axis);
    Serial.print("ok home_steps=");
    Serial.println(s_home_steps);
    s_axis = 0xFF;
    s_saved = false;
    s_phase = Phase::Idle;
}

void beginAxis(uint8_t axis) {
    s_axis = axis;
    s_config.up_sign = (s_up_sign_override != 0)
                           ? s_up_sign_override
                           : kAxisUpSign[axis];
    s_homed_mask &= (uint8_t)~(1u << axis);
    s_reason = "";
    s_current_ma = 0;
    resetSgLog();
    if (!tmc2209::ready(axis) || stepper_axes::axis(axis) == nullptr ||
        stepper_axes::isRunning(axis)) {
        fault("axis not ready or running");
        return;
    }

    const tmc2209::Config& cfg = tmc2209::config(axis);
    s_normal_run_ma = cfg.run_ma;
    s_normal_hold_ma = cfg.hold_ma;
    s_normal_sgthrs = cfg.sgthrs;
    s_normal_tcoolthrs = cfg.tcoolthrs;
    s_saved = true;

    /* The adaptive threshold measures the free SG at the run current; no
     * current escalation is needed. */
    s_current_ma = s_normal_run_ma;

    // StealthChop is required for StallGuard. Stop before changing the mode.
    if (!setSpreadCycleRetry(axis, false)) {
        fault("mode");
        return;
    }
    if (!setCurrentsRetry(axis, s_current_ma, s_current_ma)) {
        fault("current");
        return;
    }
    if (!setStallGuardRetry(axis, s_config.sgthrs)) {
        fault("sgthrs");
        return;
    }
    // Open the StallGuard velocity window for the whole search. The earlier
    // gate of 800000/hz (400 at 2000 step/s) closed DIAG completely on this
    // rig even though TSTEP read 381: measured 2026-11-20, TCOOLTHRS=400 gave
    // zero DIAG edges, 0xFFFFF gave 69 in 3 s. The 150 ms sustained hold keeps
    // the short low-speed ramp from accepting, and homing_core ignores DIAG in
    // the finite move's deceleration tail.
    if (!setTcoolthrsRetry(axis, 0xFFFFFu)) {
        fault("tcoolthrs");
        return;
    }

    stepper_axes::setAxisEnabled(axis, true);
    stepper_axes::setSpeed(axis, s_config.speed_hz);
    stepper_axes::setAcceleration(axis, s_config.accel_hz2);

    // One refresh with the axis stopped, to clear a stale stall state. No
    // UART reads are performed once the finite search move starts.
    tmc2209::refresh(axis);
    tmc2209::clearDiagEvents();

    s_pre_down_steps = s_config.pre_down_steps >= 0
                           ? s_config.pre_down_steps
                           : stepsForMm(axis, 50);
    // Keep the derived default per axis in a local: s_config is shared across
    // the queued axes and must not be overwritten by the first axis.
    s_backoff_steps = s_config.backoff_steps > 0
                          ? s_config.backoff_steps
                          : stepsForMm(axis, 60);
    if (s_backoff_steps < 1) {
        s_backoff_steps = 1;
    }
    s_settle_steps = s_config.settle_steps >= 0
                         ? s_config.settle_steps
                         : stepsForMm(axis, 40);
    // Blank the DIAG for ~20 ms after the threshold write (steps at speed).
    s_settle_steps += (int32_t)((uint64_t)s_config.speed_hz * 20u / 1000u);
    s_cal_start_steps = s_config.cal_start_steps >= 0
                            ? s_config.cal_start_steps
                            : stepsForMm(axis, 30);
    s_cal_end_steps = s_config.cal_end_steps >= 0
                          ? s_config.cal_end_steps
                          : stepsForMm(axis, 40);
    s_cal_min = 0;
    s_cal_max = 0;
    s_cal_sum = 0;
    s_cal_reads = 0;
    s_cal_done = s_cal_end_steps <= s_cal_start_steps;
    if (s_pre_down_steps > 0) {
        printPrefix(axis);
        Serial.print("pre_down steps=");
        Serial.print(s_pre_down_steps);
        Serial.print(" settle=");
        Serial.print(s_settle_steps);
        Serial.print(" cal=");
        Serial.print(s_cal_start_steps);
        Serial.print("..");
        Serial.println(s_cal_end_steps);
        if (!stepper_axes::move(axis,
                                -s_config.up_sign * s_pre_down_steps)) {
            fault("pre-down start");
            return;
        }
        s_phase = Phase::PreDown;
    } else {
        startSearch();
    }
}

void startNext() {
    if (s_pending_mask == 0) {
        s_phase = Phase::Idle;
        s_axis = 0xFF;
        return;
    }
    uint8_t axis = 0;
    while (axis < tmc2209::kDriverCount &&
           (s_pending_mask & (uint8_t)(1u << axis)) == 0) {
        ++axis;
    }
    s_pending_mask &= (uint8_t)~(1u << axis);
    beginAxis(axis);
}


homing_core::Params params() {
    homing_core::Params p;
    p.max_travel_steps = s_search_cap;
    p.timeout_ms = s_search_timeout_ms;
    p.settle_steps = s_settle_steps;
    p.progress_timeout_ms = 2000;
    // Blank DIAG through the acceleration ramp; the ramp edge is where the
    // per-step SG can dip below the free band.
    p.accel_blank_ms =
        (uint32_t)((uint64_t)s_config.speed_hz * 1000u / s_config.accel_hz2) +
        20u;
    // Ignore DIAG in the finite move's deceleration tail.
    const int32_t decel_steps =
        (int32_t)((uint64_t)s_config.speed_hz * s_config.speed_hz /
                  (2ull * s_config.accel_hz2));
    p.decel_zone_steps = decel_steps + 1000;
    return p;
}

void pollSearch(uint32_t now_ms) {
    const uint32_t elapsed_ms =
        (now_ms >= s_start_ms) ? (uint32_t)(now_ms - s_start_ms) : 0;
    const int32_t traveled =
        homing_core::travelAt(elapsed_ms, s_config.speed_hz,
                              s_config.accel_hz2, s_search_cap);
    const bool diag_pin = digitalRead(board::kDrives[s_axis].diag) != 0;
    // A StallGuard pulse is gone before this loop samples the pin. Take the
    // GPIO-ISR latch, which turns each pulse into a visible event.
    const uint8_t diag_events = tmc2209::takeDiagEvents();
    const bool diag_latched =
        (diag_events & (uint8_t)(1u << s_axis)) != 0;
    // Monitor ON reads SG_RESULT for the whole search (trace to the ring and
    // serial). Monitor OFF reads only the free calibration window that sets
    // the per-axis SGTHRS; after it, the search and the stop are UART-free, so
    // the bit-bang mask cannot delay the DIAG accept.
    const bool in_cal_window =
        !s_cal_done && traveled >= s_cal_start_steps &&
        traveled <= s_cal_end_steps;
    const bool read_sg = s_config.monitor_sg || in_cal_window;
    bool sg_aborted = false;
    if (read_sg && (uint32_t)(now_ms - s_last_sg_ms) >= kSgSampleMs) {
        s_last_sg_ms = now_ms;
        uint32_t sg = 0;
        const bool sg_ok = tmc2209::readRegister(s_axis, 0x41, &sg, true);
        if (tmc2209::takeDiagAborted()) {
            sg_aborted = true;
        }
        if (sg_ok) {  // SG_RESULT
            const uint16_t value = (uint16_t)(sg & 0x3FFu);
            s_sg_value = value;
            ++s_sg_reads;
            if (s_sg_reads == 1 || value < s_sg_min) {
                s_sg_min = value;
            }
            if (s_sg_reads == 1 || value > s_sg_max) {
                s_sg_max = value;
            }
            if (s_config.monitor_sg) {
                pushSgLog(traveled, value, (uint16_t)(2u * s_config.sgthrs));
                if (s_sg_ema_q8 < 0) {
                    s_sg_ema_q8 = (int32_t)value << 8;
                } else {
                    s_sg_ema_q8 +=
                        (((int32_t)value << 8) - s_sg_ema_q8) / 4;
                }
                const int32_t thr = (int32_t)(2u * s_config.sgthrs);
                // Telemetry only. The endstop accept is the DIAG pin/latched
                // flag, not a sampled SG_RESULT.
                s_sg_stall = (s_sg_ema_q8 >> 8) < thr;
            } else {
                s_sg_stall = false;   // no trace, DIAG-only accept
            }
            if (in_cal_window) {
                if (s_cal_reads == 0 || value < s_cal_min) s_cal_min = value;
                if (s_cal_reads == 0 || value > s_cal_max) s_cal_max = value;
                s_cal_sum += value;
                ++s_cal_reads;
            }
        } else {
            // ~44 % of reads fail while stepping on this rig. Hold the last
            // smoothed state: resetting it broke the sustained-stall
            // continuity and delayed accept by several seconds at the stop.
            ++s_sg_fails;
        }
    }
    if (!s_cal_done && traveled > s_cal_end_steps) {
        s_cal_done = true;
        const uint16_t free_mean =
            s_cal_reads > 0 ? (uint16_t)(s_cal_sum / s_cal_reads) : 0;
        const uint8_t sgthrs =
            homing_core::adaptive_sgthrs_free_mean(free_mean);
        printPrefix(s_axis);
        Serial.print("cal sg=");
        Serial.print(s_cal_min);
        Serial.print("..");
        Serial.print(s_cal_max);
        Serial.print(" mean=");
        Serial.print(free_mean);
        Serial.print(" n=");
        Serial.print(s_cal_reads);
        if (sgthrs != 0 && setStallGuardRetry(s_axis, sgthrs)) {
            s_config.sgthrs = sgthrs;
            // The free SG is above the new threshold; drop edges latched
            // while the old threshold was active and give the driver a
            // blanking interval (the extra 2 mm in settle_steps).
            tmc2209::clearDiagEvents();
            Serial.print(" thr=");
            Serial.print((uint16_t)(2u * sgthrs));
            Serial.print(" sgthrs=");
            Serial.println(sgthrs);
        } else {
            Serial.print(" invalid; keep thr=");
            Serial.println((uint16_t)(2u * s_config.sgthrs));
        }
    }
    const bool diag = diag_pin || diag_latched || sg_aborted;
    const char* diag_source =
        diag_pin ? "pin"
                 : (diag_latched ? "ev" : (sg_aborted ? "abort" : "none"));

    if ((int32_t)(now_ms - s_next_log_ms) >= 0) {
        printPrefix(s_axis);
        Serial.print("t=");
        Serial.print((uint32_t)(now_ms - s_start_ms));
        Serial.print(" travel=");
        Serial.print(traveled);
        Serial.print(" ma=");
        Serial.print(s_current_ma);
        Serial.print(" sg=");
        if (s_sg_reads == 0) {
            Serial.print("-");
        } else {
            Serial.print(s_sg_value);
        }
        Serial.print(" sg_ema=");
        if (s_sg_ema_q8 < 0) {
            Serial.print("-");
        } else {
            Serial.print((int32_t)(s_sg_ema_q8 >> 8));
        }
        Serial.print(" thr=");
        Serial.print((uint16_t)(2u * s_config.sgthrs));
        Serial.print(" sg_min=");
        if (s_sg_reads == 0) {
            Serial.print("-");
        } else {
            Serial.print(s_sg_min);
        }
        Serial.print(" sg_max=");
        if (s_sg_reads == 0) {
            Serial.print("-");
        } else {
            Serial.print(s_sg_max);
        }
        Serial.print(" sg_fail=");
        Serial.print(s_sg_fails);
        Serial.print(" pin=");
        Serial.print(diag_pin ? 1 : 0);
        Serial.print(" ev=");
        Serial.print(diag_latched ? 1 : 0);
        Serial.print(" sgs=");
        Serial.print(s_sg_stall ? 1 : 0);
        Serial.print(" diag=");
        Serial.println(diag ? 1 : 0);
        s_next_log_ms += 500;
    }

    const homing_core::Action action =
        homing_core::step(params(), &s_core, now_ms, elapsed_ms, traveled,
                          diag, s_current_ma, s_normal_run_ma);
    switch (action) {
        case homing_core::Action::Continue:
            return;
        case homing_core::Action::Accept:
            s_detected = true;
            s_detect_ms = now_ms;
            s_detect_travel = traveled;
            s_detect_pin = diag_pin;
            // Read the commanded position before the zero. The next stop is
            // one full excursion from the zeroed first stop, so the
            // double-home measurement uses this value directly as N.
            s_accept_position = stepper_axes::currentPosition(s_axis);
            printPrefix(s_axis);
            Serial.print("accept t=");
            Serial.print((uint32_t)(now_ms - s_start_ms));
            Serial.print(" travel=");
            Serial.print(traveled);
            Serial.print(" pos=");
            Serial.print(s_accept_position);
            Serial.print(" pin=");
            Serial.print(diag_pin ? 1 : 0);
            Serial.print(" src=");
            Serial.println(diag_source);
            printSgStats("accept-sg");
            // Immediate stop; the caller owns the position from here.
            stepper_axes::forceStopAndSetPosition(s_axis, 0);
            s_phase = Phase::StopWait;
            return;
        case homing_core::Action::RaiseCurrent:
            stepper_axes::stop(s_axis);
            s_phase = Phase::RaiseWait;
            return;
        case homing_core::Action::FaultTravel:
            fault("travel limit before stop");
            return;
        case homing_core::Action::FaultTimeout:
            fault("timeout");
            return;
        case homing_core::Action::FaultNoProgress:
            fault("no travel progress");
            return;
    }
}

}  // namespace

const Config& defaults() {
    return s_defaults;
}

void setDefaults(const Config& config) {
    s_defaults = config;
}

int32_t defaultPreDownSteps(uint8_t axis) {
    if (s_defaults.pre_down_steps > 0) {
        return s_defaults.pre_down_steps;
    }
    if (s_defaults.pre_down_steps == 0) {
        return 0;
    }
    return stepsForMm(axis, 50);
}

int32_t defaultBackoffSteps(uint8_t axis) {
    if (s_defaults.backoff_steps > 0) {
        return s_defaults.backoff_steps;
    }
    return stepsForMm(axis, 60);
}

bool setSpanTurns(uint8_t axis, uint16_t turns) {
    if (axis >= tmc2209::kDriverCount) {
        return false;
    }
    s_span_turns[axis] = turns;
    return true;
}

uint16_t spanTurns(uint8_t axis) {
    return axis < tmc2209::kDriverCount ? s_span_turns[axis] : 0;
}

bool start(uint8_t axis_mask, const Config* override_config) {
    if (s_phase != Phase::Idle && s_phase != Phase::Fault) {
        return false;
    }
    if (axis_mask == 0 ||
        (axis_mask & (uint8_t)~((1u << tmc2209::kDriverCount) - 1u)) != 0) {
        return false;
    }
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        if ((axis_mask & (uint8_t)(1u << i)) == 0) {
            continue;
        }
        if (!tmc2209::ready(i) || stepper_axes::axis(i) == nullptr ||
            stepper_axes::isRunning(i)) {
            return false;
        }
    }

    s_config = override_config != nullptr ? *override_config : s_defaults;
    s_up_sign_override = s_config.up_sign;
    s_pending_mask = axis_mask;
    s_reason = "";
    s_phase = Phase::Idle;
    startNext();
    return true;
}

void poll(uint32_t now_ms) {
    if (s_phase == Phase::Idle || s_phase == Phase::Fault) {
        return;
    }
    if (!validAxis(s_axis)) {
        s_phase = Phase::Idle;
        return;
    }
    FastAccelStepper* stepper = stepper_axes::axis(s_axis);
    if (stepper == nullptr) {
        fault("axis missing");
        return;
    }


    // A driver fault bit is never a homing reference. The bits are refreshed
    // by tmc2209::poll() on a DIAG edge, so this is a memory read.
    const tmc2209::DriverStatus& status = tmc2209::status(s_axis);
    if (s_phase != Phase::FaultWait && s_phase != Phase::CancelWait &&
        (status.drv_status & 0xFu) != 0) {
        fault("driver fault");
        return;
    }

    switch (s_phase) {
        case Phase::PreDown:
            if (stopped(s_axis)) {
                startSearch();
            }
            break;

        case Phase::Search:
            pollSearch(now_ms);
            break;

        case Phase::RaiseWait:
            if (stopped(s_axis)) {
                uint32_t next = (uint32_t)s_current_ma + s_config.step_ma;
                if (next > s_normal_run_ma) {
                    next = s_normal_run_ma;
                }
                if (!setCurrentsRetry(s_axis, (uint16_t)next,
                                      (uint16_t)next)) {
                    fault("current raise");
                    return;
                }
                s_current_ma = (uint16_t)next;
                printPrefix(s_axis);
                Serial.print("raise ma=");
                Serial.println(s_current_ma);
                tmc2209::clearDiagEvents();
                const uint32_t elapsed_ms =
                    (now_ms >= s_start_ms) ? (uint32_t)(now_ms - s_start_ms) : 0;
                s_search_cap -= homing_core::travelAt(
                    elapsed_ms, s_config.speed_hz, s_config.accel_hz2,
                    s_search_cap);
                if (s_search_cap <= 0) {
                    fault("travel limit before stop");
                    return;
                }
                s_start_ms = now_ms;
                s_next_log_ms = now_ms + 500;
                s_last_sg_ms = now_ms;
                resetSgStats();
                s_detected = false;
                s_detect_ms = 0;
                s_detect_travel = 0;
                s_accept_position = 0;
                homing_core::reset(&s_core, now_ms);
                s_phase = Phase::Search;
                if (!stepper_axes::move(s_axis, s_config.up_sign * s_search_cap)) {
                    fault("search restart");
                    return;
                }
            }
            break;

        case Phase::StopWait:
            if (stopped(s_axis)) {
                // One UART read now that the axis is stopped: distinguish a
                // real driver fault from a StallGuard stop.
                tmc2209::refresh(s_axis);
                if ((tmc2209::status(s_axis).drv_status & 0xFu) != 0) {
                    fault("driver fault at the stop");
                    return;
                }
                // Assert the detection-to-stop interval: commanded travel
                // after the diag, and the elapsed time (1 ms = 2 steps at
                // 2000 step/s). The force stop drains the queue.
                if (s_detected && !s_stop_timed) {
                    const uint32_t elapsed_ms =
                        (now_ms >= s_start_ms)
                            ? (uint32_t)(now_ms - s_start_ms)
                            : 0;
                    const int32_t stop_travel = homing_core::travelAt(
                        elapsed_ms, s_config.speed_hz, s_config.accel_hz2,
                        s_search_cap);
                    printPrefix(s_axis);
                    Serial.print("diag->stop ms=");
                    Serial.print((uint32_t)(now_ms - s_detect_ms));
                    Serial.print(" steps=");
                    Serial.print(stop_travel - s_detect_travel);
                    Serial.print(" pin=");
                    Serial.println(s_detect_pin ? 1 : 0);
                }
                // The force stop already set position 0 at the top.
                s_home_steps = 0;
                if (!s_stop_timed) {
                    s_stop_timed = true;
                    s_stop_ms = now_ms;
                    printPrefix(s_axis);
                    Serial.print("settle_ms=");
                    Serial.println(s_config.settle_ms);
                }
                if (s_config.settle_ms > 0 &&
                    (uint32_t)(now_ms - s_stop_ms) < s_config.settle_ms) {
                    return;
                }
                if (!restoreNormal()) {
                    fault("restore after home");
                    return;
                }
                stepper_axes::setSpeed(s_axis, s_config.speed_hz);
                stepper_axes::setAcceleration(s_axis, s_config.accel_hz2);
                if (!stepper_axes::move(s_axis,
                                        -s_config.up_sign * s_backoff_steps)) {
                    fault("backoff");
                    return;
                }
                s_phase = Phase::Backoff;
            }
            break;

        case Phase::Backoff:
            if (stopped(s_axis)) {
                s_home_steps = -s_config.up_sign * s_backoff_steps;
                finishOk();
                startNext();
            }
            break;

        case Phase::FaultWait:
            if (stopped(s_axis)) {
                if (!restoreNormal()) {
                    if ((int32_t)(now_ms - s_restore_start_ms) >
                        (int32_t)kRestoreGiveUpMs) {
                        /* The TMC UART is not answering.  Leave the outputs
                         * enabled (the ball is held by current), report a
                         * fault and let the operator secure the ball and
                         * reinit/power-cycle.  Do not spin here forever. */
                        printPrefix(s_axis);
                        Serial.println("restore failed; give up; secure ball, "
                                       "reinit");
                        s_reason = "TMC restore failed; reinit required";
                        s_axis = 0xFF;
                        s_phase = Phase::Fault;
                        return;
                    }
                    if ((int32_t)(now_ms - s_next_log_ms) >= 0) {
                        printPrefix(s_axis);
                        Serial.println("restore failed; retrying");
                        s_next_log_ms = now_ms + 1000;
                    }
                    return;
                }
                printSgStats("fault-sg");
                printPrefix(s_axis);
                Serial.print("FAULT: ");
                Serial.println(s_reason);
                s_axis = 0xFF;
                s_phase = Phase::Fault;
            }
            break;

        case Phase::CancelWait:
            if (stopped(s_axis)) {
                if (!restoreNormal()) {
                    if ((int32_t)(now_ms - s_restore_start_ms) >
                        (int32_t)kRestoreGiveUpMs) {
                        printPrefix(s_axis);
                        Serial.println("restore failed; give up; secure ball, "
                                       "reinit");
                        s_reason = "cancel restore failed; reinit required";
                        s_axis = 0xFF;
                        s_phase = Phase::Fault;
                        return;
                    }
                    if ((int32_t)(now_ms - s_next_log_ms) >= 0) {
                        printPrefix(s_axis);
                        Serial.println("restore failed; retrying");
                        s_next_log_ms = now_ms + 1000;
                    }
                    return;
                }
                printPrefix(s_axis);
                Serial.println("cancelled");
                s_axis = 0xFF;
                s_phase = Phase::Idle;
            }
            break;

        default:
            break;
    }
}

void abort() {
    s_pending_mask = 0;
    s_axis = 0xFF;
    s_saved = false;
    s_homed_mask = 0;
    s_restore_start_ms = 0;
    s_phase = Phase::Idle;
}

void cancel() {
    s_pending_mask = 0;
    if (s_phase == Phase::Idle) {
        return;
    }
    if (s_phase == Phase::Fault) {
        s_phase = Phase::Idle;
        return;
    }
    if (!validAxis(s_axis)) {
        s_phase = Phase::Idle;
        return;
    }
    stepper_axes::stop(s_axis);
    s_restore_start_ms = millis();
    s_phase = Phase::CancelWait;
}

bool busy() {
    return s_phase == Phase::PreDown || s_phase == Phase::Search ||
           s_phase == Phase::RaiseWait ||
           s_phase == Phase::StopWait || s_phase == Phase::Backoff ||
           s_phase == Phase::FaultWait || s_phase == Phase::CancelWait;
}

bool faulted() {
    return s_phase == Phase::Fault;
}

uint8_t homedMask() { return s_homed_mask; }

void invalidate(uint8_t axis_mask) {
    s_homed_mask &= (uint8_t)~axis_mask;
}

State state() {
    switch (s_phase) {
        case Phase::Idle:
        case Phase::CancelWait:
            return State::Idle;
        case Phase::Backoff:
            return State::Backoff;
        case Phase::Fault:
        case Phase::FaultWait:
            return State::Fault;
        default:
            return State::Search;
    }
}

uint8_t activeAxis() {
    return s_axis;
}

int32_t lastAcceptPositionSteps() {
    return s_accept_position;
}

int32_t homePositionSteps() {
    return s_home_steps;
}

int8_t upSign(uint8_t axis) {
    if (s_up_sign_override != 0) return s_up_sign_override;
    if (axis >= tmc2209::kDriverCount) return -1;
    return kAxisUpSign[axis];
}

void printState() {
    Serial.print("home: state=");
    switch (state()) {
        case State::Idle:
            Serial.print("idle");
            break;
        case State::Search:
            Serial.print("search");
            break;
        case State::Backoff:
            Serial.print("backoff");
            break;
        case State::Fault:
            Serial.print("fault");
            break;
    }
    Serial.print(" axis=");
    if (validAxis(s_axis)) {
        Serial.print(s_axis);
    } else {
        Serial.print("-");
    }
    Serial.print(" ma=");
    Serial.print(s_current_ma);
    Serial.print(" speed_hz=");
    Serial.print(s_config.speed_hz);
    Serial.print(" sgthrs=");
    Serial.print(s_config.sgthrs);
    Serial.print(" max_steps=");
    Serial.print(s_config.max_travel_steps);
    Serial.print(" home_steps=");
    Serial.print(s_home_steps);
    Serial.print(" sg=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_value);
    }
    Serial.print(" sg_ema=");
    if (s_sg_ema_q8 < 0) {
        Serial.print("-");
    } else {
        Serial.print((int32_t)(s_sg_ema_q8 >> 8));
    }
    Serial.print(" sg_min=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_min);
    }
    Serial.print(" sg_max=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_max);
    }
    Serial.print(" sg_fail=");
    Serial.print(s_sg_fails);
    if (s_reason[0] != '\0') {
        Serial.print(" reason=");
        Serial.print(s_reason);
    }
    Serial.println();
}

void logClear() {
    resetSgLog();
}

void logPrint() {
    const uint32_t kept =
        s_sg_log_count < kSgLogSize ? s_sg_log_count : kSgLogSize;
    Serial.print("home log: samples=");
    Serial.print(s_sg_log_count);
    Serial.print(" kept=");
    Serial.print(kept);
    Serial.println();
    Serial.println("traveled,sg,thr");
    uint32_t idx = (s_sg_log_head + kSgLogSize - kept) % kSgLogSize;
    for (uint32_t i = 0; i < kept; ++i) {
        Serial.print(s_sg_log[idx].traveled);
        Serial.print(',');
        Serial.print(s_sg_log[idx].sg);
        Serial.print(',');
        Serial.println(s_sg_log[idx].thr);
        idx = (idx + 1u) % kSgLogSize;
    }
    Serial.println("home log: end");
}

}  // namespace homing
