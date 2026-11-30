#include "homing.h"
#include "motion_core.h"

#include <Arduino.h>

#include "fly_bsp.h"
#include "fly_bsp_hw.h"
#include "homing_core.h"
#include "tmc2209.h"
#include "tmc_regs.h"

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

Config s_defaults;
Config s_config;

/* Step sign toward the upper stop, per drive, measured on the bench:
 * AX0 = -1, AX1 = +1, AX2 = +1.  AX3 follows AX0's wiring until measured. */
constexpr int8_t kAxisUpSign[tmc2209::kDriverCount] = {-1, +1, +1, -1};
int8_t s_up_sign_override = 0;
uint8_t s_pending_mask = 0;
uint8_t s_axis = 0xFF;
uint8_t s_homed_mask = 0;
const char* s_reason = "";

/* Measured endstop-to-endstop span per axis, in spool rotations. 0 = use the
 * default cap. The panel sends it after the span test; the bench console can
 * set it directly. */
uint16_t s_span_turns[tmc2209::kDriverCount] = {0};

// The pure homing sequencer. hw only applies results through the BSP.
homing_core::PhaseState s_phase;

uint32_t s_next_log_ms = 0;
uint32_t s_last_sg_ms = 0;
uint16_t s_sg_value = 0;
uint16_t s_sg_min = 0;
uint16_t s_sg_max = 0;
uint32_t s_sg_reads = 0;
uint32_t s_sg_fails = 0;
uint32_t s_detect_ms = 0;
int32_t s_detect_travel = 0;
bool s_detected = false;

homing_core::SgRing s_ring;
uint8_t s_written_sgthrs = 90;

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
    const fly_bsp::Ops& bsp = fly_hw_bsp();
    return bsp.stepper_stopped(bsp.ctx, axis);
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


int32_t stepsForMm(uint8_t axis, int32_t mm) {
    int32_t q = mc_axis_steps_per_mm_q16(axis);
    if (q <= 0) q = mc_steps_per_mm_q16();
    return (int32_t)(((int64_t)mm * q + 32768) >> 16);
}

void resetRing() {
    homing_core::sg_ring_reset(&s_ring);
    s_written_sgthrs = s_config.sgthrs;
    s_last_sg_ms = s_phase.start_ms;
    s_next_log_ms = s_phase.start_ms + 500;
    resetSgStats();
    s_detected = false;
    s_detect_ms = 0;
    s_detect_travel = 0;
}

void applyResult(const homing_core::PhaseResult& r);  // defined below

void raiseFault(homing_core::FaultReason reason, uint32_t now_ms) {
    applyResult(homing_core::raiseFault(&s_phase, reason, now_ms));
}

// Apply one pure result's ordered effects through the BSP. Register-side
// effects (raise current) and the restore handshake are applied here; a
// failed BSP call raises a fault, as before.
void applyResult(const homing_core::PhaseResult& r) {
    const fly_bsp::Ops& bsp = fly_hw_bsp();
    const uint8_t axis = s_axis;
    const uint32_t now_ms = bsp.now_ms(bsp.ctx);

    if (r.fx.stepper_stop && validAxis(axis)) {
        bsp.stepper_stop(bsp.ctx, axis);
    }
    // Accept consumes the accepted edge so the runtime guard does not see it.
    if (r.accepted) {
        bsp.diag_take(bsp.ctx, axis);
    }
    if (r.fx.stepper_abort) {
        bsp.stepper_abort(bsp.ctx, axis);
    }
    if (r.fx.set_position) {
        bsp.stepper_set_position(bsp.ctx, axis, r.fx.position);
    }
    if (r.fx.stepper_enable) {
        bsp.stepper_enable(bsp.ctx, axis, r.fx.enable);
    }
    if (r.reconfigure) {
        bsp.stepper_configure(bsp.ctx, axis, s_config.speed_hz,
                              s_config.accel_hz2);
    }
    if (r.reset_ring) {
        resetRing();
    }

    // Raise current first; a failed raise does not restart the search.
    if (r.raise_current) {
        if (!homing_core::setCurrentsRetry(bsp, axis, r.current_ma, r.current_ma)) {
            raiseFault(homing_core::FaultReason::CurrentRaise, now_ms);
            return;
        }
        printPrefix(axis);
        Serial.print("raise ma=");
        Serial.println(r.current_ma);
    }
    if (r.diag_clear) {
        bsp.diag_clear(bsp.ctx, axis);
    }

    if (r.fx.stepper_start) {
        if (!bsp.stepper_start(bsp.ctx, axis, r.fx.start_steps)) {
            raiseFault(r.fx.start_fault, now_ms);
            return;
        }
    }

    // Restore runs before backoff; backoff starts only when restore succeeded.
    if (r.restore_normal) {
        const bool ok = homing_core::restoreNormal(
            bsp, axis, &s_phase.restore);
        applyResult(homing_core::restoreApplied(&s_phase, ok, now_ms));
        return;
    }

    if (r.faulted) {
        if (r.fault != homing_core::FaultReason::None) {
            s_reason = homing_core::faultReasonString(r.fault);
        }
        if (s_axis < tmc2209::kDriverCount) s_homed_mask &= (uint8_t)~(1u << s_axis);
        s_pending_mask = 0;
    }
    if (r.homed) {
        if (s_axis < tmc2209::kDriverCount) s_homed_mask |= (uint8_t)(1u << s_axis);
    }
    if (r.cancelled) {
        printPrefix(s_axis);
        Serial.println("cancelled");
    }
    if (r.phase == homing_core::Phase::Fault || r.cancelled) {
        s_axis = 0xFF;
    }
}

void finishOk() {
    printPrefix(s_axis);
    Serial.print("ok home_steps=");
    Serial.println(s_phase.home_steps);
    s_axis = 0xFF;
    s_phase.restore.saved = false;
}

void beginAxis(uint8_t axis) {
    s_axis = axis;
    s_config.up_sign = (s_up_sign_override != 0)
                           ? s_up_sign_override
                           : kAxisUpSign[axis];
    s_homed_mask &= (uint8_t)~(1u << axis);
    s_reason = "";
    resetSgLog();
    const fly_bsp::Ops& bsp = fly_hw_bsp();
    if (!bsp.driver_ready(bsp.ctx, axis) ||
        !bsp.stepper_stopped(bsp.ctx, axis)) {
        raiseFault(homing_core::FaultReason::DriverFault, millis());
        return;
    }

    const tmc2209::Config& cfg = tmc2209::config(axis);
    s_phase.restore.run_ma = cfg.run_ma;
    s_phase.restore.hold_ma = cfg.hold_ma;
    s_phase.restore.sgthrs = cfg.sgthrs;
    s_phase.restore.tcoolthrs = cfg.tcoolthrs;
    s_phase.restore.saved = true;

    /* The adaptive threshold measures the free SG at the run current; no
     * current escalation is needed. */
    const uint16_t current_ma = s_phase.restore.run_ma;

    // TMC setup (spread-cycle off, currents, stall guard, TCOOLTHRS) runs
    // inside homing_core::startSearch over the BSP, ordered + faulting.
    homing_core::PhaseConfig pc;
    pc.up_sign = s_config.up_sign;
    pc.speed_hz = s_config.speed_hz;
    pc.accel_hz2 = s_config.accel_hz2;
    pc.microsteps = s_config.microsteps;
    pc.max_travel_steps = s_config.max_travel_steps;
    pc.timeout_ms = s_config.timeout_ms;
    pc.settle_ms = s_config.settle_ms;
    pc.step_ma = s_config.step_ma;
    pc.run_ma = s_phase.restore.run_ma;
    pc.pre_down_steps = s_config.pre_down_steps >= 0
                             ? s_config.pre_down_steps
                             : stepsForMm(axis, 50);
    // Keep the derived default per axis local: s_config is shared across the
    // queued axes and must not be overwritten by the first axis.
    pc.backoff_steps = s_config.backoff_steps > 0
                           ? s_config.backoff_steps
                           : stepsForMm(axis, 60);
    if (pc.backoff_steps < 1) {
        pc.backoff_steps = 1;
    }
    pc.settle_steps = s_config.settle_steps >= 0
                          ? s_config.settle_steps
                          : stepsForMm(axis, 40);
    // Blank the DIAG for ~20 ms after the threshold write (steps at speed).
    pc.settle_steps += (int32_t)((uint64_t)s_config.speed_hz * 20u / 1000u);
    pc.use_span_cap = s_config.use_span_cap;
    pc.span_turns = (axis < tmc2209::kDriverCount) ? s_span_turns[axis] : 0;
    pc.sgthrs = s_config.sgthrs;

    // The pure sequencer decides; apply its effects through the BSP.
    const homing_core::PhaseResult r = homing_core::startPhase(
        &s_phase, pc, millis(), current_ma, &bsp, axis);

    bsp.stepper_enable(bsp.ctx, axis, true);
    bsp.stepper_configure(bsp.ctx, axis, s_config.speed_hz, s_config.accel_hz2);

    // One refresh with the axis stopped, to clear a stale stall state.
    tmc2209::refresh(axis);
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        bsp.diag_clear(bsp.ctx, i);
    }

    if (pc.pre_down_steps > 0) {
        printPrefix(axis);
        Serial.print("pre_down steps=");
        Serial.print(pc.pre_down_steps);
        Serial.print(" settle=");
        Serial.println(pc.settle_steps);
    } else {
        printPrefix(axis);
        Serial.print("start ma=");
        Serial.print(current_ma);
        Serial.print(" hz=");
        Serial.print(s_config.speed_hz);
        Serial.print(" sgthrs=");
        Serial.print(s_config.sgthrs);
        Serial.print(" thr=");
        Serial.print((uint16_t)(2u * s_config.sgthrs));
        Serial.print(" settle=");
        Serial.print(pc.settle_steps);
        Serial.print(" cap=");
        Serial.print(s_phase.search_cap);
        Serial.print(" timeout=");
        Serial.println(s_phase.search_timeout_ms);
    }

    applyResult(r);
}

void startNext() {
    if (s_pending_mask == 0) {
        s_phase.phase = homing_core::Phase::Idle;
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

// Search-phase SG ring + one SGTHRS write decision, applied over the BSP.
void serviceSearchSg(uint32_t now_ms) {
    const fly_bsp::Ops& bsp = fly_hw_bsp();

    // Roll first, decide once per roll, then take this poll's sample. A sample
    // at a bucket boundary therefore starts the new bucket.
    const uint8_t closed = homing_core::sg_ring_roll(&s_ring, now_ms);
    if (closed > 0) {
        uint16_t delayed = 0;
        if (homing_core::sg_ring_delayed(s_ring, &delayed)) {
            const homing_core::SgthrsDecision decision =
                homing_core::sgthrs_decision(s_written_sgthrs, delayed);
            if (decision.action == homing_core::SgthrsAction::Write) {
                if (tmc_regs::write_verified(bsp, s_axis, tmc_regs::kSgthrs,
                                             decision.candidate)) {
                    s_written_sgthrs = decision.candidate;
                    s_config.sgthrs = decision.candidate;
                    // Drop edges that latched against the old threshold.
                    bsp.diag_clear(bsp.ctx, s_axis);
                    printPrefix(s_axis);
                    Serial.print("sgthrs write=");
                    Serial.print(decision.candidate);
                    Serial.print(" delayed=");
                    Serial.print(delayed);
                    Serial.print(" thr=");
                    Serial.println((uint16_t)(2u * decision.candidate));
                }
            }
        }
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
    if (s_phase.phase != homing_core::Phase::Idle &&
        s_phase.phase != homing_core::Phase::Fault) {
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
        const fly_bsp::Ops& bsp = fly_hw_bsp();
        if (!bsp.driver_ready(bsp.ctx, i) ||
            !bsp.stepper_stopped(bsp.ctx, i)) {
            return false;
        }
    }

    s_config = override_config != nullptr ? *override_config : s_defaults;
    s_up_sign_override = s_config.up_sign;
    s_pending_mask = axis_mask;
    s_reason = "";
    s_phase.phase = homing_core::Phase::Idle;
    startNext();
    return true;
}

void poll(uint32_t now_ms) {
    if (s_phase.phase == homing_core::Phase::Idle ||
        s_phase.phase == homing_core::Phase::Fault) {
        return;
    }
    if (!validAxis(s_axis)) {
        s_phase.phase = homing_core::Phase::Idle;
        return;
    }
    // A driver fault bit is never a homing reference. The bits are refreshed
    // by tmc2209::poll() on a DIAG edge, so this is a memory read.
    const tmc2209::DriverStatus& status = tmc2209::status(s_axis);
    if (s_phase.phase != homing_core::Phase::FaultWait &&
        s_phase.phase != homing_core::Phase::CancelWait &&
        (status.drv_status & 0xFu) != 0) {
        raiseFault(homing_core::FaultReason::DriverFault, now_ms);
        return;
    }

    const fly_bsp::Ops& bsp = fly_hw_bsp();

    if (s_phase.phase == homing_core::Phase::StopWait && stopped(s_axis)) {
        // One UART read now that the axis is stopped: distinguish a real
        // driver fault from a StallGuard stop.
        tmc2209::refresh(s_axis);
        if ((tmc2209::status(s_axis).drv_status & 0xFu) != 0) {
            raiseFault(homing_core::FaultReason::DriverFault, now_ms);
            return;
        }
    }

    // In Search, SG sampling + the SGTHRS ring run before the phase step.
    bool diag_latched = false;
    bool sg_aborted = false;
    bool diag_for_step = false;
    int32_t stepper_position = 0;

    if (s_phase.phase == homing_core::Phase::Search) {
        // R2 ordering: roll the ring, run the SGTHRS decision, apply + clear
        // the write, THEN sample the rising-edge latch. A pre-write edge is
        // not passed to evaluate.
        serviceSearchSg(now_ms);

        // A StallGuard pulse is gone before this loop samples it. Take the
        // rising-edge latch; there is no pin level.
        diag_latched = bsp.diag_take(bsp.ctx, s_axis);

        bool sg_sampled = false;
        if ((uint32_t)(now_ms - s_last_sg_ms) >= kSgSampleMs) {
            s_last_sg_ms = now_ms;
            uint16_t value = 0;
            const fly_bsp::SgRead read =
                bsp.sg_read(bsp.ctx, s_axis, true, &value);
            if (read == fly_bsp::SgRead::DiagAbort) {
                sg_aborted = true;
            } else if (read == fly_bsp::SgRead::Ok) {
                s_sg_value = value;
                ++s_sg_reads;
                if (s_sg_reads == 1 || value < s_sg_min) {
                    s_sg_min = value;
                }
                if (s_sg_reads == 1 || value > s_sg_max) {
                    s_sg_max = value;
                }
                homing_core::sg_ring_sample(&s_ring, value, now_ms);
                sg_sampled = true;
            } else {
                ++s_sg_fails;
            }
            if (sg_sampled) {
                const uint32_t elapsed_ms =
                    (now_ms >= s_phase.start_ms)
                        ? (uint32_t)(now_ms - s_phase.start_ms)
                        : 0;
                const int32_t traveled = homing_core::travelAt(
                    elapsed_ms, s_config.speed_hz, s_config.accel_hz2,
                    s_phase.search_cap);
                pushSgLog(traveled, value,
                          (uint16_t)(2u * s_config.sgthrs));
            }
        }

        diag_for_step = homing_core::diagForEval(diag_latched, sg_aborted);
        stepper_position = bsp.stepper_position(bsp.ctx, s_axis);

        if ((int32_t)(now_ms - s_next_log_ms) >= 0) {
            const uint32_t elapsed_log_ms =
                (now_ms >= s_phase.start_ms)
                    ? (uint32_t)(now_ms - s_phase.start_ms)
                    : 0;
            printPrefix(s_axis);
            Serial.print("t=");
            Serial.print(elapsed_log_ms);
            Serial.print(" travel=");
            Serial.print(homing_core::travelAt(elapsed_log_ms,
                                               s_config.speed_hz,
                                               s_config.accel_hz2,
                                               s_phase.search_cap));
            Serial.print(" ma=");
            Serial.print(s_phase.current_ma);
            Serial.print(" sg=");
            if (s_sg_reads == 0) {
                Serial.print("-");
            } else {
                Serial.print(s_sg_value);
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
            Serial.print(" ev=");
            Serial.print(diag_latched ? 1 : 0);
            Serial.print(" abort=");
            Serial.print(sg_aborted ? 1 : 0);
            Serial.print(" diag=");
            Serial.println(diag_for_step ? 1 : 0);
            s_next_log_ms += 500;
        }
    } else {
        stepper_position = bsp.stepper_position(bsp.ctx, s_axis);
    }

    homing_core::PhaseInput in;
    in.now_ms = now_ms;
    in.stepper_stopped = stopped(s_axis);
    in.diag = diag_for_step;
    in.stepper_position = stepper_position;
    in.ops = &bsp;
    in.axis = s_axis;

    const homing_core::PhaseResult r = homing_core::stepPhase(&s_phase, in);

    // Accept bookkeeping for the StopWait diagnostics + double-home N.
    if (r.accepted) {
        s_detected = true;
        s_detect_ms = now_ms;
        s_detect_travel = homing_core::travelAt(
            (now_ms >= s_phase.start_ms) ? (uint32_t)(now_ms - s_phase.start_ms)
                                         : 0,
            s_config.speed_hz, s_config.accel_hz2, s_phase.search_cap);
        printPrefix(s_axis);
        Serial.print("accept t=");
        Serial.print((uint32_t)(now_ms - s_phase.start_ms));
        Serial.print(" travel=");
        Serial.print(s_detect_travel);
        Serial.print(" pos=");
        Serial.print(r.accept_position);
        Serial.print(" ev=");
        Serial.print(diag_latched ? 1 : 0);
        Serial.print(" abort=");
        Serial.println(sg_aborted ? 1 : 0);
        printSgStats("accept-sg");
    }

    applyResult(r);

    // Backoff completion: finish + queue next axis.
    if (r.homed) {
        printSgStats("ok-sg");
        finishOk();
        startNext();
    }
}

void abort() {
    s_pending_mask = 0;
    s_axis = 0xFF;
    s_phase.restore.saved = false;
    s_homed_mask = 0;
    homing_core::abortPhase(&s_phase);
}

void cancel() {
    s_pending_mask = 0;
    const homing_core::PhaseResult r =
        homing_core::cancelPhase(&s_phase, millis());
    // homing_core cannot check axis validity; restore ordering is unaffected.
    if (r.phase == homing_core::Phase::CancelWait && !validAxis(s_axis)) {
        s_phase.phase = homing_core::Phase::Idle;
        s_axis = 0xFF;
        return;
    }
    applyResult(r);  // applies stepper_stop; restore runs in poll
}

bool busy() {
    return homing_core::phaseBusy(s_phase.phase);
}

bool faulted() {
    return homing_core::phaseFaulted(s_phase.phase);
}

uint8_t homedMask() { return s_homed_mask; }

void invalidate(uint8_t axis_mask) {
    s_homed_mask &= (uint8_t)~axis_mask;
}

State state() {
    switch (homing_core::phaseReport(s_phase.phase)) {
        case homing_core::PhaseReport::Backoff:
            return State::Backoff;
        case homing_core::PhaseReport::Fault:
            return State::Fault;
        case homing_core::PhaseReport::Search:
            return State::Search;
        case homing_core::PhaseReport::Idle:
            return State::Idle;
    }
    return State::Idle;
}

uint8_t activeAxis() {
    return s_axis;
}

int32_t lastAcceptPositionSteps() {
    return s_phase.accept_position;
}

int32_t homePositionSteps() {
    return s_phase.home_steps;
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
    Serial.print(s_phase.current_ma);
    Serial.print(" speed_hz=");
    Serial.print(s_config.speed_hz);
    Serial.print(" sgthrs=");
    Serial.print(s_config.sgthrs);
    Serial.print(" max_steps=");
    Serial.print(s_config.max_travel_steps);
    Serial.print(" home_steps=");
    Serial.print(s_phase.home_steps);
    Serial.print(" sg=");
    if (s_sg_reads == 0) {
        Serial.print("-");
    } else {
        Serial.print(s_sg_value);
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
