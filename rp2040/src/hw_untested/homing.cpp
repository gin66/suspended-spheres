#include "homing.h"
#include "motion_core.h"

#include <Arduino.h>
#include <stdio.h>

#include "fly_bsp.h"
#include "fly_log.h"
#include "fly_bsp_hw.h"
#include "homing_core.h"
#include "homing_trace.h"
#include "tmc2209.h"

namespace homing {
namespace {

// Measured 2026-11-15 (M0, NEMA-17 pancake, 40 mm spool): negative steps raise
// and positive steps drive into the bottom stop. Flip this for an axis wound
// the other way.

// The 20 ms sample cadence (homing_core::kSgSampleMs) keeps the interrupt-
// masked read under 10 % of the loop and is still fine enough for the
// sustained-stall filter. DIAG is latched in the GPIO ISR, so a pulse shorter
// than this interval is still seen.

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
homing_core::SpanStore s_span_store;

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
homing_core::SgWriteGate s_sg_write_gate;
uint8_t s_written_sgthrs = 90;
constexpr uint8_t kDrvStatusReg = 0x6F;

/* Position-stamped SG_RESULT trace of the last search. One sample per
 * successful 20 ms SG read (~50/s). 10,000 entries cover 200 s, longer than
 * the 176 s AX0 span at 2,000 step/s; beyond that the ring keeps the newest.
 * 10,000 x 8 B = 80,000 B, leaving ~146 KiB of the 256 KiB app RAM for
 * stack/heap (doc/memory_map.md §6). */
constexpr uint32_t kSgLogSize = 10000;
homing_trace::Entry s_sg_log_storage[kSgLogSize];
homing_trace::Ring s_sg_log(s_sg_log_storage, kSgLogSize);

void resetSgLog() {
    s_sg_log.clear();
}

void pushSgLog(int32_t traveled, uint16_t sg, uint16_t thr) {
    s_sg_log.push(homing_trace::Entry{traveled, sg, thr});
}

bool validAxis(uint8_t axis) {
    return axis < tmc2209::kDriverCount;
}

bool stopped(uint8_t axis) {
    const fly_bsp::Ops& bsp = fly_hw_bsp();
    return bsp.stepper_stopped(bsp.ctx, axis);
}

// Debug output must never stall the control loop: SerialUSB::write() blocks
// until the host drains, for up to 1 s per call. Drop a line when the TX FIFO
// has no room instead of blocking the search (the axis is open-loop).
bool log_room() {
    return Serial.availableForWrite() >= 180;
}

void resetSgStats() {
    s_sg_value = 0;
    s_sg_min = 0;
    s_sg_max = 0;
    s_sg_reads = 0;
    s_sg_fails = 0;
}

static void fmtU(char* out, size_t cap, uint32_t v, bool valid) {
    if (valid) snprintf(out, cap, "%u", (unsigned)v);
    else snprintf(out, cap, "-");
}

void printSgStats(const char* tag) {
    if (!log_room()) return;
    char minbuf[16], maxbuf[16];
    fmtU(minbuf, sizeof(minbuf), s_sg_min, s_sg_reads > 0);
    fmtU(maxbuf, sizeof(maxbuf), s_sg_max, s_sg_reads > 0);
    fly_log("home: tmc%u@%u %s sg_read=%u sg_fail=%u sg_min=%s sg_max=%s "
            "sg_thr=%u\n",
            s_axis, s_axis, tag, (unsigned)s_sg_reads, (unsigned)s_sg_fails,
            minbuf, maxbuf, (uint16_t)(2u * s_written_sgthrs));
}


int32_t stepsPerMmQ16(uint8_t axis) {
    int32_t q = mc_axis_steps_per_mm_q16(axis);
    if (q <= 0) q = mc_steps_per_mm_q16();
    return q;
}

void resetRing() {
    homing_core::sg_ring_reset(&s_ring);
    // After a Measure the core owns SGTHRS (sgthrs_cur); show that calibrated
    // value in the trace (Measure and the following Search) instead of the
    // bootstrap. 0 means the plain search, which uses s_config.sgthrs.
    if (s_phase.sgthrs_cur != 0) {
        s_written_sgthrs = (uint8_t)s_phase.sgthrs_cur;
    } else {
        s_written_sgthrs = s_config.sgthrs;
    }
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

    // An accept ends the search with a hard force-stop (the abort below), not
    // a decelerating stopMove: decelerating would carry the axis on into the
    // stop.
    if (r.fx.stepper_stop && !r.accepted && validAxis(axis)) {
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
        fly_log("home: tmc%u@%u raise ma=%u\n", axis, axis,
                (unsigned)r.current_ma);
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
        fly_log("home: tmc%u@%u cancelled\n", s_axis, s_axis);
    }
    if (r.phase == homing_core::Phase::Fault || r.cancelled) {
        s_axis = 0xFF;
    }
}

void finishOk() {
    if (log_room()) {
        fly_log("home: tmc%u@%u ok home_steps=%ld\n", s_axis, s_axis,
                (long)s_phase.home_steps);
    }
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
    pc.pre_down_steps = homing_core::derive_pre_down_steps(
        s_config.pre_down_steps, stepsPerMmQ16(axis));
    pc.pre_down_along_search = s_config.pre_down_along_search;
    // Keep the derived default per axis local: s_config is shared across the
    // queued axes and must not be overwritten by the first axis.
    pc.backoff_steps = homing_core::derive_backoff_steps(
        s_config.backoff_steps, stepsPerMmQ16(axis));
    if (pc.backoff_steps < 1) {
        pc.backoff_steps = 1;
    }
    pc.settle_steps = homing_core::derive_settle_steps(
        s_config.settle_steps, stepsPerMmQ16(axis));
    // Blank the DIAG for ~20 ms after the threshold write (steps at speed).
    pc.settle_steps += homing_core::settle_blank_steps(s_config.speed_hz);
    pc.use_span_cap = s_config.use_span_cap;
    pc.span_turns = homing_core::span_turns(&s_span_store, axis);
    pc.sgthrs = s_config.sgthrs;
    // Band-calibrated homing is the only homing path: size the bounded Measure
    // from the pre-down. It must stay below the pre-down end: with the ball on
    // the endstop, a full-length Measure climbs back to the stop, puts the stop
    // inside the confirming Search prefix and trips until AdjustLimit. Keep
    // 5 mm of mechanical clearance, converted with this axis' steps/mm (5333 ->
    // 4800 on the 30 mm spool).
    pc.measure_steps = homing_core::derive_measure_steps(
        pc.pre_down_steps, stepsPerMmQ16(axis));
    // The band-calibrated path arms the confirming Search right after the
    // acceleration blank: the Measure already set SGTHRS and its prefix is
    // known free, so the legacy settle distance would hide the false trips the
    // confirmation exists to catch.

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
        fly_log("home: tmc%u@%u pre_down steps=%ld measure=%ld settle=%ld\n",
                axis, axis, (long)pc.pre_down_steps, (long)pc.measure_steps,
                (long)pc.settle_steps);
    } else {
        fly_log("home: tmc%u@%u start ma=%u hz=%u sgthrs=%u thr=%u settle=%ld "
                "cap=%ld timeout=%u\n",
                axis, axis, (unsigned)current_ma,
                (unsigned)s_config.speed_hz, (unsigned)s_config.sgthrs,
                (uint16_t)(2u * s_config.sgthrs), (long)pc.settle_steps,
                (long)s_phase.search_cap, (unsigned)s_phase.search_timeout_ms);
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
    if (closed == 0) return;
    uint16_t delayed = 0;
    if (!homing_core::sg_ring_delayed(s_ring, &delayed)) return;
    if (!homing_core::sg_write_allowed(s_sg_write_gate, now_ms)) return;
    if (!homing_core::write_sgthrs(bsp, s_axis, delayed, &s_written_sgthrs)) {
        // Verification failed. Writes have no reply and SGTHRS is write-only;
        // this is usually an IFCNT read failure, so do not retry every roll.
        homing_core::sg_write_record(&s_sg_write_gate, false, now_ms);
        return;
    }
    homing_core::sg_write_record(&s_sg_write_gate, true, now_ms);
    // Keep s_config.sgthrs as the fixed bootstrap so the bench (`home <ax>`,
    // which keeps the base config) and the CAN home (which uses defaults())
    // both start from the same value. s_written_sgthrs is the live value.
    if (!log_room()) return;
    fly_log("home: tmc%u@%u sgthrs write=%u delayed=%u thr=%u\n",
            s_axis, s_axis, (unsigned)s_written_sgthrs, (unsigned)delayed,
            (uint16_t)(2u * s_written_sgthrs));
}

}  // namespace

const Config& defaults() {
    return s_defaults;
}

int32_t defaultPreDownSteps(uint8_t axis) {
    return homing_core::derive_pre_down_steps(s_defaults.pre_down_steps,
                                              stepsPerMmQ16(axis));
}

int32_t defaultBackoffSteps(uint8_t axis) {
    return homing_core::derive_backoff_steps(s_defaults.backoff_steps,
                                             stepsPerMmQ16(axis));
}

bool setSpanTurns(uint8_t axis, uint16_t turns) {
    return homing_core::set_span_turns(&s_span_store, axis, turns);
}

uint16_t spanTurns(uint8_t axis) {
    return homing_core::span_turns(&s_span_store, axis);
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

    if (s_phase.phase == homing_core::Phase::StopWait &&
        !s_phase.stop_timed && stopped(s_axis)) {
        // One DRV_STATUS read on entry (not the full six-register refresh, and
        // not every poll): distinguish a real driver fault from a StallGuard
        // stop. stop_timed is set by stepPhase below, so this runs once.
        uint32_t drv = 0;
        if (bsp.reg_read(bsp.ctx, s_axis, kDrvStatusReg, &drv) &&
            (drv & 0xFu) != 0) {
            raiseFault(homing_core::FaultReason::DriverFault, now_ms);
            return;
        }
    }

    // In Search and Measure, SG sampling runs before the phase step. The
    // SGTHRS ring/decision is Search-only and is skipped once a Measure
    // calibrated the level, so the calibrated SGTHRS is not overwritten.
    bool diag_latched = false;
    bool sg_aborted = false;
    bool diag_for_step = false;
    uint16_t sg_for_step = 0;
    bool sg_valid_for_step = false;
    const bool measuring = (s_phase.phase == homing_core::Phase::Measure);

    if (s_phase.phase == homing_core::Phase::Search || measuring) {
        // Roll the ring and run the SGTHRS decision, THEN sample the latch.
        // After a Measure the level is calibrated and must not be overwritten.
        if (!measuring && !s_phase.measure_done) {
            serviceSearchSg(now_ms);
        } else {
            homing_core::sg_ring_roll(&s_ring, now_ms);
        }

        diag_latched = bsp.diag_pending(bsp.ctx, s_axis);

        bool sg_sampled = false;
        if (homing_core::sg_sample_due(now_ms, s_last_sg_ms)) {
            s_last_sg_ms = now_ms;
            uint16_t value = 0;
            const fly_bsp::SgRead read =
                bsp.sg_read(bsp.ctx, s_axis, true, &value);
            if (read == fly_bsp::SgRead::DiagAbort) {
                sg_aborted = true;
            } else if (read == fly_bsp::SgRead::Ok) {
                s_sg_value = value;
                sg_for_step = value;
                sg_valid_for_step = true;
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
                          (uint16_t)(2u * s_written_sgthrs));
            }
        }

        diag_for_step = homing_core::diagForEval(diag_latched, sg_aborted);

        if ((int32_t)(now_ms - s_next_log_ms) >= 0) {
            s_next_log_ms += 500;
            if (log_room()) {
            const uint32_t elapsed_log_ms =
                (now_ms >= s_phase.start_ms)
                    ? (uint32_t)(now_ms - s_phase.start_ms)
                    : 0;
            const int32_t travel =
                homing_core::travelAt(elapsed_log_ms, s_config.speed_hz,
                                      s_config.accel_hz2, s_phase.search_cap);
            char sgbuf[16], minbuf[16], maxbuf[16];
            fmtU(sgbuf, sizeof(sgbuf), s_sg_value, s_sg_reads > 0);
            fmtU(minbuf, sizeof(minbuf), s_sg_min, s_sg_reads > 0);
            fmtU(maxbuf, sizeof(maxbuf), s_sg_max, s_sg_reads > 0);
            fly_log("home: tmc%u@%u t=%u travel=%ld ma=%u sg=%s thr=%u lvl=%u "
                    "sg_min=%s sg_max=%s sg_read=%u sg_fail=%u ev=%u abort=%u "
                    "diag=%u\n",
                    s_axis, s_axis, (unsigned)elapsed_log_ms, (long)travel,
                    (unsigned)s_phase.current_ma, sgbuf,
                    (uint16_t)(2u * s_written_sgthrs),
                    fly_hw_diag_level(s_axis) ? 1u : 0u, minbuf, maxbuf,
                    (unsigned)s_sg_reads, (unsigned)s_sg_fails,
                    diag_latched ? 1u : 0u, sg_aborted ? 1u : 0u,
                    diag_for_step ? 1u : 0u);
            }
        }
    }

    homing_core::PhaseInput in;
    in.now_ms = now_ms;
    in.stepper_stopped = stopped(s_axis);
    in.diag = diag_for_step;
    // The commanded travel from travelAt is the search model; the executed
    // position is not read every poll. FastAccelStepper 2.0.2's
    // getCurrentPosition() no longer blocks for the move (it drops at most four
    // stale FIFO words and samples the current count), but the accept still
    // uses the commanded travel, which is also how N is defined.
    const uint32_t elapsed_ms =
        (now_ms >= s_phase.start_ms) ? (uint32_t)(now_ms - s_phase.start_ms) : 0;
    in.stepper_position =
        (int32_t)s_config.up_sign *
        homing_core::travelAt(elapsed_ms, s_config.speed_hz,
                              s_config.accel_hz2, s_phase.search_cap);
    in.ops = &bsp;
    in.axis = s_axis;
    in.sg = sg_for_step;
    in.sg_valid = sg_valid_for_step;

    homing_core::PhaseResult r = homing_core::stepPhase(&s_phase, in);

    // Accept bookkeeping: the core already stored the commanded position.
    if (r.accepted) {
        s_detect_travel = (int32_t)s_config.up_sign * in.stepper_position;
        s_detected = true;
        s_detect_ms = now_ms;
    }

    // Apply the stop/abort before any debug output: a blocking Serial line here
    // would keep the open-loop axis driving into the stop.
    applyResult(r);

    if (r.accepted && log_room()) {
        fly_log("home: tmc%u@%u accept t=%u travel=%ld pos=%ld ev=%u abort=%u\n",
                s_axis, s_axis, (uint32_t)(now_ms - s_phase.start_ms),
                (long)s_detect_travel, (long)r.accept_position,
                diag_latched ? 1u : 0u, sg_aborted ? 1u : 0u);
        printSgStats("accept-sg");
    }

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
    /* Mechanical wiring, not the last search direction: a span's reverse home
     * must not flip every later position report. The per-home override only
     * changes the search direction inside start(). */
    if (axis >= tmc2209::kDriverCount) return -1;
    return kAxisUpSign[axis];
}

void printState() {
    const char* state_str = "idle";
    switch (state()) {
        case State::Idle:
            state_str = "idle";
            break;
        case State::Search:
            state_str = "search";
            break;
        case State::Backoff:
            state_str = "backoff";
            break;
        case State::Fault:
            state_str = "fault";
            break;
    }
    char axisbuf[8], sgbuf[16], minbuf[16], maxbuf[16], reasonbuf[96];
    if (validAxis(s_axis)) {
        snprintf(axisbuf, sizeof(axisbuf), "%u", (unsigned)s_axis);
    } else {
        snprintf(axisbuf, sizeof(axisbuf), "-");
    }
    fmtU(sgbuf, sizeof(sgbuf), s_sg_value, s_sg_reads > 0);
    fmtU(minbuf, sizeof(minbuf), s_sg_min, s_sg_reads > 0);
    fmtU(maxbuf, sizeof(maxbuf), s_sg_max, s_sg_reads > 0);
    if (s_reason[0] != '\0') {
        snprintf(reasonbuf, sizeof(reasonbuf), " reason=%s", s_reason);
    } else {
        snprintf(reasonbuf, sizeof(reasonbuf), "");
    }
    fly_log("home: state=%s axis=%s ma=%u speed_hz=%u sgthrs=%u max_steps=%ld "
            "home_steps=%ld sg=%s sg_min=%s sg_max=%s sg_read=%u sg_fail=%u%s\n",
            state_str, axisbuf, (unsigned)s_phase.current_ma,
            (unsigned)s_config.speed_hz, (unsigned)s_config.sgthrs,
            (long)s_config.max_travel_steps, (long)s_phase.home_steps, sgbuf,
            minbuf, maxbuf, (unsigned)s_sg_reads, (unsigned)s_sg_fails,
            reasonbuf);
}

void logClear() {
    resetSgLog();
}

void logPrint() {
    fly_log("home log: samples=%u kept=%u\n", (unsigned)s_sg_log.total(),
            (unsigned)s_sg_log.kept());
    fly_log("traveled,sg,thr\n");
    char row[32];
    for (uint32_t i = 0; i < s_sg_log.kept(); ++i) {
        if (homing_trace::format_row(s_sg_log.at(i), row, sizeof(row)) > 0) {
            fly_log("%s\n", row);
        }
    }
    fly_log("home log: end\n");
}

}  // namespace homing
