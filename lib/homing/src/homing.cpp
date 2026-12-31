// Homing policy over fly_bsp::Ops. No Arduino, no TMC driver, no millis and
// no Serial: every observation and every effect arrives through the ops table
// and the callbacks on the controller. The phase decisions themselves are
// homing_core; this file adds the bookkeeping around them (which axis runs,
// the SG statistics, the trace, the log lines) and turns a refused BSP call
// into a fault.

#include "homing.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace homing {
namespace {

constexpr uint8_t kDrvStatusReg = 0x6F;

bool validAxis(uint8_t axis) { return axis < fly_bsp::kAxisCount; }

// The mask of the drives that exist. Written as a shift so it cannot overflow
// the mask type when kAxisCount grows.
uint8_t maskOfDrives() {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        mask |= (uint8_t)(1u << i);
    }
    return mask;
}

bool stopped(const fly_bsp::Ops& bsp, uint8_t axis) {
    return bsp.stepper_stopped(bsp.ctx, axis);
}

bool driverReady(const fly_bsp::Ops& bsp, uint8_t axis) {
    return bsp.driver_ready(bsp.ctx, axis);
}

// Debug output must never stall the control loop: a blocking write can hold
// the host for up to a second per call. The caller supplies the room test
// (the board's `Serial.availableForWrite()` headroom) so this file names no
// sink of its own.
bool logRoom(const Controller& c) {
    if (c.log_line == nullptr || c.log_room == nullptr) return false;
    return c.log_room(c.log_ctx);
}

void emit(const Controller& c, const char* fmt, ...) {
    if (!logRoom(c)) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    c.log_line(buf, c.log_ctx);
}

// Critical lines (phase start/transition, accept and final ok) must not be
// dropped when Serial TX is momentarily full: hold them in a small FIFO and
// retry on later polls (flushed before the Idle early-return), instead of
// losing e.g. a pre_down header or an ok line that never arrives.
void flushPending(Controller& c) {
    while (c.log_pending_count > 0 && logRoom(c)) {
        c.log_line(c.log_pending[c.log_pending_head], c.log_ctx);
        if (++c.log_pending_head >= 4) c.log_pending_head = 0;
        --c.log_pending_count;
    }
}

void emitCritical(Controller& c, const char* fmt, ...) {
    if (c.log_line == nullptr) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (!logRoom(c)) {
        // Hold the line; a full FIFO drops only its oldest entry.
        const uint8_t idx =
            (uint8_t)((c.log_pending_head + c.log_pending_count) % 4);
        memcpy(c.log_pending[idx], buf, (size_t)n < sizeof(buf) ? n + 1 : sizeof(buf));
        if (c.log_pending_count < 4) {
            ++c.log_pending_count;
        } else if (++c.log_pending_head >= 4) {
            c.log_pending_head = 0;
        }
        return;
    }
    flushPending(c);
    c.log_line(buf, c.log_ctx);
}

// The driver's normal settings for one axis. A null table is a caller that
// has none (a host test): the search then has nothing to restore to, `saved`
// stays false and the restore step is skipped instead of writing values that
// were never read.
homing_core::RestoreState savedRestore(const Controller& c, uint8_t axis) {
    homing_core::RestoreState st;
    if (c.driver_config == nullptr) {
        return st;
    }
    st.saved = c.driver_config(c.log_ctx, axis, &st);
    return st;
}

int32_t stepsPerMmQ16(const Controller& c, uint8_t axis) {
    if (c.steps_per_mm_q16 == nullptr) return 0;
    const int32_t q = c.steps_per_mm_q16(c.log_ctx, axis);
    return q > 0 ? q : 0;
}

void resetSgStats(Controller& c) {
    c.sg_value = 0;
    c.sg_band_samples = 0;
    c.sg_band_min = 0;
    c.sg_band_max = 0;
    c.sg_min = 0;
    c.sg_max = 0;
    c.sg_reads = 0;
    c.sg_fails = 0;
}

void fmtU(char* out, uint32_t cap, uint32_t v, bool valid) {
    if (valid) {
        snprintf(out, cap, "%u", (unsigned)v);
    } else {
        snprintf(out, cap, "-");
    }
}

// The ring, the SGTHRS gate and the SG statistics all belong to one search:
// a ring reset starts a new bucket at the search start and the statistics of
// the previous home are gone.
void resetRing(Controller& c) {
    homing_core::sg_ring_reset(&c.ring);
    // After a Measure the core owns SGTHRS (sgthrs_cur); show that calibrated
    // value in the trace (Measure and the following Search) instead of the
    // bootstrap. 0 means the plain search, which uses config.sgthrs.
    if (c.phase.sgthrs_cur != 0) {
        c.written_sgthrs = (uint8_t)c.phase.sgthrs_cur;
    } else {
        c.written_sgthrs = c.config.sgthrs;
    }
    c.last_sg_ms = c.phase.start_ms;
    c.next_log_ms = c.phase.start_ms + kLogIntervalMs;
    resetSgStats(c);
    c.detected = false;
    c.detect_ms = 0;
    c.detect_travel = 0;
}

void applyResult(Controller& c, const fly_bsp::Ops& bsp,
                 const homing_core::PhaseResult& r);

void raiseFault(Controller& c, const fly_bsp::Ops& bsp,
                homing_core::FaultReason reason, uint32_t now_ms) {
    applyResult(c, bsp, homing_core::raiseFault(&c.phase, reason, now_ms));
}

// The phases that run without any SG sampling: without a line on entry a
// home reads as a silent gap (todo/14). Adjust/Retract/Crawl/Backoff/StopWait
// all get one; the sampled phases (Measure/Search) already log every 500 ms.
const char* phaseName(homing_core::Phase p) {
    switch (p) {
        case homing_core::Phase::Adjust:   return "adjust";
        case homing_core::Phase::Retract:  return "retract";
        case homing_core::Phase::Crawl:    return "crawl";
        case homing_core::Phase::Backoff:  return "backoff";
        case homing_core::Phase::StopWait: return "stopwait";
        default:                           return nullptr;
    }
}

void printSgStats(Controller& c, const char* tag) {
    char minbuf[16], maxbuf[16];
    fmtU(minbuf, sizeof(minbuf), c.sg_min, c.sg_reads > 0);
    fmtU(maxbuf, sizeof(maxbuf), c.sg_max, c.sg_reads > 0);
    emitCritical(c,
         "home: tmc%u@%u %s sg_read=%u sg_fail=%u sg_min=%s sg_max=%s "
         "sg_thr=%u\n",
         c.axis, c.axis, tag, (unsigned)c.sg_reads, (unsigned)c.sg_fails,
         minbuf, maxbuf, (uint16_t)(2u * c.written_sgthrs));
}

// Apply one pure result's ordered effects through the BSP. Which call runs in
// which order is homing_core::applyEffects; this file only adds the local
// bookkeeping around it (reconfigure, the ring reset, the log lines) and turns
// a refused call into a fault.
void applyResult(Controller& c, const fly_bsp::Ops& bsp,
                 const homing_core::PhaseResult& r) {
    const uint8_t axis = c.axis;
    const uint32_t now_ms = bsp.now_ms(bsp.ctx);

    // Slow crawl / normal-speed remainder: the pure core sets fx.reconfig_*;
    if (axis != 0xff && r.fx.reconfig_speed_hz > 0) {
        bsp.stepper_configure(bsp.ctx, axis,
                            r.fx.reconfig_speed_hz,
                            r.fx.reconfig_accel_hz2);
    } else if (r.reconfigure) {
        bsp.stepper_configure(bsp.ctx, axis,
                            c.config.speed_hz,
                            c.config.accel_hz2);
    }
    if (r.reset_ring) {
        resetRing(c);
    }

    // The axis must exist for any of the calls to be meaningful.
    const homing_core::FaultReason failed =
        validAxis(axis) ? homing_core::applyEffects(bsp, axis, r)
                        : homing_core::FaultReason::None;
    if (failed != homing_core::FaultReason::None) {
        raiseFault(c, bsp, failed, now_ms);
        return;
    }
    if (r.fx.raise_current) {
        emit(c, "home: tmc%u@%u raise ma=%u\n", axis, axis,
             (unsigned)r.fx.current_ma);
    }

    // Restore runs before backoff; backoff starts only when restore succeeded.
    if (r.restore_normal) {
        const bool ok = homing_core::restoreNormal(bsp, axis, &c.phase.restore);
        const homing_core::PhaseResult rr =
            homing_core::restoreApplied(&c.phase, ok, now_ms);
        // The restore continuation (StopWait -> Crawl/Backoff) is decided
        // inside applyResult, out of poll()'s view: log the entry here too.
        const char* pname = phaseName(rr.phase);
        if (pname != nullptr) {
            emitCritical(c, "home: tmc%u@%u phase=%s\n", c.axis, c.axis, pname);
        }
        applyResult(c, bsp, rr);
        return;
    }

    if (r.faulted) {
        if (r.fault != homing_core::FaultReason::None) {
            c.reason = homing_core::faultReasonString(r.fault);
        }
        // todo/25: the fault must reach the log. It used to be silent — only
        // `home status` showed the reason, and a bench script or a CAN
        // operator saw a home that never completed.
        emitCritical(c, "home: tmc%u@%u fault=%s\n", axis, axis,
                     c.reason[0] != '\0' ? c.reason : "?");
        if (validAxis(axis)) {
            c.homed_mask &= (uint8_t)~(1u << axis);
        }
        c.pending_mask = 0;
    }
    if (r.homed && validAxis(axis)) {
        c.homed_mask |= (uint8_t)(1u << axis);
    }
    if (r.cancelled) {
        emit(c, "home: tmc%u@%u cancelled\n", c.axis, c.axis);
    }
    if (r.phase == homing_core::Phase::Fault || r.cancelled) {
        c.axis = 0xFF;
    }
}

void finishOk(Controller& c) {
    emitCritical(c, "home: tmc%u@%u ok home_steps=%ld\n", c.axis, c.axis,
         (long)c.phase.home_steps);
    c.axis = 0xFF;
    c.phase.restore.saved = false;
}

// Returns false when this axis is skipped at the precheck (driver dropped
// or stepper running between start() and its turn in a queued HOME ALL):
// the axis is logged, not faulted into dropping every remaining queue entry.
bool beginAxis(Controller& c, const fly_bsp::Ops& bsp, uint8_t axis) {
    if (!driverReady(bsp, axis)) {
        emitCritical(c,
                     "home: tmc%u@%u skipped (driver not ready)\n", axis,
                     axis);
        return false;
    }
    if (!stopped(bsp, axis)) {
        emitCritical(c,
                     "home: tmc%u@%u skipped (stepper running)\n", axis,
                     axis);
        return false;
    }

    c.axis = axis;
    c.homed_mask &= (uint8_t)~(1u << axis);
    c.reason = "";
    c.log_total = 0;
    c.log_head = 0;

    c.phase.restore = savedRestore(c, axis);

    /* The adaptive threshold measures the free SG at the run current; no
     * current escalation is needed. */
    const uint16_t current_ma = c.phase.restore.run_ma;

    // TMC setup (spread-cycle off, currents, stall guard, TCOOLTHRS) runs
    // inside homing_core::startPhase over the BSP, ordered + faulting.
    const int32_t q16 = stepsPerMmQ16(c, axis);
    homing_core::PhaseConfig pc;
    pc.search_down = c.config.search_down;
    pc.speed_hz = c.config.speed_hz;
    pc.accel_hz2 = c.config.accel_hz2;
    pc.microsteps = c.config.microsteps;
    pc.max_travel_steps = homing_core::derive_max_travel_steps(
        c.config.max_travel_steps, q16);
    pc.timeout_ms = c.config.timeout_ms;
    /* The 60 s homing figure is a target. A derived ceiling cap has to be
     * reachable, so the timeout grows with the cap and is never shortened. */
    if (c.config.max_travel_steps <= 0 && pc.max_travel_steps > 0 &&
        pc.speed_hz > 0) {
        const uint64_t need =
            (uint64_t)pc.max_travel_steps * 1000ull / pc.speed_hz + 10000ull;
        if (need > pc.timeout_ms && need <= 0xffffffffull) {
            pc.timeout_ms = (uint32_t)need;
        }
    }
    pc.settle_ms = c.config.settle_ms;
    pc.step_ma = c.config.step_ma;
    pc.run_ma = c.phase.restore.run_ma;
    pc.pre_down_steps = c.config.pre_down_mm >= 0
        ? homing_core::steps_for_mm(c.config.pre_down_mm, q16)
        : homing_core::derive_pre_down_steps(c.config.pre_down_steps, q16);
    pc.pre_down_along_search = c.config.pre_down_along_search;
    // Keep the derived default per axis local: c.config is shared across the
    // queued axes and must not be overwritten by the first axis.
    pc.backoff_steps = c.config.backoff_mm > 0
        ? homing_core::steps_for_mm(c.config.backoff_mm, q16)
        : homing_core::derive_backoff_steps(c.config.backoff_steps, q16);
    if (pc.backoff_steps < 1) {
        pc.backoff_steps = 1;
    }
    pc.crawl_steps = c.config.crawl_mm >= 0
        ? homing_core::steps_for_mm(c.config.crawl_mm, q16)
        : homing_core::derive_crawl_steps(c.config.crawl_steps, q16);
    if (c.config.crawl_speed_0p1mm_s > 0 && pc.crawl_steps > 0) {
        /* crawl speed (0.1 mm/s) -> duration for crawl_steps at that rate. */
        const uint32_t speed_steps_s = (uint32_t)(((uint64_t)
            c.config.crawl_speed_0p1mm_s * (uint64_t)q16) / 655360u);
        if (speed_steps_s > 0) {
            const uint64_t ms = (uint64_t)pc.crawl_steps * 1000u / speed_steps_s;
            pc.crawl_ms = ms > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)ms;
        }
    }
    // A crawl that covers the whole backoff leaves no remainder; disable it.
    if (pc.crawl_steps <= 0 || pc.crawl_steps >= pc.backoff_steps) {
        pc.crawl_steps = -1;
    }
    pc.settle_steps = c.config.settle_mm >= 0
        ? homing_core::steps_for_mm(c.config.settle_mm, q16)
        : homing_core::derive_settle_steps(c.config.settle_steps, q16);
    // Blank the DIAG for ~20 ms after the threshold write (steps at speed).
    pc.settle_steps += homing_core::settle_blank_steps(c.config.speed_hz);
    pc.use_span_cap = c.config.use_span_cap;
    pc.span_turns = homing_core::span_turns(&c.spans, axis);
    pc.sgthrs = c.config.sgthrs;
    // Band-calibrated homing is the only homing path: size the bounded Measure
    // from the pre-down. It must stay below the pre-down end: with the ball on
    // the endstop, a full-length Measure climbs back to the stop, puts the stop
    // inside the confirming Search prefix and trips until AdjustLimit. Keep
    // 5 mm of mechanical clearance, converted with this axis' steps/mm (5333 ->
    // 4800 on the 30 mm spool).
    pc.measure_steps = homing_core::derive_measure_steps(pc.pre_down_steps,
                                                         q16);
    // The band-calibrated path arms the confirming Search right after the
    // acceleration blank: the Measure already set SGTHRS and its prefix is
    // known free, so the legacy settle distance would hide the false trips the
    // confirmation exists to catch.

    // The pure sequencer decides; apply its effects through the BSP.
    const homing_core::PhaseResult r = homing_core::startPhase(
        &c.phase, pc, bsp.now_ms(bsp.ctx), current_ma, &bsp, axis);

    bsp.stepper_enable(bsp.ctx, axis, true);
    bsp.stepper_configure(bsp.ctx, axis, c.config.speed_hz,
                          c.config.accel_hz2);

    // One refresh with the axis stopped, to clear a stale stall state.
    // Nothing to read here: the driver owns its register cache and the DIAG
    // latches are dropped below.
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        bsp.diag_clear(bsp.ctx, i);
    }

    if (pc.pre_down_steps > 0) {
        emitCritical(c, "home: tmc%u@%u pre_down steps=%ld measure=%ld settle=%ld\n",
             axis, axis, (long)pc.pre_down_steps, (long)pc.measure_steps,
             (long)pc.settle_steps);
    } else {
        emitCritical(c, "home: tmc%u@%u start ma=%u hz=%u sgthrs=%u thr=%u settle=%ld "
                "cap=%ld timeout=%u\n",
             axis, axis, (unsigned)current_ma, (unsigned)c.config.speed_hz,
             (unsigned)c.config.sgthrs, (uint16_t)(2u * c.config.sgthrs),
             (long)pc.settle_steps, (long)c.phase.search_cap,
             (unsigned)c.phase.search_timeout_ms);
    }

    applyResult(c, bsp, r);
    return true;
}

void startNext(Controller& c, const fly_bsp::Ops& bsp) {
    if (c.pending_mask == 0) {
        c.phase.phase = homing_core::Phase::Idle;
        c.axis = 0xFF;
        return;
    }
    uint8_t axis = 0;
    while (axis < fly_bsp::kAxisCount &&
           (c.pending_mask & (uint8_t)(1u << axis)) == 0) {
        ++axis;
    }
    if (axis >= fly_bsp::kAxisCount) {
        c.pending_mask = 0;
        c.phase.phase = homing_core::Phase::Idle;
        c.axis = 0xFF;
        return;
    }
    c.pending_mask &= (uint8_t)~(1u << axis);
    if (!beginAxis(c, bsp, axis)) {
        // Skipped at the precheck: try the next queued axis instead of
        // stalling or dropping the rest.
        if (c.pending_mask != 0) {
            startNext(c, bsp);
        } else {
            c.phase.phase = homing_core::Phase::Idle;
            c.axis = 0xFF;
        }
    } else if (c.pending_mask != 0 && c.phase.phase == homing_core::Phase::Idle) {
        // beginAxis did not start a phase (e.g. it faulted before starting);
        // keep the queue moving rather than leaving pending entries stranded.
    }
}

// Search-phase SG ring + one SGTHRS write decision, applied over the BSP.
void serviceSearchSg(Controller& c, const fly_bsp::Ops& bsp,
                     uint32_t now_ms) {
    // Roll first, decide once per roll, then take this poll's sample. A sample
    // at a bucket boundary therefore starts the new bucket.
    const uint8_t closed = homing_core::sg_ring_roll(&c.ring, now_ms);
    if (closed == 0) return;
    uint16_t delayed = 0;
    if (!homing_core::sg_ring_delayed(c.ring, &delayed)) return;
    if (!homing_core::sg_write_allowed(c.sg_write_gate, now_ms)) return;
    if (!homing_core::write_sgthrs(bsp, c.axis, delayed, &c.written_sgthrs)) {
        // Verification failed. Writes have no reply and SGTHRS is write-only;
        // this is usually an IFCNT read failure, so do not retry every roll.
        homing_core::sg_write_record(&c.sg_write_gate, false, now_ms);
        return;
    }
    homing_core::sg_write_record(&c.sg_write_gate, true, now_ms);
    // Keep config.sgthrs as the fixed bootstrap so the bench (`home <ax>`,
    // which keeps the base config) and the CAN home (which uses defaults())
    // both start from the same value. written_sgthrs is the live value.
    emit(c, "home: tmc%u@%u sgthrs write=%u delayed=%u thr=%u\n", c.axis,
         c.axis, (unsigned)c.written_sgthrs, (unsigned)delayed,
         (uint16_t)(2u * c.written_sgthrs));
}

}  // namespace

void init(Controller& c, const Config& defaults,
          homing_trace::Entry* log_storage) {
    c.defaults = defaults;
    c.config = defaults;
    c.spans = homing_core::SpanStore{};
    c.phase = homing_core::PhaseState{};
    c.pending_mask = 0;
    c.axis = 0xFF;
    c.homed_mask = 0;
    c.reason = "";
    c.ring = homing_core::SgRing{};
    c.sg_write_gate = homing_core::SgWriteGate{};
    c.written_sgthrs = defaults.sgthrs;
    for (int i = 0; i < 4; ++i) c.log_pending[i][0] = '\0';
    c.log_pending_head = 0;
    c.log_pending_count = 0;
    c.next_log_ms = 0;
    c.last_sg_ms = 0;
    resetSgStats(c);
    c.detect_ms = 0;
    c.detect_travel = 0;
    c.detected = false;
    c.log_storage = log_storage;
    c.log_capacity = kSgLogSize;
    c.log_total = 0;
    c.log_head = 0;
}

const Config& defaults(const Controller& c) { return c.defaults; }

int32_t defaultPreDownSteps(const Controller& c, uint8_t axis) {
    const int32_t q = stepsPerMmQ16(c, axis);
    return c.defaults.pre_down_mm >= 0
        ? homing_core::steps_for_mm(c.defaults.pre_down_mm, q)
        : homing_core::derive_pre_down_steps(c.defaults.pre_down_steps, q);
}

int32_t defaultBackoffSteps(const Controller& c, uint8_t axis) {
    const int32_t q = stepsPerMmQ16(c, axis);
    return c.defaults.backoff_mm > 0
        ? homing_core::steps_for_mm(c.defaults.backoff_mm, q)
        : homing_core::derive_backoff_steps(c.defaults.backoff_steps, q);
}

bool setSpanTurns(Controller& c, uint8_t axis, uint16_t turns) {
    return homing_core::set_span_turns(&c.spans, axis, turns);
}

uint16_t spanTurns(const Controller& c, uint8_t axis) {
    return homing_core::span_turns(&c.spans, axis);
}

bool start(Controller& c, const fly_bsp::Ops& bsp, uint8_t axis_mask,
           const Config* override_config) {
    c.start_reject = StartReject::None;
    c.start_reject_axis = 0xFF;
    // Idle and Fault accept a new queue; a running search does not.
    if (c.phase.phase != homing_core::Phase::Idle &&
        c.phase.phase != homing_core::Phase::Fault) {
        c.start_reject = StartReject::Busy;
        return false;
    }
    // Bits outside the drive count are an invalid request, not a silent no-op.
    if (axis_mask == 0 || (axis_mask & (uint8_t)~maskOfDrives()) != 0) {
        c.start_reject = StartReject::InvalidMask;
        return false;
    }
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if ((axis_mask & (uint8_t)(1u << i)) == 0) {
            continue;
        }
        if (!driverReady(bsp, i)) {
            c.start_reject = StartReject::NotReady;
            c.start_reject_axis = i;
            return false;
        }
        if (!stopped(bsp, i)) {
            c.start_reject = StartReject::Running;
            c.start_reject_axis = i;
            return false;
        }
    }

    c.config = override_config != nullptr ? *override_config : c.defaults;
    c.pending_mask = axis_mask;
    c.reason = "";
    c.phase.phase = homing_core::Phase::Idle;
    startNext(c, bsp);
    return true;
}

StartReject startReject(const Controller& c) { return c.start_reject; }
uint8_t startRejectAxis(const Controller& c) { return c.start_reject_axis; }

void poll(Controller& c, const fly_bsp::Ops& bsp, uint32_t now_ms) {
    flushPending(c);
    if (c.phase.phase == homing_core::Phase::Idle ||
        c.phase.phase == homing_core::Phase::Fault) {
        return;
    }
    if (!validAxis(c.axis)) {
        c.phase.phase = homing_core::Phase::Idle;
        return;
    }

    if (c.phase.phase == homing_core::Phase::StopWait &&
        !c.phase.stop_timed && stopped(bsp, c.axis)) {
        // One DRV_STATUS read on entry (not the full six-register refresh, and
        // not every poll): distinguish a real driver fault from a StallGuard
        // stop. stop_timed is set by stepPhase below, so this runs once.
        uint32_t drv = 0;
        if (bsp.reg_read(bsp.ctx, c.axis, kDrvStatusReg, &drv) &&
            (drv & 0xFu) != 0) {
            raiseFault(c, bsp, homing_core::FaultReason::DriverFault, now_ms);
            return;
        }
    }

    // In Search and Measure, SG sampling runs before the phase step. The
    // SGTHRS ring/decision is Search-only and is skipped once a Measure
    // calibrated the level, so the calibrated SGTHRS is not overwritten.
    bool diag_latched = false;
    bool diag_level = false;
    bool sg_aborted = false;
    bool diag_for_step = false;
    uint16_t sg_for_step = 0;
    bool sg_valid_for_step = false;
    const bool measuring = (c.phase.phase == homing_core::Phase::Measure);

    if (c.phase.phase == homing_core::Phase::Search || measuring) {
        // Roll the ring and run the SGTHRS decision, THEN sample the latch.
        // After a Measure the level is calibrated and must not be overwritten.
        if (!measuring && !c.phase.measure_done) {
            serviceSearchSg(c, bsp, now_ms);
        } else {
            homing_core::sg_ring_roll(&c.ring, now_ms);
        }

        diag_latched = bsp.diag_pending(bsp.ctx, c.axis);
        // The live level every search/measure poll: a stop that holds DIAG
        // high after the window-open clear raises no new edge. The core gates
        // it with the same ramp/settle/decel window as the edge.
        diag_level = bsp.diag_level(bsp.ctx, c.axis);

        bool sg_sampled = false;
        if (homing_core::sg_sample_due(now_ms, c.last_sg_ms)) {
            c.last_sg_ms = now_ms;
            uint16_t value = 0;
            const fly_bsp::SgRead read =
                bsp.sg_read(bsp.ctx, c.axis, true, &value);
            if (read == fly_bsp::SgRead::DiagAbort) {
                sg_aborted = true;
            } else if (read == fly_bsp::SgRead::Ok) {
                c.sg_value = value;
                sg_for_step = value;
                sg_valid_for_step = true;
                ++c.sg_reads;
                if (c.sg_reads == 1 || value < c.sg_min) {
                    c.sg_min = value;
                }
                if (c.sg_reads == 1 || value > c.sg_max) {
                    c.sg_max = value;
                }
                homing_core::sg_ring_sample(&c.ring, value, now_ms);
                sg_sampled = true;
            } else {
                ++c.sg_fails;
            }
            if (sg_sampled) {
                const uint32_t elapsed_ms =
                    (now_ms >= c.phase.start_ms)
                        ? (uint32_t)(now_ms - c.phase.start_ms)
                        : 0;
                const int32_t traveled = homing_core::travelAt(
                    elapsed_ms, c.config.speed_hz, c.config.accel_hz2,
                    c.phase.search_cap);
                // Band-window SG only: the same ramp/decel blanking
                // homing_core::bandOpen gates its calibration with, so a ramp
                // dip to 0 cannot pollute the reported free band.
                if (value != 0 &&
                    homing_core::bandOpen(elapsed_ms, traveled,
                                          c.config.speed_hz,
                                          c.config.accel_hz2,
                                          c.phase.search_cap)) {
                    ++c.sg_band_samples;
                    if (c.sg_band_samples == 1 || value < c.sg_band_min) {
                        c.sg_band_min = value;
                    }
                    if (c.sg_band_samples == 1 || value > c.sg_band_max) {
                        c.sg_band_max = value;
                    }
                }
                /* One sample per successful read; the ring keeps the newest
                 * log_capacity entries. */
                c.log_storage[c.log_head] = homing_trace::Entry{
                    traveled, value, (uint16_t)(2u * c.written_sgthrs)};
                c.log_head = (c.log_head + 1u) % c.log_capacity;
                ++c.log_total;
            }
        }

        diag_for_step = homing_core::diagForEval(diag_latched, sg_aborted);

        if ((int32_t)(now_ms - c.next_log_ms) >= 0) {
            c.next_log_ms += kLogIntervalMs;
            const uint32_t elapsed_log_ms =
                (now_ms >= c.phase.start_ms)
                    ? (uint32_t)(now_ms - c.phase.start_ms)
                    : 0;
            const int32_t travel = homing_core::travelAt(
                elapsed_log_ms, c.config.speed_hz, c.config.accel_hz2,
                c.phase.search_cap);
            char sgbuf[16], minbuf[16], maxbuf[16];
            fmtU(sgbuf, sizeof(sgbuf), c.sg_value, c.sg_reads > 0);
            fmtU(minbuf, sizeof(minbuf), c.sg_min, c.sg_reads > 0);
            fmtU(maxbuf, sizeof(maxbuf), c.sg_max, c.sg_reads > 0);
            // Executed position read once per log line (not every poll, so
            // it never stalls the search): if pos= stops rising while travel=
            // climbs, the move is stuck/dropped instead of a healthy search.
            const int32_t pos = (bsp.stepper_position != nullptr)
                                    ? bsp.stepper_position(bsp.ctx, c.axis)
                                    : 0;
            emit(c,
                 "home: tmc%u@%u t=%u travel=%ld pos=%ld ma=%u sg=%s thr=%u "
                 "lvl=%u sg_min=%s sg_max=%s bsg=%u:%d..%d "
                 "sg_read=%u sg_fail=%u ev=%u abort=%u diag=%u\n",
                 c.axis, c.axis, (unsigned)elapsed_log_ms, (long)travel,
                 (long)pos, (unsigned)c.phase.current_ma, sgbuf,
                 (uint16_t)(2u * c.written_sgthrs), diag_level ? 1u : 0u,
                 minbuf, maxbuf, (unsigned)c.sg_band_samples,
                 c.sg_band_samples ? (int32_t)c.sg_band_min : -1,
                 c.sg_band_samples ? (int32_t)c.sg_band_max : -1,
                 (unsigned)c.sg_reads, (unsigned)c.sg_fails,
                 diag_latched ? 1u : 0u, sg_aborted ? 1u : 0u,
                 diag_for_step ? 1u : 0u);
        }
    }

    homing_core::PhaseInput in;
    in.now_ms = now_ms;
    in.stepper_stopped = stopped(bsp, c.axis);
    in.diag = diag_for_step;
    in.diag_level = diag_level;
    // The commanded travel from travelAt is the search model; the executed
    // position is not read every poll. The stepper's position read no longer
    // blocks for the move, but the accept still uses the commanded travel,
    // which is also how N is defined.
    const uint32_t elapsed_ms =
        (now_ms >= c.phase.start_ms) ? (uint32_t)(now_ms - c.phase.start_ms)
                                     : 0;
    in.stepper_position =
        (c.config.search_down ? +1 : -1) *
        homing_core::travelAt(elapsed_ms, c.config.speed_hz,
                              c.config.accel_hz2, c.phase.search_cap);
    in.ops = &bsp;
    in.axis = c.axis;
    in.sg = sg_for_step;
    in.sg_valid = sg_valid_for_step;

    const homing_core::Phase phase_before = c.phase.phase;
    homing_core::PhaseResult r = homing_core::stepPhase(&c.phase, in);
    // Adjust/Retract/Crawl/StopWait/Backoff never log from the Search-only
    // sampling block, so a phase change into one of them is silent without
    // this line (todo/14).
    if (r.phase != phase_before) {
        const char* pname = phaseName(r.phase);
        if (pname != nullptr) {
            emitCritical(c, "home: tmc%u@%u phase=%s\n", c.axis, c.axis, pname);
        }
    }

    // Accept bookkeeping: the core already stored the commanded position.
    if (r.accepted) {
        c.detect_travel = (c.config.search_down ? +1 : -1) * in.stepper_position;
        c.detected = true;
        c.detect_ms = now_ms;
    }

    // Apply the stop/abort before any debug output: a blocking line here would
    // keep the open-loop axis driving into the stop.
    applyResult(c, bsp, r);

    if (r.accepted) {
        emitCritical(c, "home: tmc%u@%u accept t=%u travel=%ld pos=%ld ev=%u "
                "abort=%u\n",
             c.axis, c.axis, (uint32_t)(now_ms - c.phase.start_ms),
             (long)c.detect_travel, (long)r.accept_position,
             diag_latched ? 1u : 0u, sg_aborted ? 1u : 0u);
        printSgStats(c, "accept-sg");
    }

    // Backoff completion: finish + queue next axis.
    if (r.homed) {
        printSgStats(c, "ok-sg");
        finishOk(c);
        startNext(c, bsp);
    }
}

void cancel(Controller& c, const fly_bsp::Ops& bsp) {
    c.pending_mask = 0;
    const homing_core::PhaseResult r =
        homing_core::cancelPhase(&c.phase, bsp.now_ms(bsp.ctx));
    // homing_core cannot check axis validity; restore ordering is unaffected.
    if (r.phase == homing_core::Phase::CancelWait && !validAxis(c.axis)) {
        c.phase.phase = homing_core::Phase::Idle;
        c.axis = 0xFF;
        return;
    }
    applyResult(c, bsp, r);  // applies stepper_stop; restore runs in poll
}

void abort(Controller& c) {
    c.pending_mask = 0;
    c.axis = 0xFF;
    c.phase.restore.saved = false;
    c.homed_mask = 0;
    homing_core::abortPhase(&c.phase);
}

bool busy(const Controller& c) { return homing_core::phaseBusy(c.phase.phase); }

bool faulted(const Controller& c) {
    return homing_core::phaseFaulted(c.phase.phase);
}

uint8_t homedMask(const Controller& c) { return c.homed_mask; }

void invalidate(Controller& c, uint8_t axis_mask) {
    c.homed_mask &= (uint8_t)~axis_mask;
}

State state(const Controller& c) {
    switch (homing_core::phaseReport(c.phase.phase)) {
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

uint8_t activeAxis(const Controller& c) { return c.axis; }

int32_t lastAcceptPositionSteps(const Controller& c) {
    return c.phase.accept_position;
}

int32_t homePositionSteps(const Controller& c) { return c.phase.home_steps; }

uint32_t format_state(const Controller& c, char* out, uint32_t cap) {
    const char* state_str = "idle";
    switch (state(c)) {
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
    if (validAxis(c.axis)) {
        snprintf(axisbuf, sizeof(axisbuf), "%u", (unsigned)c.axis);
    } else {
        snprintf(axisbuf, sizeof(axisbuf), "-");
    }
    fmtU(sgbuf, sizeof(sgbuf), c.sg_value, c.sg_reads > 0);
    fmtU(minbuf, sizeof(minbuf), c.sg_min, c.sg_reads > 0);
    fmtU(maxbuf, sizeof(maxbuf), c.sg_max, c.sg_reads > 0);
    if (c.reason[0] != '\0') {
        snprintf(reasonbuf, sizeof(reasonbuf), " reason=%s", c.reason);
    } else {
        reasonbuf[0] = '\0';
    }
    return (uint32_t)snprintf(out, cap,
                              "home: state=%s axis=%s ma=%u speed_hz=%u "
                              "sgthrs=%u max_steps=%ld home_steps=%ld "
                              "sg=%s sg_min=%s sg_max=%s sg_read=%u "
                              "sg_fail=%u%s\n",
                              state_str, axisbuf,
                              (unsigned)c.phase.current_ma,
                              (unsigned)c.config.speed_hz,
                              (unsigned)c.config.sgthrs,
                              (long)(c.phase.search_cap > 0
                                         ? c.phase.search_cap
                                         : c.phase.cfg.max_travel_steps),
                              (long)c.phase.home_steps, sgbuf, minbuf, maxbuf,
                              (unsigned)c.sg_reads, (unsigned)c.sg_fails,
                              reasonbuf);
}

void logClear(Controller& c) {
    c.log_total = 0;
    c.log_head = 0;
}

uint32_t logSamples(const Controller& c) { return c.log_total; }

uint32_t logKept(const Controller& c) {
    return c.log_total < c.log_capacity ? c.log_total : c.log_capacity;
}

uint32_t formatLogRow(const Controller& c, uint32_t index, char* out,
                      uint32_t cap) {
    const uint32_t kept = logKept(c);
    if (index >= kept) return 0;
    /* Oldest first: the slot before the write head, wrapping. */
    const uint32_t slot =
        (c.log_head + c.log_capacity - kept + index) % c.log_capacity;
    return homing_trace::format_row(c.log_storage[slot], out, cap);
}

}  // namespace homing