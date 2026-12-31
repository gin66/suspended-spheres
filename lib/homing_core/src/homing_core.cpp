#include "homing_core.h"

namespace homing_core {

void reset(State* state, uint32_t now_ms) {
    state->last_progress_ms = now_ms;
    state->last_traveled = 0;
}

Action evaluate(const Params& p, State* s, uint32_t now_ms,
                uint32_t elapsed_ms, int32_t traveled, bool diag,
                uint16_t current_ma, uint16_t run_ma) {
    if (traveled >= p.max_travel_steps) {
        return Action::FaultTravel;
    }
    if (elapsed_ms > p.timeout_ms) {
        return Action::FaultTimeout;
    }

    if (traveled > s->last_traveled) {
        s->last_traveled = traveled;
        s->last_progress_ms = now_ms;
    } else if ((uint32_t)(now_ms - s->last_progress_ms) >
               p.progress_timeout_ms) {
        return Action::FaultNoProgress;
    }

    // DIAG is blanked through the acceleration ramp and before the free window
    // starts. If the cap is at or below decel_zone + settle the usable window
    // is empty: a DIAG can never be accepted, so do not ignore a real stop and
    // run on to the cap. End bounded instead (reject the bad span loudly).
    const bool near_stop =
        diag && elapsed_ms >= p.accel_blank_ms &&
        traveled >= p.settle_steps;
    if (!near_stop) {
        return Action::Continue;
    }
    if (p.max_travel_steps <= p.decel_zone_steps + p.settle_steps) {
        return Action::FaultTravel;
    }
    // Inside a finite move with a real window, the deceleration tail is still
    // ignored: the cap bounds that run, and the tail dips are ramp artifacts.
    if (traveled > p.max_travel_steps - p.decel_zone_steps) {
        return Action::Continue;
    }

    // First usable DIAG edge is the stop. A search that started below the run
    // current raises the current first; the caller restarts the search.
    if (current_ma < run_ma) {
        return Action::RaiseCurrent;
    }
    return Action::Accept;
}

bool diagForEval(bool latched_after_write, bool sg_aborted) {
    return latched_after_write || sg_aborted;
}

uint8_t adaptive_sgthrs_free_mean(uint16_t free_mean) {
    /* DIAG fires at SG_RESULT <= 2*SGTHRS. Put that level at half the free
     * mean so the free dips (and the per-full-step ripple) stay clear of it. */
    if (free_mean < 4) return 0;
    uint32_t sgthrs = (free_mean + 2u) / 4u;
    if (sgthrs > 255u) sgthrs = 255u;
    return (uint8_t)sgthrs;
}

uint8_t adjust_sgthrs(uint8_t sgthrs_cur, bool sg_seen, int16_t sg_min,
                      int16_t sg_max) {
    const int32_t level_cur = 2 * (int32_t)sgthrs_cur;
    const int32_t band = sg_seen ? (int32_t)sg_max - (int32_t)sg_min : 0;
    int32_t step = band >> 3;  // band / 8
    if (step < 1) {
        step = 1;  // always make progress
    }
    // min(sg_thr - band/8, sg_min - band/8) == min(sg_thr, sg_min) - band/8:
    // drop an eighth of the band from the lower of the current level and the
    // measured minimum, so the level is always a step below whichever is lower.
    int32_t level = level_cur - step;
    if (sg_seen) {
        const int32_t min_level = (int32_t)sg_min - step;
        if (min_level < level) {
            level = min_level;
        }
    }
    if (level < 0) {
        level = 0;  // floor; the 0 clause
    }
    int32_t next = level / 2;  // back to the SGTHRS register
    if (next < 1) {
        next = 1;
    }
    return (uint8_t)next;
}

bool sg_trip(uint16_t sg, uint8_t sgthrs) {
    return (int32_t)sg <= 2 * (int32_t)sgthrs;
}

bool sg_sample_due(uint32_t now_ms, uint32_t last_sample_ms) {
    return (uint32_t)(now_ms - last_sample_ms) >= kSgSampleMs;
}

void sg_ring_reset(SgRing* ring) {
    for (uint8_t i = 0; i < kRingBuckets; ++i) {
        ring->buckets[i] = 0;
    }
    ring->sum = 0;
    ring->count = 0;
    ring->bucket_start_ms = 0;
    ring->head = 0;
    ring->completed = 0;
    ring->started = false;
}

void sg_ring_sample(SgRing* ring, uint16_t sg, uint32_t now_ms) {
    if (!ring->started) {
        ring->started = true;
        ring->bucket_start_ms = now_ms;
    }
    ring->sum += sg;
    ++ring->count;
}

uint8_t sg_ring_roll(SgRing* ring, uint32_t now_ms) {
    if (!ring->started) {
        return 0;
    }
    uint8_t closed = 0;
    while ((uint32_t)(now_ms - ring->bucket_start_ms) >= kBucketMs) {
        if (ring->count == 0) {
            // Hold the previous average; no sample means no new information.
            const uint8_t previous =
                (uint8_t)((ring->head + kRingBuckets - 1u) % kRingBuckets);
            ring->buckets[ring->head] = ring->buckets[previous];
        } else {
            ring->buckets[ring->head] =
                (uint16_t)((ring->sum + ring->count / 2u) / ring->count);
            ring->sum = 0;
            ring->count = 0;
        }
        ring->head = (uint8_t)((ring->head + 1u) % kRingBuckets);
        if (ring->completed < kRingBuckets) {
            ++ring->completed;
        }
        ring->bucket_start_ms += kBucketMs;
        ++closed;
    }
    return closed;
}

bool sg_ring_delayed(const SgRing& ring, uint16_t* sg) {
    if (ring.completed < kRingBuckets) {
        return false;
    }
    const uint8_t oldest =
        (uint8_t)((ring.head + kRingBuckets - kRingBuckets) % kRingBuckets);
    *sg = ring.buckets[oldest];
    return true;
}

SgthrsDecision sgthrs_decision(uint8_t written, uint16_t delayed_sg) {
    const uint8_t candidate = adaptive_sgthrs_free_mean(delayed_sg);
    if (candidate == 0) {
        return {SgthrsAction::Hold, 0};
    }
    int32_t delta = (int32_t)candidate - (int32_t)written;
    if (delta < 0) {
        delta = -delta;
    }
    if (delta <= kSgthrsDeadband) {
        return {SgthrsAction::Hold, candidate};
    }
    return {SgthrsAction::Write, candidate};
}

bool write_sgthrs(const fly_bsp::Ops& ops, uint8_t axis, uint16_t delayed_sg,
                  uint8_t* written) {
    if (written == nullptr) {
        return false;
    }
    const SgthrsDecision decision = sgthrs_decision(*written, delayed_sg);
    if (decision.action != SgthrsAction::Write) {
        return false;
    }
    if (!ops.set_stall_guard(ops.ctx, axis, decision.candidate)) {
        return false;
    }
    *written = decision.candidate;
    // Do NOT clear DIAG here. The BSP is a rising-edge latch with no pin
    // level, so a cleared stop edge is gone for good if StallGuard holds the
    // output high. The poll takes (and evaluates) the latch after this write;
    // a pre- or mid-write edge must reach evaluate, not be discarded.
    return true;
}

bool sg_write_allowed(const SgWriteGate& gate, uint32_t now_ms) {
    return (int32_t)(now_ms - gate.next_try_ms) >= 0;
}

void sg_write_record(SgWriteGate* gate, bool ok, uint32_t now_ms) {
    (void)ok;
    if (gate == nullptr) {
        return;
    }
    gate->next_try_ms = now_ms + kSgthrsRetryMs;
}

int32_t travelAt(uint32_t elapsed_ms, uint32_t speed_hz, uint32_t accel_hz2,
                 int32_t cap) {
    if (cap <= 0 || speed_hz == 0 || accel_hz2 == 0) {
        return 0;
    }
    const uint32_t t_acc_ms =
        (uint32_t)((uint64_t)speed_hz * 1000u / accel_hz2);
    int32_t d;
    if (elapsed_ms < t_acc_ms) {
        d = (int32_t)((uint64_t)accel_hz2 * elapsed_ms * elapsed_ms /
                      2000000u);
    } else {
        const int32_t d_acc =
            (int32_t)((uint64_t)accel_hz2 * t_acc_ms * t_acc_ms / 2000000u);
        d = d_acc + (int32_t)((uint64_t)speed_hz *
                              (elapsed_ms - t_acc_ms) / 1000u);
    }
    if (d > cap) {
        d = cap;
    }
    return d;
}

bool bandOpen(uint32_t elapsed_ms, int32_t traveled, uint32_t speed_hz,
              uint32_t accel_hz2, int32_t cap) {
    if (speed_hz == 0 || accel_hz2 == 0 || cap <= traveled) return false;
    const uint32_t accel_blank_ms =
        (uint32_t)((uint64_t)speed_hz * 1000u / accel_hz2) + 20u;
    const int32_t decel_zone =
        (int32_t)((uint64_t)speed_hz * speed_hz / (2ull * accel_hz2)) + 1000;
    return elapsed_ms >= accel_blank_ms &&
           traveled <= cap - decel_zone;
}

int32_t steps_for_mm(int32_t mm, int32_t steps_per_mm_q16) {
    return (int32_t)(((int64_t)mm * steps_per_mm_q16 + 32768) >> 16);
}

int32_t derive_pre_down_steps(int32_t configured_steps, int32_t q16) {
    if (configured_steps >= 0) {
        return configured_steps;
    }
    return steps_for_mm(kPreDownMm, q16);
}

int32_t derive_backoff_steps(int32_t configured_steps, int32_t q16) {
    if (configured_steps > 0) {
        return configured_steps;
    }
    return steps_for_mm(kBackoffMm, q16);
}

int32_t derive_settle_steps(int32_t configured_steps, int32_t q16) {
    if (configured_steps >= 0) {
        return configured_steps;
    }
    return steps_for_mm(kSettleMm, q16);
}

int32_t derive_crawl_steps(int32_t configured, int32_t q16) {
    if (configured >= 0 || q16 <= 0) return configured;
    const int32_t steps = steps_for_mm(kCrawlMm, q16);
    return steps > 0 ? steps : configured;
}

int32_t settle_blank_steps(uint32_t speed_hz) {
    return (int32_t)((uint64_t)speed_hz * kSettleBlankMs / 1000u);
}

int32_t derive_max_travel_steps(int32_t configured_steps, int32_t q16) {
    if (configured_steps > 0) {
        return configured_steps;
    }
    if (q16 <= 0) {
        return 0;
    }
    /* 2 × L millimetres of thread for a one-way stroke L. */
    const int64_t steps =
        ((int64_t)(2 * kCeilingStrokeMm) * q16 + 32768) >> 16;
    if (steps <= 0) {
        return 0;
    }
    if (steps > 2000000000ll) {
        return 2000000000;
    }
    return (int32_t)steps;
}

int32_t derive_measure_steps(int32_t pre_down_steps, int32_t q16) {
    if (pre_down_steps <= 0 || q16 <= 0) {
        return 0;
    }
    int32_t margin = steps_for_mm(kMeasureMarginMm, q16);
    if (margin < 1) {
        margin = 1;
    }
    const int32_t measure = pre_down_steps - margin;
    return measure > 0 ? measure : 0;
}

bool set_span_turns(SpanStore* store, uint8_t axis, uint16_t turns) {
    if (store == nullptr || axis >= kMaxAxes) {
        return false;
    }
    store->turns[axis] = turns;
    return true;
}

uint16_t span_turns(const SpanStore* store, uint8_t axis) {
    if (store == nullptr || axis >= kMaxAxes) {
        return 0;
    }
    return store->turns[axis];
}

// ---------------------------------------------------------------------------
// Phase sequencing (pure).

Params makeParams(const PhaseState& st) {
    Params p;
    p.max_travel_steps = st.search_cap;
    p.timeout_ms = st.search_timeout_ms;
    // The bounded measurement run must arm DIAG as soon as the acceleration
    // ramp is blanked; it does not use the search's settle distance. The
    // confirming Search (confirm_steps > 0) does the same: its threshold was
    // already calibrated by the Measure and its prefix is known free, so the
    // legacy settle distance would hide the false trips it exists to catch.
    p.settle_steps = (st.phase == Phase::Measure || st.confirm_steps > 0)
                         ? 0
                         : st.cfg.settle_steps;
    p.progress_timeout_ms = 2000;
    // Blank DIAG through the acceleration ramp; the ramp edge is where the
    // per-step SG can dip below the free band.
    p.accel_blank_ms =
        (uint32_t)((uint64_t)st.cfg.speed_hz * 1000u / st.cfg.accel_hz2) + 20u;
    // Ignore DIAG in the finite move's deceleration tail. This applies to the
    // bounded Measure too: its decel ramp dip is an artifact of stopping the
    // move, not a free-band dip, so it must not be read as a false trip.
    const int32_t decel_steps =
        (int32_t)((uint64_t)st.cfg.speed_hz * st.cfg.speed_hz /
                  (2ull * st.cfg.accel_hz2));
    p.decel_zone_steps = decel_steps + 1000;
    return p;
}

PhaseResult raiseFault(PhaseState* st, FaultReason reason, uint32_t now_ms);
PhaseResult startMeasure(PhaseState* st, uint32_t now_ms,
                         const fly_bsp::Ops* ops, uint8_t axis);
PhaseResult startAdjust(PhaseState* st, uint32_t now_ms, bool to_search);
PhaseResult startRetract(PhaseState* st, uint32_t now_ms);

bool setStallGuardRetry(const fly_bsp::Ops& ops, uint8_t axis, uint8_t sgthrs) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (ops.set_stall_guard(ops.ctx, axis, sgthrs)) return true;
    }
    return false;
}

bool setTcoolthrsRetry(const fly_bsp::Ops& ops, uint8_t axis, uint32_t value) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (ops.set_tcoolthrs(ops.ctx, axis, value)) return true;
    }
    return false;
}

bool setCurrentsRetry(const fly_bsp::Ops& ops, uint8_t axis, uint16_t run_ma,
                      uint16_t hold_ma) {
    for (uint8_t i = 0; i < 10; ++i) {
        if (ops.set_currents(ops.ctx, axis, run_ma, hold_ma)) return true;
    }
    return false;
}

bool setSpreadCycleRetry(const fly_bsp::Ops& ops, uint8_t axis, bool enable) {
    for (uint8_t i = 0; i < 3; ++i) {
        if (ops.set_spread_cycle(ops.ctx, axis, enable)) return true;
    }
    return false;
}

void fill_restore_state(uint16_t run_ma, uint16_t hold_ma, uint8_t sgthrs,
                        uint32_t tcoolthrs, RestoreState* out) {
    if (out == nullptr) return;
    out->saved = true;
    out->run_ma = run_ma;
    out->hold_ma = hold_ma;
    out->sgthrs = sgthrs;
    out->tcoolthrs = tcoolthrs;
}

bool restoreNormal(const fly_bsp::Ops& ops, uint8_t axis, RestoreState* st) {
    if (!st->saved) {
        return false;  // nothing saved -> no BSP call
    }
    bool ok = setCurrentsRetry(ops, axis, st->run_ma, st->hold_ma);
    // all four run even if one fails; order is fixed
    ok &= setStallGuardRetry(ops, axis, st->sgthrs);
    ok &= setTcoolthrsRetry(ops, axis, st->tcoolthrs);
    // Motion runs in SpreadCycle; homing is the only StealthChop user.
    ok &= setSpreadCycleRetry(ops, axis, true);
    if (ok) {
        st->saved = false;
    }
    return ok;
}

/* Search direction in the one coordinate system. Position increases
 * downward: a search toward the lower stop is positive, a search toward
 * the top is negative. Wiring is the DIR pin, not a sign in this number. */
static int32_t dirOf(const PhaseConfig& cfg) {
    return cfg.search_down ? +1 : -1;
}

PhaseResult startSearch(PhaseState* st, uint32_t now_ms,
                        const fly_bsp::Ops* ops, uint8_t axis) {
    const PhaseConfig& cfg = st->cfg;
    st->search_cap = cfg.max_travel_steps;
    st->search_timeout_ms = cfg.timeout_ms;
    if (cfg.use_span_cap && cfg.span_turns > 0) {
        /* The doubled drive needs up to N rotations from any start; one turn
         * of margin, then derive the timeout from the search speed. */
        const int64_t steps =
            (int64_t)(cfg.span_turns + 1u) * (int64_t)200 * cfg.microsteps;
        if (steps > 0 && steps <= INT32_MAX) {
            st->search_cap = (int32_t)steps;
            st->search_timeout_ms =
                (uint32_t)((steps * 1000) / cfg.speed_hz) + 10000u;
        }
    }
    // A clean Measure calibrated the level over the first measure_steps. The
    // Search always runs from the backed-down Measure start, so its prefix is
    // the free region the Measure just traversed: a DIAG there is a false
    // trip, not the endstop. The cap is NOT reduced -- the Search re-traverses
    // that region and then continues to the stop from the same position the
    // Measure started at.
    st->confirm_steps = st->measure_done ? cfg.measure_steps : 0;
    const uint8_t sgthrs =
        st->sgthrs_cur != 0 ? (uint8_t)st->sgthrs_cur : cfg.sgthrs;
    // Ordered TMC setup. StealthChop is required for StallGuard. A failed
    // step faults and does not call the later operations.
    if (ops != nullptr) {
        if (!setSpreadCycleRetry(*ops, axis, false)) {
            return raiseFault(st, FaultReason::Mode, now_ms);
        }
        if (!setCurrentsRetry(*ops, axis, st->current_ma, st->current_ma)) {
            return raiseFault(st, FaultReason::Current, now_ms);
        }
        if (!setStallGuardRetry(*ops, axis, sgthrs)) {
            return raiseFault(st, FaultReason::StallGuardThreshold, now_ms);
        }
        if (!setTcoolthrsRetry(*ops, axis, kTcoolthrsOpen)) {
            return raiseFault(st, FaultReason::Tcoolthrs, now_ms);
        }
    }

    st->start_ms = now_ms;
    st->stop_timed = false;
    st->accept_position = 0;
    st->window_cleared = false;
    reset(&st->core, now_ms);
    st->phase = Phase::Search;

    PhaseResult r;
    r.phase = Phase::Search;
    r.fx.start = true;
    // A finite move, not a continuous run: the PIO stops at the travel cap
    // even if the CPU wedges. Detection normally stops it much earlier.
    r.fx.start_steps = dirOf(cfg) * st->search_cap;
    r.fx.start_fault = FaultReason::SearchStart;
    r.reset_ring = true;
    return r;
}

// Bounded measurement run in the precaution (pre-down) region. It is the search move
// at the current SGTHRS, capped at measure_steps, so a DIAG edge here is a
// false trip (the band reaches the level) and is handled by startAdjust.
PhaseResult startMeasure(PhaseState* st, uint32_t now_ms,
                         const fly_bsp::Ops* ops, uint8_t axis) {
    const PhaseConfig& cfg = st->cfg;
    if (st->sgthrs_cur == 0) {
        st->sgthrs_cur = cfg.sgthrs;
    }
    if (ops != nullptr) {
        if (!setSpreadCycleRetry(*ops, axis, false)) {
            return raiseFault(st, FaultReason::Mode, now_ms);
        }
        if (!setCurrentsRetry(*ops, axis, st->current_ma, st->current_ma)) {
            return raiseFault(st, FaultReason::Current, now_ms);
        }
        if (!setStallGuardRetry(*ops, axis, (uint8_t)st->sgthrs_cur)) {
            return raiseFault(st, FaultReason::StallGuardThreshold, now_ms);
        }
        if (!setTcoolthrsRetry(*ops, axis, kTcoolthrsOpen)) {
            return raiseFault(st, FaultReason::Tcoolthrs, now_ms);
        }
    }
    st->search_cap = cfg.measure_steps;
    st->search_timeout_ms = cfg.timeout_ms;
    st->start_ms = now_ms;
    st->stop_timed = false;
    st->accept_position = 0;
    // The measurement run itself has no known-free prefix: it is the proof.
    st->confirm_steps = 0;
    st->window_cleared = false;
    // The band accumulates across measurement runs (only grows); it is reset
    // once in startPhase, not here.
    reset(&st->core, now_ms);
    st->phase = Phase::Measure;

    PhaseResult r;
    r.phase = Phase::Measure;
    r.fx.start = true;
    r.fx.start_steps = dirOf(cfg) * st->search_cap;
    r.fx.start_fault = FaultReason::MeasureStart;
    r.reset_ring = true;
    return r;
}

// A false trip inside the measurement run or in the confirming Search: back
// down to the loop start and lower the trip level by adjust_pct % of the
// measured free-band width (the DIAG comparator doubles SGTHRS, so halve the
// trip delta). `to_search` restarts the endstop Search from the backed-down
// position; otherwise the Measure runs again to re-calibrate.
PhaseResult startAdjust(PhaseState* st, uint32_t now_ms, bool to_search) {
    const PhaseConfig& cfg = st->cfg;
    if (st->adjust_count >= cfg.max_adjust) {
        return raiseFault(st, FaultReason::AdjustLimit, now_ms);
    }
    ++st->adjust_count;
    // Min-based, not average; the band accumulates across measurement runs.
    st->sgthrs_cur = adjust_sgthrs((uint8_t)st->sgthrs_cur, st->sg_seen,
                                   st->sg_min, st->sg_max);
    st->adjust_to_search = to_search;

    st->phase = Phase::Adjust;
    PhaseResult r;
    r.phase = Phase::Adjust;
    r.fx.stop = StepStop::Abort;
    r.fx.start = true;
    r.fx.start_steps = -dirOf(cfg) * st->measure_travel;
    r.fx.start_fault = FaultReason::AdjustBackoff;
    return r;
}

// A clean Measure stopped at the top of the precaution pre-down region. Back down to
// the Measure start before searching: the endstop Search then has the whole
// measured region below it for its acceleration ramp (a start at the top must
// not accelerate into the stop) and for confirming the calibrated level.
PhaseResult startRetract(PhaseState* st, uint32_t now_ms) {
    (void)now_ms;
    st->phase = Phase::Retract;
    PhaseResult r;
    r.phase = Phase::Retract;
    r.fx.start = true;
    r.fx.start_steps = -dirOf(st->cfg) * st->cfg.measure_steps;
    r.fx.start_fault = FaultReason::RetractStart;
    return r;
}

PhaseResult startPhase(PhaseState* st, const PhaseConfig& cfg, uint32_t now_ms,
                       uint16_t current_ma, const fly_bsp::Ops* ops,
                       uint8_t axis) {
    st->cfg = cfg;
    st->current_ma = current_ma;
    st->home_steps = 0;
    st->stop_timed = false;
    st->restore_pending = false;
    st->sgthrs_cur = 0;
    st->adjust_count = 0;
    st->sg_seen = false;
    st->sg_min = 0;
    st->sg_max = 0;
    st->measure_travel = 0;
    st->measure_done = false;
    st->adjust_to_search = false;
    st->confirm_steps = 0;
    st->window_cleared = false;

    PhaseResult r;
    if (cfg.pre_down_steps > 0) {
        st->phase = Phase::PreDown;
        r.phase = Phase::PreDown;
        r.fx.start = true;
        r.fx.start_steps =
            (cfg.pre_down_along_search ? dirOf(cfg) : -dirOf(cfg)) *
            cfg.pre_down_steps;
        r.fx.start_fault = FaultReason::PreDownStart;
        return r;
    }
    if (cfg.measure_steps > 0) {
        return startMeasure(st, now_ms, ops, axis);
    }
    PhaseResult s = startSearch(st, now_ms, ops, axis);
    if (s.faulted) {
        return s;
    }
    r.phase = s.phase;
    r.fx.stop = s.fx.stop;
    r.fx.start = s.fx.start;
    r.fx.start_steps = s.fx.start_steps;
    r.fx.start_fault = s.fx.start_fault;
    r.reset_ring = s.reset_ring;
    return r;
}

PhaseResult raiseFault(PhaseState* st, FaultReason reason, uint32_t now_ms) {
    PhaseResult r;
    r.fault = reason;
    r.faulted = true;
    st->restore_pending = false;
    st->restore_start_ms = now_ms;
    // The mode write is only legal with the axis stopped.
    r.fx.stop = StepStop::Stop;
    st->phase = Phase::FaultWait;
    r.phase = Phase::FaultWait;
    return r;
}

namespace {

uint32_t elapsedSince(uint32_t now_ms, uint32_t start_ms) {
    return (now_ms >= start_ms) ? (uint32_t)(now_ms - start_ms) : 0;
}

PhaseResult pollSearch(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Search;
    const PhaseConfig& cfg = st->cfg;
    const uint32_t elapsed_ms = elapsedSince(in.now_ms, st->start_ms);
    const int32_t traveled =
        travelAt(elapsed_ms, cfg.speed_hz, cfg.accel_hz2, st->search_cap);

    const Params p = makeParams(*st);

    // A latched edge and a held level inside the usable window are the same
    // stop. The level is needed because a stop that keeps DIAG high after the
    // window-open clear raises no new edge: without it the search runs on.
    // The level is gated exactly like the edge (ramp blank + settle), and the
    // decel tail stays the edge's job in evaluate below.
    const bool level_stop = in.diag_level &&
                            elapsed_ms >= p.accel_blank_ms &&
                            traveled >= p.settle_steps;
    const bool diag = in.diag || level_stop;

    // The prefix the last clean Measure traversed is known free. The Search
    // re-traverses it from the backed-down position, so a DIAG there means the
    // calibrated level is still too high: lower it, back down to the same
    // start and run the Search again. This is the verification of the Measure
    // against the real search, instead of trusting the first result. The same
    // accel/decel blanking as `evaluate` applies: the ramp and the slow-speed
    // end of the finite move can pulse DIAG on their own (measured: SG drops
    // to 0..8 there) and must never be read as a false trip.
    const bool in_decel_tail =
        traveled > st->search_cap - p.decel_zone_steps;
    if (st->confirm_steps > 0 && diag && !in_decel_tail &&
        elapsed_ms >= p.accel_blank_ms && traveled < st->confirm_steps) {
        st->measure_travel = traveled;
        return startAdjust(st, in.now_ms, /*to_search=*/true);
    }

    const Action action =
        evaluate(p, &st->core, in.now_ms, elapsed_ms, traveled, diag,
                 st->current_ma, cfg.run_ma);
    if (action == Action::Accept) {
        r.accepted = true;
        // Read the commanded position before the zero. The next stop is
        // one full excursion from the zeroed first stop.
        r.accept_position = in.stepper_position;
        st->accept_position = in.stepper_position;
        // Consume the accepted edge here: the runtime guard must not see the
        // same edge twice. The stop and the rebase follow in applyEffects.
        r.fx.diag_take = true;
        r.fx.stop = StepStop::Abort;
        r.fx.set_position = true;
        r.fx.position = 0;
        st->phase = Phase::StopWait;
        r.phase = Phase::StopWait;
    } else if (action == Action::RaiseCurrent) {
        r.fx.stop = StepStop::Stop;
        st->phase = Phase::RaiseWait;
        r.phase = Phase::RaiseWait;
    } else if (action == Action::FaultTravel) {
        return raiseFault(st, FaultReason::TravelLimit, in.now_ms);
    } else if (action == Action::FaultTimeout) {
        return raiseFault(st, FaultReason::Timeout, in.now_ms);
    } else if (action == Action::FaultNoProgress) {
        return raiseFault(st, FaultReason::NoProgress, in.now_ms);
    }
    return r;
}

PhaseResult pollMeasure(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Measure;
    const PhaseConfig& cfg = st->cfg;
    const Params p = makeParams(*st);
    const uint32_t elapsed_ms = elapsedSince(in.now_ms, st->start_ms);
    const int32_t traveled =
        travelAt(elapsed_ms, cfg.speed_hz, cfg.accel_hz2, st->search_cap);

    // A held level is a false trip in the bounded Measure exactly like an
    // edge (see pollSearch); the same ramp/settle gate applies.
    const bool level_stop = in.diag_level &&
                            elapsed_ms >= p.accel_blank_ms &&
                            traveled >= p.settle_steps;
    const bool diag = in.diag || level_stop;

    // Free-band width for the adjust step: only the armed constant-speed
    // window. The acceleration ramp, the deceleration tail and the slow-speed
    // ends can pulse DIAG and drop SG on their own, so they are blanked for the
    // trip and must not feed the band either. The sg==0 read during the blank
    // is excluded as well.
    const bool band_open = bandOpen(elapsed_ms, traveled, cfg.speed_hz,
                                    cfg.accel_hz2, st->search_cap);
    if (band_open && in.sg_valid && in.sg != 0) {
        if (!st->sg_seen) {
            st->sg_min = (int16_t)in.sg;
            st->sg_max = (int16_t)in.sg;
            st->sg_seen = true;
        } else if ((int16_t)in.sg < st->sg_min) {
            st->sg_min = (int16_t)in.sg;
        } else if ((int16_t)in.sg > st->sg_max) {
            st->sg_max = (int16_t)in.sg;
        }
    }

    const Action action =
        evaluate(p, &st->core, in.now_ms, elapsed_ms, traveled, diag,
                 st->current_ma, cfg.run_ma);

    if (action == Action::Accept || action == Action::RaiseCurrent) {
        // A usable edge in the bounded precaution run is a false trip: adjust.
        st->measure_travel = traveled;
        return startAdjust(st, in.now_ms, /*to_search=*/false);
    }
    // The finite move bounds the run, so FaultTravel is the intended end, not a
    // fault; timeout/no-progress cannot occur inside this short bounded move.
    if (in.stepper_stopped) {
        st->measure_done = true;
        return startRetract(st, in.now_ms);
    }
    return r;
}

PhaseResult pollAdjust(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Adjust;
    if (!in.stepper_stopped) {
        return r;
    }
    if (st->adjust_to_search) {
        return startSearch(st, in.now_ms, in.ops, in.axis);
    }
    return startMeasure(st, in.now_ms, in.ops, in.axis);
}

PhaseResult pollRetract(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Retract;
    if (!in.stepper_stopped) {
        return r;
    }
    return startSearch(st, in.now_ms, in.ops, in.axis);
}

PhaseResult pollRaiseWait(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::RaiseWait;
    if (!in.stepper_stopped) {
        return r;
    }
    const PhaseConfig& cfg = st->cfg;
    uint32_t next = (uint32_t)st->current_ma + cfg.step_ma;
    if (next > cfg.run_ma) {
        next = cfg.run_ma;
    }

    // Remaining travel for the restarted search.
    const uint32_t elapsed_ms = elapsedSince(in.now_ms, st->start_ms);
    const int32_t traveled =
        travelAt(elapsed_ms, cfg.speed_hz, cfg.accel_hz2, st->search_cap);
    st->search_cap -= traveled;
    if (st->search_cap <= 0) {
        return raiseFault(st, FaultReason::TravelLimit, in.now_ms);
    }

    st->current_ma = (uint16_t)next;
    r.fx.raise_current = true;
    r.fx.current_ma = (uint16_t)next;
    r.fx.diag_clear = true;
    r.reset_ring = true;

    // One more search on the remaining cap.
    st->start_ms = in.now_ms;
    st->stop_timed = false;
    st->accept_position = 0;
    reset(&st->core, in.now_ms);
    st->phase = Phase::Search;
    r.phase = Phase::Search;
    r.fx.start = true;
    r.fx.start_steps = dirOf(cfg) * st->search_cap;
    r.fx.start_fault = FaultReason::SearchRestart;
    return r;
}

PhaseResult pollStopWait(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::StopWait;
    if (!in.stepper_stopped) {
        return r;
    }
    // The accept effect rebase zeroed position 0 (the accepted stop).
    st->home_steps = 0;
    if (!st->stop_timed) {
        st->stop_timed = true;
        st->stop_ms = in.now_ms;
    }
    if (st->cfg.settle_ms > 0 &&
        (uint32_t)(in.now_ms - st->stop_ms) < st->cfg.settle_ms) {
        return r;
    }
    st->restore_pending = true;
    r.restore_normal = true;
    return r;
}

// Slow back-down after a stop: first `crawl_steps` at the crawl rate
// (one step per cfg.crawl_ms / steps), then `backoff_steps - crawl_steps`
// at normal speed. The move uses the ramp generator via fx.reconfig_*:
// stepper_configure(crawl_speed, crawl_accel) before the finite start.
static uint32_t crawlSpeedHz(const PhaseConfig& cfg, int32_t steps) {
    if (cfg.crawl_ms == 0 || steps <= 0)
        return cfg.speed_hz;
    uint32_t hz = (uint32_t)(((int64_t)steps * 1000) / cfg.crawl_ms);
    return hz == 0 ? 1 : hz;
}

PhaseResult pollCrawl(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Crawl;
    if (!in.stepper_stopped)
        return r;  // still crawling
    const int32_t remainder =
        st->cfg.backoff_steps - st->cfg.crawl_steps;
    if (remainder <= 0) {
        // Crawl covered the whole backoff.
        st->home_steps = -dirOf(st->cfg) * st->cfg.backoff_steps;
        st->phase = Phase::Idle;
        r.phase = Phase::Idle;
        r.homed = true;
        r.home_steps = st->home_steps;
        return r;
    }
    // Remainder at normal speed, ramped via stepper_configure.
    st->phase = Phase::Backoff;
    r.phase = Phase::Backoff;
    st->home_steps = -dirOf(st->cfg) * (int32_t)st->cfg.crawl_steps;
    r.fx.start = true;
    r.fx.reconfig_speed_hz = st->cfg.speed_hz;
    r.fx.reconfig_accel_hz2 = st->cfg.accel_hz2;
    r.fx.start_steps =
        -dirOf(st->cfg) * (int32_t)(remainder);
    r.fx.start_fault = FaultReason::BackoffStart;
    return r;
}

PhaseResult pollBackoff(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::Backoff;
    if (!in.stepper_stopped) {
        return r;
    }
    st->home_steps = -dirOf(st->cfg) * st->cfg.backoff_steps;
    st->phase = Phase::Idle;
    r.phase = Phase::Idle;
    r.homed = true;
    r.home_steps = st->home_steps;
    return r;
}

PhaseResult pollFaultWait(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::FaultWait;
    if (!in.stepper_stopped) {
        return r;
    }
    st->restore_pending = true;
    r.restore_normal = true;
    return r;
}

PhaseResult pollCancelWait(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = Phase::CancelWait;
    if (!in.stepper_stopped) {
        return r;
    }
    st->restore_pending = true;
    r.restore_normal = true;
    return r;
}

}  // namespace

PhaseResult stepPhase(PhaseState* st, const PhaseInput& in) {
    PhaseResult r;
    r.phase = st->phase;
    if (st->restore_pending) {
        return r;  // wiring must apply restore, then call restoreApplied()
    }

    const Phase before = st->phase;

    // One-shot DIAG latch clear when the detection window opens (accel ramp
    // blanked and the settle distance travelled). The latch is cleared here,
    // in the phase step that decides the window, so any edge latched before
    // it -- the ramp spike or an early sg=0 glitch -- is discarded and cannot
    // reach evaluate. An edge after the clear stays pending. The latch is
    // read right after the clear, so a fresh edge stays visible.
    PhaseInput inp = in;
    if ((before == Phase::Search || before == Phase::Measure) &&
        !st->window_cleared) {
        const uint32_t elapsed_ms = elapsedSince(in.now_ms, st->start_ms);
        const int32_t traveled =
            travelAt(elapsed_ms, st->cfg.speed_hz, st->cfg.accel_hz2,
                     st->search_cap);
        const uint32_t accel_blank_ms =
            (uint32_t)((uint64_t)st->cfg.speed_hz * 1000u /
                       st->cfg.accel_hz2) +
            20u;
        const int32_t settle_steps =
            (before == Phase::Measure || st->confirm_steps > 0)
                ? 0
                : st->cfg.settle_steps;
        if (elapsed_ms >= accel_blank_ms && traveled >= settle_steps) {
            st->window_cleared = true;
            if (in.ops != nullptr && in.ops->diag_clear != nullptr) {
                // Discard the pre-window edge NOW (before evaluate) so a
                // ramp/early edge can never carry into an accept. An edge
                // arriving in the same poll as the opening window stays
                // pending (the fresh read after the clear sees it).
                in.ops->diag_clear(in.ops->ctx, in.axis);
                if (in.ops->diag_pending != nullptr) {
                    inp.diag = in.ops->diag_pending(in.ops->ctx, in.axis);
                }
            }
        }
    }

    switch (st->phase) {
        case Phase::PreDown:
            if (in.stepper_stopped) {
                if (st->cfg.measure_steps > 0) {
                    return startMeasure(st, in.now_ms, in.ops, in.axis);
                }
                return startSearch(st, in.now_ms, in.ops, in.axis);
            }
            break;
        case Phase::Measure:
            r = pollMeasure(st, inp);
            break;
        case Phase::Adjust:
            r = pollAdjust(st, inp);
            break;
        case Phase::Retract:
            r = pollRetract(st, inp);
            break;
        case Phase::Search:
            r = pollSearch(st, inp);
            break;
        case Phase::RaiseWait:
            r = pollRaiseWait(st, inp);
            break;
        case Phase::StopWait:
            r = pollStopWait(st, inp);
            break;
        case Phase::Crawl:
            r = pollCrawl(st, inp);
            break;
        case Phase::Backoff:
            r = pollBackoff(st, inp);
            break;
        case Phase::FaultWait:
            r = pollFaultWait(st, inp);
            break;
        case Phase::CancelWait:
            r = pollCancelWait(st, inp);
            break;
        case Phase::Idle:
        case Phase::Fault:
            break;
    }

    return r;
}

PhaseResult restoreApplied(PhaseState* st, bool restored_ok, uint32_t now_ms) {
    PhaseResult r;
    st->restore_pending = false;

    switch (st->phase) {
        case Phase::StopWait:
            if (!restored_ok) {
                return raiseFault(st, FaultReason::RestoreAfterHome, now_ms);
            }
            if (st->cfg.crawl_steps > 0 &&
                st->cfg.backoff_steps - st->cfg.crawl_steps >= 1) {
                // Slow back-down first: crawl `crawl_steps` in cfg.crawl_ms,
                // ramped via stepper_configure. Remainder follows at normal speed.
                const uint32_t hz = crawlSpeedHz(st->cfg, st->cfg.crawl_steps);
                // Backoff runs only after restore succeeds.
                st->phase = Phase::Crawl;
                r.phase = Phase::Crawl;


                r.fx.start = true;
                // Accel == cruise speed gives a ~1 s ramp; the finite move
                // itself bounds duration to crawl_ms at cruise.
                r.fx.reconfig_speed_hz = hz;
                // accel == cruise speed: ~1 s ramp into the crawl.
                r.fx.reconfig_accel_hz2 = hz;
                r.fx.start_steps = -dirOf(st->cfg) * st->cfg.crawl_steps;
                r.fx.start_fault = FaultReason::CrawlStart;
            } else {
                // No crawl configured: single normal-speed backoff.
                st->phase = Phase::Backoff;
                r.phase = Phase::Backoff;
                r.reconfigure = true; // stepper_configure(speed_hz, accel)
                r.fx.start = true;
                r.fx.start_steps =
                    -dirOf(st->cfg) * st->cfg.backoff_steps;
                r.fx.start_fault = FaultReason::BackoffStart;
            }
            break;
        case Phase::FaultWait:
            r.phase = Phase::FaultWait;
            if (restored_ok) {
                st->phase = Phase::Fault;
                r.phase = Phase::Fault;
                r.faulted = true;
            } else if ((int32_t)(now_ms - st->restore_start_ms) >
                       (int32_t)kRestoreGiveUpMs) {
                // The TMC UART is not answering. Leave the outputs enabled,
                // report a fault, do not spin here forever.
                st->phase = Phase::Fault;
                r.phase = Phase::Fault;
                r.faulted = true;
                r.fault = FaultReason::RestoreFailed;
            }
            break;
        case Phase::CancelWait:
            r.phase = Phase::CancelWait;
            if (restored_ok) {
                st->phase = Phase::Idle;
                r.phase = Phase::Idle;
                r.cancelled = true;
            } else if ((int32_t)(now_ms - st->restore_start_ms) >
                       (int32_t)kRestoreGiveUpMs) {
                st->phase = Phase::Fault;
                r.phase = Phase::Fault;
                r.faulted = true;
                r.fault = FaultReason::CancelRestoreFailed;
            }
            break;
        default:
            r.phase = st->phase;
            break;
    }
    return r;
}

PhaseResult cancelPhase(PhaseState* st, uint32_t now_ms) {
    PhaseResult r;
    r.phase = st->phase;
    st->restore_pending = false;
    if (st->phase == Phase::Idle) {
        return r;
    }
    if (st->phase == Phase::Fault) {
        st->phase = Phase::Idle;
        r.phase = Phase::Idle;
        return r;
    }
    r.fx.stop = StepStop::Stop;
    st->restore_start_ms = now_ms;
    st->phase = Phase::CancelWait;
    r.phase = Phase::CancelWait;
    return r;
}

void abortPhase(PhaseState* st) {
    *st = PhaseState{};
    st->phase = Phase::Idle;
}

bool phaseBusy(Phase phase) {
    return phase == Phase::PreDown || phase == Phase::Measure ||
           phase == Phase::Adjust || phase == Phase::Retract ||
           phase == Phase::Search || phase == Phase::RaiseWait ||
           phase == Phase::StopWait || phase == Phase::Crawl ||
           phase == Phase::Backoff ||
           phase == Phase::FaultWait || phase == Phase::CancelWait;
}

bool phaseFaulted(Phase phase) { return phase == Phase::Fault; }

PhaseReport phaseReport(Phase phase) {
    switch (phase) {
        case Phase::Crawl:
            return PhaseReport::Backoff;
        case Phase::Backoff:
            return PhaseReport::Backoff;
        case Phase::Fault:
        case Phase::FaultWait:
            return PhaseReport::Fault;
        case Phase::Idle:
        case Phase::CancelWait:
            return PhaseReport::Idle;
        default:
            return PhaseReport::Search;
    }
}

const char* faultReasonString(FaultReason reason) {
    switch (reason) {
        case FaultReason::None: return "";
        case FaultReason::SearchStart: return "search start";
        case FaultReason::PreDownStart: return "pre-down start";
        case FaultReason::TravelLimit: return "travel limit before stop";
        case FaultReason::Timeout: return "timeout";
        case FaultReason::NoProgress: return "no travel progress";
        case FaultReason::CurrentRaise: return "current raise";
        case FaultReason::SearchRestart: return "search restart";
        case FaultReason::MeasureStart: return "measure start";
        case FaultReason::AdjustBackoff: return "adjust backdown";
        case FaultReason::AdjustLimit: return "adjust limit (still tripping)";
        case FaultReason::RetractStart: return "retract start";
        case FaultReason::BackoffStart: return "backoff";
        case FaultReason::CrawlStart: return "crawl backdown";
        case FaultReason::RestoreAfterHome: return "restore after home";
        case FaultReason::RestoreFailed:
            return "TMC restore failed; reinit required";
        case FaultReason::CancelRestoreFailed:
            return "cancel restore failed; reinit required";
        case FaultReason::DriverFault: return "driver fault";
        case FaultReason::Mode: return "mode";
        case FaultReason::Current: return "current";
        case FaultReason::StallGuardThreshold: return "sgthrs";
        case FaultReason::Tcoolthrs: return "tcoolthrs";
    }
    return "";
}

// The one place that turns a result into BSP calls. The order is the policy;
// the driver file only performs the calls named here (doc/todo/hostgate-12).
FaultReason applyEffects(const fly_bsp::Ops& ops, uint8_t axis,
                         const PhaseResult& result) {
    const PhaseEffects& fx = result.fx;
    if (fx.diag_take && ops.diag_take != nullptr) {
        ops.diag_take(ops.ctx, axis);
    }
    if (fx.stop == StepStop::Abort) {
        if (ops.stepper_stop_now != nullptr) {
            ops.stepper_stop_now(ops.ctx, axis);
        }
    } else if (fx.stop == StepStop::Stop) {
        if (ops.stepper_stop != nullptr) {
            ops.stepper_stop(ops.ctx, axis);
        }
    }
    if (fx.set_position && ops.stepper_set_position != nullptr) {
        ops.stepper_set_position(ops.ctx, axis, fx.position);
    }
    // Stop-now drains the command queue; re-arm it before the next start
    // (the backoff after a home, the backdown after an adjust). This is the
    // accept order hostgate-06 asserts: stop-now, position 0, resume, start.
    if (fx.stop == StepStop::Abort && ops.stepper_resume_commands != nullptr) {
        ops.stepper_resume_commands(ops.ctx, axis);
    }
    if (fx.enable && ops.stepper_enable != nullptr) {
        // Enabling is a precaution interlock, not a blind driver call: never
        // enable an axis whose driver did not finish bring-up. Disabling is
        // always allowed.
        if (!fx.enable_value || ops.driver_ready == nullptr ||
            ops.driver_ready(ops.ctx, axis)) {
            ops.stepper_enable(ops.ctx, axis, fx.enable_value);
        }
    }
    if (fx.raise_current) {
        if (!setCurrentsRetry(ops, axis, fx.current_ma, fx.current_ma)) {
            return FaultReason::CurrentRaise;
        }
    }
    if (fx.diag_clear && ops.diag_clear != nullptr) {
        ops.diag_clear(ops.ctx, axis);
    }
    if (fx.start) {
        if (ops.stepper_start == nullptr ||
            !ops.stepper_start(ops.ctx, axis, fx.start_steps)) {
            return fx.start_fault;
        }
    }
    return FaultReason::None;
}

}  // namespace homing_core
