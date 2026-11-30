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

    // DIAG is blanked through the acceleration ramp, ignored before the free
    // window starts, and ignored in the finite move's deceleration tail.
    const bool usable_diag =
        diag && elapsed_ms >= p.accel_blank_ms &&
        traveled >= p.settle_steps &&
        traveled <= p.max_travel_steps - p.decel_zone_steps;
    if (!usable_diag) {
        return Action::Continue;
    }

    // First usable DIAG edge is the stop. A search that started below the run
    // current raises the current first; the caller restarts the search.
    if (current_ma < run_ma) {
        return Action::RaiseCurrent;
    }
    return Action::Accept;
}

uint8_t adaptive_sgthrs_free_mean(uint16_t free_mean) {
    /* DIAG fires at SG_RESULT <= 2*SGTHRS. Put that level at half the free
     * mean so the free dips (and the per-full-step ripple) stay clear of it. */
    if (free_mean < 4) return 0;
    uint32_t sgthrs = (free_mean + 2u) / 4u;
    if (sgthrs > 255u) sgthrs = 255u;
    return (uint8_t)sgthrs;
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

}  // namespace homing_core
