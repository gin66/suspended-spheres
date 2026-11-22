#include "homing_core.h"

namespace homing_core {

void reset(State* state, uint32_t now_ms) {
    state->last_progress_ms = now_ms;
    state->last_traveled = 0;
}

Action step(const Params& p, State* s, uint32_t now_ms, uint32_t elapsed_ms,
            int32_t traveled, bool diag, uint16_t current_ma, uint16_t run_ma) {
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
    if (sgthrs < 1u) sgthrs = 1u;
    if (sgthrs > 255u) sgthrs = 255u;
    return (uint8_t)sgthrs;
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
