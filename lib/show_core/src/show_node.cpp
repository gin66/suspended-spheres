/* show_node.cpp — node playback: sync clock, pending segments, 2 ms chunks. */

#include "show_core/show_core.h"

#include <string.h>

namespace {

const int64_t kLeadUs = SHOW_SYNC_LEAD_US;
const int64_t kTimeoutUs = SHOW_SYNC_TIMEOUT_US;

bool has_motion(const show_node_t *node) {
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (node->active[i] || node->pending_count[i] > 0) return true;
    }
    return false;
}

void fault(show_node_t *node, int bits) {
    node->fault |= bits;
}

/* An axis is adjusting when its planned landing has not been reached by
 * the window being activated (todo/20 D6: its windows are absorbed). */
bool transition_running(const show_node_t *node, int motor,
                        int64_t window_start_us) {
    return node->transition_end_us[motor] > window_start_us;
}

}  // namespace

void show_node_init(show_node_t *node) {
    if (node == NULL) return;
    memset(node, 0, sizeof(*node));
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        node->position[i] = MC_POS_UNASSIGNED;
    mc_core_reset();
}

void show_node_reset(show_node_t *node) {
    if (node == NULL) return;
    uint8_t position[MC_AXES_PER_NODE];
    int valid = node->positions_valid;
    memcpy(position, node->position, sizeof(position));
    show_node_init(node);
    memcpy(node->position, position, sizeof(position));
    node->positions_valid = valid;
}

int show_node_set_posmap(show_node_t *node, const mc_posmap_t *map) {
    if (node == NULL || map == NULL) return -1;
    if (!mc_posmap_valid(map->position)) return -1;
    memcpy(node->position, map->position, sizeof(node->position));
    node->positions_valid = 1;
    return 0;
}

int64_t show_node_master_us(const show_node_t *node, int64_t local_us) {
    if (node == NULL || !node->synced) return 0;
    return local_us - node->offset_us;
}

int show_node_sync(show_node_t *node, const mc_sync_t *sync, int64_t local_us) {
    if (node == NULL || sync == NULL) return -1;
    if (sync->dt_us == 0 || sync->n == 0) return -1;

    /* Any live sync — duplicate included — proves the master is alive and
     * resets the SYNC_LOST timer.  A planned boundary gap (the transition
     * between two concatenated animations) is bridged with duplicate
     * syncs; without this the 100 ms timeout would fault a healthy gap. */
    node->last_sync_local_us = local_us;

    /* A duplicate or older sync must not rewind window_start.  The panel
     * increments seq by one per window, so a signed modular delta > 0 is the
     * only acceptable case once synced.  A large backward jump is not a
     * duplicate: it is a restarted master whose STOP was lost.  Re-anchor to
     * the new epoch and drop the stale pending frames, otherwise the new
     * syncs are rejected until the ring overflows (UNDERRUN). */
    if (node->synced) {
        const int8_t delta = (int8_t)(uint8_t)(sync->seq - node->sync_seq);
        if (delta <= 0) {
            if (delta > -16) return 0;
            show_node_reset(node);
        }
    }

    const int64_t window_start =
        mc_sync_time_unwrap(&node->sync_time, sync->t_us_low);
    const int64_t expected = window_start - kLeadUs;

    if (!node->synced) {
        node->offset_us = local_us - expected;
        node->last_tick_us = window_start;
        node->ticking = 0;
        node->started = 0;
    } else {
        /* First-order correction.  The sync arrival carries scheduling
         * jitter, so take a small step per window instead of jumping to the
         * measured error.  35 ppm over 60 s is ~2 ms if left free-running. */
        const int64_t observed = local_us - node->offset_us;
        const int64_t drift = observed - expected;
        /* Proportional with a deadband: a real clock step is corrected
         * quickly (capped at 2 ms per sync), while normal 35 ppm drift is
         * smoothed at 1/16 so sync scheduling jitter does not move the
         * timeline.  One outlier sync still cannot move it by more than
         * 2 ms. */
        const int64_t kMaxCorrectionUs = 2000;
        const int64_t kStepUs = 500;
        int64_t correction;
        if (drift > kStepUs)
            correction = drift > kMaxCorrectionUs ? kMaxCorrectionUs : drift;
        else if (drift < -kStepUs)
            correction = drift < -kMaxCorrectionUs ? -kMaxCorrectionUs : drift;
        else
            correction = drift / 16;
        node->offset_us += correction;
    }
    node->synced = 1;
    node->window_start_us = window_start;
    node->tseg_us = (int64_t)sync->n * (int64_t)sync->dt_us;
    node->window_tag = (uint8_t)(sync->seq & (SHOW_WINDOW_TAGS - 1));
    node->activate_pending = 1;
    node->sync_seq = sync->seq;
    return 0;
}

int show_node_motion_motor(show_node_t *node, int motor, uint8_t tag,
                           const mc_segment_t *seg, int64_t local_us) {
    if (node == NULL || seg == NULL) return -1;
    /* Buffer even before the first sync: with send-ahead, a window's frames
     * arrive before its on-time sync. */
    if (motor < 0 || motor >= MC_AXES_PER_NODE) return 0;

    uint16_t *count = &node->pending_count[motor];
    if (*count >= SHOW_PENDING_RING) {
        fault(node, MC_STATUS_FAULT_UNDERRUN);
        return -1;
    }
    const uint16_t idx =
        (uint16_t)((node->pending_head[motor] + *count) % SHOW_PENDING_RING);
    node->pending[motor][idx].seg = *seg;
    node->pending[motor][idx].tag = tag;
    ++*count;
    return 0;
}

/* The animation's requested state for one axis at master time t_us
 * (todo/20 B1).  The pending ring is the buffered animation: entry k
 * covers [window_start_us + k·tseg_us, window_start_us + (k+1)·tseg_us)
 * at the cadence of the last sync — the panel keeps one cadence inside an
 * animation and every boundary re-anchors it with a new sync.  Before the
 * first buffered window the setpoint holds the first frame's start state;
 * after the last buffered window it holds the last frame's end state (the
 * end-hold, D6/B5).  Returns 0 with *out_seg / *out_tau, -1 when the ring
 * is empty or the node is not synced. */
int show_setpoint_at(show_node_t *node, int motor, int64_t t_us,
                     mc_segment_t *out_seg, int64_t *out_tau) {
    if (node == NULL || out_seg == NULL || motor < 0 ||
        motor >= MC_AXES_PER_NODE || !node->synced)
        return -1;
    const uint16_t count = node->pending_count[motor];
    if (count == 0)
        return -1;
    const uint16_t head = node->pending_head[motor];

    if (t_us < node->window_start_us) {
        /* Before the first buffered window: hold the first frame's start. */
        *out_seg = node->pending[motor][head].seg;
        if (out_tau != NULL) *out_tau = 0;
        return 0;
    }
    const int64_t tseg = node->tseg_us > 0 ? node->tseg_us : 1;
    const int64_t k = (t_us - node->window_start_us) / tseg;
    if (k >= (int64_t)count) {
        /* After the last buffered window: hold the last frame's end. */
        const uint16_t last =
            (uint16_t)((head + count - 1) % SHOW_PENDING_RING);
        *out_seg = node->pending[motor][last].seg;
        if (out_tau != NULL) *out_tau = tseg;
        return 0;
    }
    const uint16_t idx =
        (uint16_t)((head + (uint16_t)k) % SHOW_PENDING_RING);
    *out_seg = node->pending[motor][idx].seg;
    if (out_tau != NULL)
        *out_tau = t_us - (node->window_start_us + k * tseg);
    return 0;
}

int show_node_motion(show_node_t *node, int field, uint8_t tag,
                     const mc_segment_t *seg, int64_t local_us) {
    if (node == NULL) return -1;
    const int motor = mc_posmap_motor(node->position, field);
    if (motor < 0) return 0;              /* another board owns this position */
    return show_node_motion_motor(node, motor, tag, seg, local_us);
}

/* Fire an adjustment for one axis at master time t_f (todo/20 D2/D3).
 *
 * The target is the setpoint at the landing time — not the state of the
 * arriving frame, which a multi-second adjustment would land on stale
 * (D3).  Duration and target are solved together: start at the policy
 * duration, evaluate the buffered animation at the landing time, re-solve
 * the duration from that target, and iterate to the fixed point (bounded;
 * the animation moves slowly next to the correction).  The landing is
 * rounded up to the next window boundary so the window resumed after the
 * adjustment joins the axis exactly — D3's "the next window joins, the
 * rule goes quiet"; for cadences dividing D (the 40 ms house standard)
 * the landing is exactly t_f + D.  The transition itself may arrive a
 * little early (mc_transition_push re-solves the duration from the final
 * target); the axis then holds the target until the boundary, a wait of
 * at most one window.
 *
 * Returns 0 and the planned landing offset in *d_out, or -1 when no
 * duration inside the limits can carry the axis onto the setpoint (D4: the
 * caller faults the axis, which then holds where it is; the rest of the
 * grid keeps playing) or the axis position is unknown (the homing gate: the
 * wiring seeds it, C1, or its windows fault as today). */
static int fire_adjustment(show_node_t *node, int motor, int64_t t_f,
                           int64_t tseg_us, int32_t *d_out) {
    int32_t end_p = 0, end_v = 0;
    int known = 0;
    if (mc_axis_end(motor, &end_p, &end_v, &known) != 0 || !known)
        return -1;
    const int32_t p_from = mc_code_to_um(end_p);
    const int32_t v_from = mc_speed_decode((int16_t)end_v);
    if (tseg_us < 1)
        tseg_us = 1;

    const uint16_t count = node->pending_count[motor];
    if (count == 0)
        return -1;
    /* The panel streams a bounded horizon ahead; past the last buffered
     * window show_setpoint_at returns the end-hold, which is not the setpoint
     * at the landing time.  Solve only inside the buffered horizon. */
    int64_t horizon = node->window_start_us + (int64_t)count * tseg_us;
    const int64_t d_floor =
        (MC_TRANSITION_D_US + tseg_us - 1) / tseg_us * tseg_us;
    /* Synthetic short streams have less than D buffered; keep the policy D
     * as the minimum horizon (its end-hold is the only setpoint available). */
    if (horizon < t_f + d_floor)
        horizon = t_f + d_floor;
    if (horizon > t_f + MC_TRANSITION_D_MAX_US)
        horizon = t_f + MC_TRANSITION_D_MAX_US;
    if (horizon <= t_f)
        return -1;
    int64_t d_max = (horizon - t_f) / tseg_us * tseg_us;
    int64_t d_min = (MC_TRANSITION_D_US + tseg_us - 1) / tseg_us * tseg_us;
    if (d_min > d_max)
        d_min = d_max;
    if (d_max <= 0)
        return -1;

    /* 1. Exact join: earliest grid landing whose buffered setpoint is
     * reachable by its boundary (the transition may land early and hold).
     * The old fixed-point loop could oscillate on a moving setpoint and
     * then push the last, non-converged target. */
    for (int64_t d = d_min; d <= d_max; d += tseg_us) {
        mc_segment_t sp;
        int64_t tau = 0;
        if (show_setpoint_at(node, motor, t_f + d, &sp, &tau) != 0)
            continue;
        const int32_t p_to = mc_segment_eval_um(&sp, tau);
        const int32_t v_to = mc_segment_speed_um_s(&sp, tau);
        int32_t dur = 0;
        if (mc_transition_duration(p_from, v_from, p_to, v_to, &dur) != 0)
            continue;
        if (dur > d)
            continue;
        int32_t d_push = 0;
        if (mc_transition_push(motor, t_f, p_to, v_to, &d_push) != 0)
            continue;
        (void)d_push;
        *d_out = (int32_t)d;
        return 0;
    }

    /* 2. No exact join inside the horizon: land at the horizon at the
     * buffered setpoint position with zero velocity (reachable within the
     * horizon), then the boundary re-adjusts onto the moving setpoint. */
    {
        mc_segment_t sp;
        int64_t tau = 0;
        if (show_setpoint_at(node, motor, t_f + d_max, &sp, &tau) != 0)
            return -1;
        const int32_t p_target = mc_segment_eval_um(&sp, tau);
        if (p_target < 0 || p_target > 2000000)
            return -1;   /* out-of-range frame: let trajectory_push report it */
        int32_t dur = 0;
        if (mc_transition_duration(p_from, v_from, p_target, 0, &dur) == 0 &&
            dur <= d_max) {
            int32_t d_push = 0;
            if (mc_transition_push(motor, t_f, p_target, 0, &d_push) == 0) {
                *d_out = (int32_t)d_max;
                return 0;
            }
        }
        /* Furthest reachable point along the line to the horizon target,
         * at rest. */
        int32_t lo = 0, hi = 1000000;
        int32_t best_p = p_from;
        for (int it = 0; it < 20; ++it) {
            const int32_t mid = lo + (hi - lo) / 2;
            const int32_t p_mid = p_from + (int32_t)(
                (int64_t)(p_target - p_from) * mid / 1000000);
            int32_t d_mid = 0;
            if (mc_transition_duration(p_from, v_from, p_mid, 0, &d_mid) == 0 &&
                d_mid <= d_max) {
                best_p = p_mid;
                lo = mid;
            } else {
                hi = mid;
            }
        }
        int32_t d_push = 0;
        if (mc_transition_push(motor, t_f, best_p, 0, &d_push) != 0)
            return -1;
        *d_out = (int32_t)d_max;
        return 0;
    }
}

int show_node_tick(show_node_t *node, int64_t local_us, show_chunk_t *out) {
    if (node == NULL || out == NULL) return -1;
    memset(out, 0, sizeof(*out));
    if (!node->synced) return 0;

    /* A missing master must hold the axes, but a finished show is not a
     * fault: there is nothing to hold. */
    if (has_motion(node) &&
        local_us - node->last_sync_local_us > kTimeoutUs) {
        fault(node, MC_STATUS_FAULT_SYNC_LOST);
        return -1;
    }

    const int64_t now = show_node_master_us(node, local_us);
    if (!node->started) {
        /* The first chunk must not be queued before T: the stepper starts
         * executing a queued timed move immediately.  Later chunks are fed
         * ahead because the queue is already running. */
        if (now < node->window_start_us) return 0;
        node->last_tick_us = node->window_start_us;
        node->started = 1;
    }
    /* Fill the stepper queue up to 10 ms ahead so a late loop iteration does
     * not leave a gap.  The lead is 20 ms, so a new window's frames are
     * always here before lookahead reaches its start. */
    if (node->last_tick_us >= now + SHOW_LOOKAHEAD_US) return 0;

    /* Start the announced window once its T arrives.  The frame for each axis
     * is the one carrying window_tag in the rolling front group; a resend is
     * matched by tag, not by arrival order. */
    if (node->activate_pending && node->last_tick_us >= node->window_start_us) {
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            if (node->position[i] == MC_POS_UNASSIGNED)
                continue;   /* board has fewer than four motors */

            /* Stuck-adjustment safety (B6): a transition whose bookkeeping
             * never lands faults the axis at its deadline instead of
             * hanging the show.  A real profile always lands by its planned
             * end (fire + d ≤ fire + D_MAX), so this only fires on a
             * diverged transition_end. */
            if (node->transition_end_us[i] != 0 &&
                now > node->transition_safety_us[i]) {
                fault(node, MC_STATUS_FAULT_FOLLOWING);
                node->transition_end_us[i] = 0;
                node->transition_safety_us[i] = 0;
                node->active[i] = 0;
                return -1;
            }

            /* D6: this axis is adjusting — its window is absorbed.  Drop
             * the frame (after a long adjustment the rolling front group
             * would never match it cleanly again) and activate nothing for
             * this axis; the other axes play on. */
            if (transition_running(node, i, node->window_start_us)) {
                if (node->pending_count[i] > 0) {
                    node->pending_head[i] = (uint16_t)(
                        (node->pending_head[i] + 1) % SHOW_PENDING_RING);
                    node->pending_count[i]--;
                }
                continue;
            }
            node->transition_end_us[i] = 0;   /* landed, or never fired */
            node->transition_safety_us[i] = 0;

            int found = -1;
            for (uint16_t k = 0;
                 k < node->pending_count[i] && k < SHOW_WINDOW_TAGS; ++k) {
                const uint16_t idx = (uint16_t)((node->pending_head[i] + k) %
                                                SHOW_PENDING_RING);
                if (node->pending[i][idx].tag == node->window_tag) {
                    found = (int)k;
                    break;
                }
            }
            if (found < 0) {
                /* The frame never arrived, or its resend missed T. */
                fault(node, MC_STATUS_FAULT_UNDERRUN);
                return -1;
            }
            const uint16_t idx = (uint16_t)((node->pending_head[i] + found) %
                                            SHOW_PENDING_RING);
            mc_segment_t seg = node->pending[i][idx].seg;

            /* The general rule (D2), per axis, at every activation: a gap
             * within ±1 position code / ±1 speed code plays the frame as it
             * is — the rule zeros out (TR9).  Any larger gap fires an
             * adjustment that lands on the setpoint D seconds ahead (D3);
             * the activating frame is absorbed with its window (D6). */
            int32_t end_p = 0, end_v = 0;
            int known = 0;
            mc_axis_end(i, &end_p, &end_v, &known);
            const int32_t p_gap = (int32_t)seg.p0 - end_p;
            const int32_t v_gap = (int32_t)seg.v0 - end_v;
            const bool p_gap_big = p_gap > 1 || p_gap < -1;
            const bool gap = p_gap_big || v_gap > 1 || v_gap < -1;
            /* A held axis that already sits at the frame's start position
             * accepts the frame directly (its initial velocity comes from
             * the chunk timeline); no multi-second adjustment is needed. */
            const bool hold_position_join =
                mc_axis_state(i) == MC_AXIS_HOLD && !p_gap_big;
            bool fired = false;
            if (known && gap && !hold_position_join) {
                int32_t d_us = 0;
                if (fire_adjustment(node, i, node->window_start_us,
                                    node->tseg_us, &d_us) == 0) {
                    node->transition_end_us[i] =
                        node->window_start_us + d_us;
                    node->transition_safety_us[i] =
                        node->window_start_us + MC_TRANSITION_D_MAX_US +
                        kTimeoutUs;
                    node->active[i] = 1;
                    node->active_end_us[i] = node->window_start_us + d_us;
                    fired = true;
                }
                /* D4: no duration inside the limits can close this delta.
                 * Fall through: the push below raises MC_FAULT_JOIN and
                 * holds the axis where it is — the fault is reported and
                 * the rest of the grid keeps playing. */
            }

            /* Drop the frame: absorbed (fired) or about to play. */
            for (uint16_t k = (uint16_t)found; k + 1 < node->pending_count[i];
                 ++k) {
                const uint16_t a = (uint16_t)((node->pending_head[i] + k) %
                                              SHOW_PENDING_RING);
                const uint16_t b =
                    (uint16_t)((node->pending_head[i] + k + 1) %
                               SHOW_PENDING_RING);
                node->pending[i][a] = node->pending[i][b];
            }
            node->pending_count[i]--;
            if (fired)
                continue;
            if (mc_trajectory_push(i, 0, node->window_start_us, node->tseg_us,
                                   &seg) != 0) {
                fault(node, MC_STATUS_FAULT_FOLLOWING);
                return -1;
            }
            node->active[i] = 1;
            node->active_end_us[i] = node->window_start_us + node->tseg_us;
        }
        node->activate_pending = 0;
    }

    int64_t end = node->last_tick_us + SHOW_CHUNK_US;
    bool any = false;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (!node->active[i]) continue;
        any = true;
        if (node->active_end_us[i] < end) end = node->active_end_us[i];
    }
    if (!any || end <= node->last_tick_us) return 0;

    const int32_t chunk_us = (int32_t)(end - node->last_tick_us);
    if (mc_step_chunk(out->steps, &out->ticks, end, chunk_us) != 0) {
        fault(node, MC_STATUS_FAULT_UNDERRUN);
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) node->active[i] = 0;
        return -1;
    }
    node->last_tick_us = end;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (!node->active[i]) continue;
        out->mask |= (uint8_t)(1u << i);
        if (end >= node->active_end_us[i]) node->active[i] = 0;
    }
    return 1;
}
