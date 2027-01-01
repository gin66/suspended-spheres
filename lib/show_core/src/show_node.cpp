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

/* Speed-code tolerance for joining the animation end.  Besides the authored
 * ±1 code join, a wire frame carries quantized coefficients: scaling a take
 * to L_min rounds v0, a0 and j each to a whole code (half an LSB), and the
 * accumulated speed error over the window is 0.5 (v0) + 0.5 LSB of a0·T +
 * 0.5 LSB of j·T²/2.  In speed codes (40 µm/s), with T in µs:
 *   a0 term = 25·T / 2 000 000, j term = T² / 160 000 000.
 * A gap inside this bound is the frame representation, not a tracking
 * discontinuity; re-referencing a 4 s correction on it would restart the
 * profile every window and never land. */
int32_t join_speed_tolerance_codes(int64_t tseg_us) {
    if (tseg_us <= 0) return 1;
    if (tseg_us > 1000000) tseg_us = 1000000;
    const int64_t a_term = (25 * tseg_us + 1999999) / 2000000;
    const int64_t j_term =
        (tseg_us * tseg_us + 159999999) / 160000000;
    int64_t tol = 2 + a_term + j_term;
    if (tol > 1000) tol = 1000;
    return (int32_t)tol;
}

void fault(show_node_t *node, int bits) {
    node->fault |= bits;
    /* A faulted node stops the show: every running correction retires
     * with it (the axes decelerate through the playback's stop path). */
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        node->corr_end_us[i] = 0;
        node->corr_safety_us[i] = 0;
        if (node->position[i] != MC_POS_UNASSIGNED)
            mc_correction_stop(i);
    }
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

/* The animation's requested state for one axis at master time t_us.
 * The pending ring is the buffered animation: entry k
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
    /* A lost or delayed sync can jump window_start past last_tick while no
     * axis is still playing.  Without this the chunk timeline stops at the
     * previous window end, activation never reaches the new window, and the
     * pending ring fills until on_motion faults underrun.  Re-anchor to the
     * announced window so activation can start it. */
    if (node->last_tick_us < node->window_start_us) {
        bool playing = false;
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            if (node->active[i] &&
                node->active_end_us[i] > node->last_tick_us) {
                playing = true;
            }
        }
        if (!playing) node->last_tick_us = node->window_start_us;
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

            /* Stuck-correction precaution (B6): a correction whose bookkeeping
             * never lands faults the axis at its deadline instead of
             * hanging the show.  A real profile always lands by its planned
             * end (fire + d ≤ fire + D_MAX), so this only fires on a
             * diverged corr_end. */
            if (node->corr_end_us[i] != 0 &&
                now > node->corr_safety_us[i]) {
                fault(node, MC_STATUS_FAULT_FOLLOWING);
                node->corr_end_us[i] = 0;
                node->corr_safety_us[i] = 0;
                mc_correction_stop(i);
                node->active[i] = 0;
                return -1;
            }

            /* The correction landed: retire it.  The axis is on the
             * animation and the next window joins without re-firing. */
            if (node->corr_end_us[i] != 0 &&
                now >= node->corr_end_us[i]) {
                node->corr_end_us[i] = 0;
                node->corr_safety_us[i] = 0;
                mc_correction_stop(i);
            }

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

            /* The general rule (whitepaper "Start reference"), per axis,
             * at every activation: the frame joins the animation
             * end within ±1 position code and within the speed-code
             * quantization bound (the rule zeros out, TR9).  Any larger
             * delta starts (or re-references) a correction: the frame plays
             * and the axis keeps the animation's motion, while a profile in
             * delta space carries the position/speed delta onto the
             * animation, landing at zero after D — not faster, not slower —
             * unless the limits demand longer.  A delta no duration inside
             * the limits can reduce (D4) faults the axis; the rest of the
             * grid keeps playing. */
            int32_t end_p = 0, end_v = 0;
            int known = 0;
            mc_axis_end(i, &end_p, &end_v, &known);
            const int32_t p_gap = (int32_t)seg.p0 - end_p;
            const int32_t v_gap = (int32_t)seg.v0 - end_v;
            const int32_t v_tol = join_speed_tolerance_codes(node->tseg_us);
            const bool p_gap_big = p_gap > 1 || p_gap < -1;
            const bool gap = p_gap_big || v_gap > v_tol || v_gap < -v_tol;
            /* A held axis that already sits at the frame's start position
             * accepts the frame directly (its initial velocity comes from
             * the chunk timeline); no correction is needed. */
            const bool hold_position_join =
                mc_axis_state(i) == MC_AXIS_HOLD && !p_gap_big;
            const bool need_corr = known && gap && !hold_position_join;
            int32_t dp = 0, dv = 0, da = 0;
            if (need_corr) {
                int32_t v_now = 0;
                int32_t a_now = 0;
                const int32_t p_now = mc_eval(i, node->window_start_us);
                mc_axis_speed_um_s(i, node->window_start_us, &v_now);
                mc_axis_accel_um_s2(i, node->window_start_us, &a_now);
                dp = p_now - mc_code_to_um(seg.p0);
                dv = v_now - mc_speed_decode(seg.v0);
                da = a_now - mc_segment_accel_um_s2(&seg, 0);
            }

            /* Drop the matched frame and any stale frames ahead of it
             * (windows whose sync was lost or delayed).  A future frame that
             * merely arrived earlier stays buffered for its own window. */
            uint16_t write = 0;
            for (uint16_t k = 0; k < node->pending_count[i]; ++k) {
                const uint16_t src_idx =
                    (uint16_t)((node->pending_head[i] + k) %
                               SHOW_PENDING_RING);
                const show_pending_t p = node->pending[i][src_idx];
                bool drop = (int)k == found;
                if (!drop && (int)k < found) {
                    const uint8_t age =
                        (uint8_t)((node->window_tag - p.tag) & 7);
                    if (age >= 1 && age <= SHOW_WINDOW_TAGS / 2) drop = true;
                }
                if (!drop) {
                    if (write != k) {
                        const uint16_t dst =
                            (uint16_t)((node->pending_head[i] + write) %
                                       SHOW_PENDING_RING);
                        node->pending[i][dst] = p;
                    }
                    ++write;
                }
            }
            node->pending_count[i] = write;
            if (mc_trajectory_push_managed(i, 0, node->window_start_us,
                                           node->tseg_us, &seg) != 0) {
                fault(node, MC_STATUS_FAULT_FOLLOWING);
                return -1;
            }
            if (need_corr) {
                int32_t d_us = 0;
                if (mc_correction_start_ex(i, node->window_start_us, dp, dv,
                                           da, &d_us) != 0) {
                    /* D4: no duration inside the limits reduces this
                     * delta — fault the axis; the grid keeps playing. */
                    fault(node, MC_STATUS_FAULT_FOLLOWING);
                    return -1;
                }
                node->corr_end_us[i] = node->window_start_us + d_us;
                node->corr_safety_us[i] =
                    node->window_start_us + MC_TRANSITION_D_MAX_US +
                    kTimeoutUs;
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
