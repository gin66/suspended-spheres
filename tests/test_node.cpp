/* test_node.cpp — §8 items N1–N14 of motion_streaming_tdd.md.
 *
 * These tests run the production node: `lib/show_core` (`show_node_*`) over
 * `lib/motion_core` trajectories (`mc_trajectory_push`, `mc_eval`,
 * `mc_step_chunk`) and the production stop/fault policy in
 * `lib/fly_precaution`.  There is no host double: a former `tests/node_sim.h`
 * modelled a two-segment queue, a receive ring and a deceleration ramp that
 * the production code does not contain, so its results said nothing about
 * the shipped node.
 *
 * Mapping and limits, recorded here because the test list stays N1–N14:
 *
 *   N1  show_node_sync/motion/tick: buffered frames, timeline at T, tag match
 *   N2  show_node_tick: a missing frame faults, never extrapolates the last
 *       segment.  `lib/playback::fail()` then requests a decelerating stop at
 *       `mc_stop_decel_steps_s2` (the shared 1.5 m/s² cap) and keeps the
 *       position; the driver ramp is bench item T-SMOOTH-001.
 *   N3  show_node_reset + an absolute frame: the new `p0` is the anchor
 *   N4  show_node_tick: a missing window reports UNDERRUN, holds, adds no step
 *   N5  show_node_tick + mc_trajectory_push range check: rejected, held
 *   N6  show_node_sync: 35 ppm corrected without adding a position step
 *   N7  show_node_tick: sync timeout faults; a finished show does not
 *   N8  fly_precaution::guard_on_diag + reserved type 7 (no CAN fault frame can
 *       reach the node, so it cannot clear a hardwired E-stop)
 *   N9  REMOVED — the receive ring and its timestamp are can2040/PIO hardware;
 *       the only host-runnable production part is the receive policy
 *       (`can_core::classify`, already covered by CC6 in test_can_core.cpp).
 *       The main-loop drain lives in rp2040/src.
 *   N10 show_node_motion posmap filter: a foreign position never becomes the
 *       commanded position
 *   N11 show_node_tick: a frame the node cannot play (todo/20 D4 — here it
 *       ends past the top of the stroke, so the landing setpoint is out of
 *       range and no fire can be planned) freezes the curve at the last
 *       good end and reports the fault.  A feasible gap instead fires the
 *       general adjustment rule (todo/20 B2–B4, test_show.cpp); within the
 *       uint16 code range (0…2 m) every position/velocity delta is
 *       duration-feasible, so a plain mid-show gap readjusts rather than
 *       faults.
 *   N12 per-instance node state (pending ring, fault) is isolated.  The
 *       trajectory core is one process-global set of four axes (SYS1), so
 *       cross-board motion isolation is a firmware property, not host-tested.
 *   N13 show_node_tick sync loss + show_node_reset: no step after the stop,
 *       posmap kept, and a new absolute frame seeds the step counter
 *   N14 property: 1000 random frame dropouts never extrapolate, and the next
 *       good absolute window restores `p0`
 *
 * The former `tests/playback_clock.h` / `test_clock.cpp` (N6a–N6d) was a host
 * model of the node clock that only tested itself.  The clock correction is
 * production `show_node_sync` / `mc_sync_time_unwrap`, exercised by N6, N7 and
 * S9/S11/S19.
 */

#include "assert.h"
#include "fly_precaution.h"
#include "motion_core.h"
#include "show_core/show_core.h"
#include "test_list.h"

#include <stdio.h>

namespace {

const int64_t kT0 = 1000000;
const int64_t kWinUs = 30000;   /* n = 3, dt = 10 ms */

int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }

void default_calibration(void) {
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        (void)mc_set_axis_steps_per_mm_q16(i, MC_STEPS_PER_MM_Q16);
}

mc_sync_t make_sync(int64_t t_us, uint16_t dt_us, uint8_t n, uint8_t seq) {
    mc_sync_t s;
    s.t_us_low = (uint32_t)t_us;
    s.dt_us = dt_us;
    s.n = n;
    s.seq = seq;
    return s;
}

mc_segment_t segment_um(int32_t p_um, int32_t v_um_s) {
    mc_segment_t s;
    s.p0 = mc_um_to_code(p_um);
    s.v0 = mc_speed_encode(v_um_s);
    s.a0 = 0;
    s.j = 0;
    return s;
}

/* Step target the production chunker must reach for a segment sample. */
int32_t step_target(int axis, const mc_segment_t *seg, int64_t tau_us) {
    return mc_um_to_steps_axis(axis, mc_segment_eval_um(seg, tau_us));
}

/* The node's position ring is addressed by grid position; this test owns
 * position 0 on local axis 0. */
int init_one_axis(show_node_t *node) {
    show_node_init(node);
    mc_posmap_t map;
    map.position[0] = 0;
    map.position[1] = MC_POS_UNASSIGNED;
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    return show_node_set_posmap(node, &map);
}

/* Drive the node like the firmware main loop: poll in 500 µs steps and drain
 * one 2 ms chunk per call.  Returns -1 on a node fault, -2 when a chunk would
 * exceed the production per-chunk step limit (MC_MAX_STEPS_PER_CHUNK). */
int pump(show_node_t *node, int64_t from_us, int64_t to_us,
         int32_t total[MC_AXES_PER_NODE], int *chunks) {
    for (int64_t t = from_us; t <= to_us; t += 500) {
        for (;;) {
            show_chunk_t chunk;
            const int r = show_node_tick(node, t, &chunk);
            if (r < 0) return -1;
            if (r == 0) break;
            if (chunks != 0) ++*chunks;
            for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
                if (chunk.steps[i] > MC_MAX_STEPS_PER_CHUNK ||
                    chunk.steps[i] < -MC_MAX_STEPS_PER_CHUNK)
                    return -2;
                if (total != 0) total[i] += chunk.steps[i];
            }
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N1 — the sync timeline, not the arrival order, sets the position    */
/* ------------------------------------------------------------------ */

static int test_n1_timeline_not_arrival(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T = kT0;
    mc_segment_t a = segment_um(1000000, 15000);   /* 1 m, 0.6 m/s */
    mc_sync_t s = make_sync(T, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s, T - SHOW_SYNC_LEAD_US) == 0);
    /* The frame is 20 ms early; it must still play at T, not on arrival. */
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                            T - SHOW_SYNC_LEAD_US) == 0);

    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T - 1000, &chunk) == 0);
    ASSERT(chunk.ticks == 0 && chunk.mask == 0);

    ASSERT(show_node_tick(&node, T, &chunk) == 1);
    ASSERT(chunk.ticks == 2 * MC_TICKS_PER_S / 1000);
    ASSERT(chunk.mask == 0x01);
    ASSERT(chunk.steps[0] ==
           step_target(0, &a, 2000) - step_target(0, &a, 0));

    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    total[0] = chunk.steps[0];
    int chunks = 1;
    ASSERT(pump(&node, T + 500, T + kWinUs, total, &chunks) == 0);
    ASSERT(chunks == kWinUs / SHOW_CHUNK_US);
    ASSERT(total[0] == step_target(0, &a, kWinUs) - step_target(0, &a, 0));

    /* Arrival order is not the match key: tag 2 is already pending when the
     * tag-1 window starts, and only the announced tag may play. */
    show_node_t m;
    ASSERT(init_one_axis(&m) == 0);
    const int64_t T2 = kT0;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 1);
    ASSERT(show_node_sync(&m, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t older = segment_um(1200000, 0);
    mc_segment_t mine = segment_um(1000000, 15000);
    ASSERT(show_node_motion(&m, mc_position_field(0), 2, &older, T2) == 0);
    ASSERT(show_node_motion(&m, mc_position_field(0), 1, &mine, T2) == 0);
    ASSERT(show_node_tick(&m, T2, &chunk) == 1);
    ASSERT(chunk.steps[0] ==
           step_target(0, &mine, 2000) - step_target(0, &mine, 0));
    /* The unmatched tag stays buffered for the window that carries it. */
    ASSERT(m.pending_count[0] == 1);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N2 — a missing frame is reported, never extrapolated               */
/* ------------------------------------------------------------------ */

static int test_n2_missing_segment(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T1 = kT0;
    mc_segment_t a = segment_um(1000000, 30000);   /* 1.2 m/s */
    mc_sync_t s1 = make_sync(T1, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s1, T1 - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                            T1 - SHOW_SYNC_LEAD_US) == 0);

    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&node, T1, T1 + kWinUs, total, &chunks) == 0);
    ASSERT(chunks == kWinUs / SHOW_CHUNK_US);
    ASSERT(total[0] == step_target(0, &a, kWinUs) - step_target(0, &a, 0));

    /* Window 2 is announced and its frame never arrives.  Production reports
     * and queues nothing: the last segment is not continued past its end. */
    const int64_t T2 = T1 + kWinUs;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 2);
    ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T2, &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
    /* The 36 mm / 72 mm jump the TDD forbids cannot occur: the core is still
     * clamped to the authored segment end. */
    ASSERT(mc_eval(0, T2 + 1000000) == mc_segment_eval_um(&a, kWinUs));
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N3 — the next absolute segment is the new anchor                   */
/* ------------------------------------------------------------------ */

static int test_n3_reanchor(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    /* A take that faults leaves an old held position behind. */
    const int64_t T1 = kT0;
    mc_sync_t s1 = make_sync(T1, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s1, T1 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t a = segment_um(1500000, 15000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                            T1 - SHOW_SYNC_LEAD_US) == 0);
    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&node, T1, T1 + kWinUs, total, &chunks) == 0);
    show_chunk_t chunk;
    const int64_t T2 = T1 + kWinUs;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 2);   /* announced, never filled */
    ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(show_node_tick(&node, T2, &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);

    /* Recovery is a reset plus an absolute frame.  The new p0 is the anchor:
     * the step counter is seeded from it, not from the old position. */
    show_node_reset(&node);
    const int64_t T3 = T2 + 500000;
    mc_sync_t s3 = make_sync(T3, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s3, T3 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t b = segment_um(1300000, 15000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &b,
                            T3 - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(show_node_tick(&node, T3, &chunk) == 1);
    ASSERT(mc_eval(0, T3) == mc_code_to_um(b.p0));
    ASSERT(chunk.steps[0] ==
           step_target(0, &b, 2000) - step_target(0, &b, 0));
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N4 — an empty window reports and holds without a step              */
/* ------------------------------------------------------------------ */

static int test_n4_queue_empty_fault(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T = kT0;
    mc_sync_t s = make_sync(T, 10000, 3, 3);
    ASSERT(show_node_sync(&node, &s, T - SHOW_SYNC_LEAD_US) == 0);
    /* Nothing was buffered for the announced window. */
    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T, &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);

    /* The report is not a one-off sample: every later poll in the same window
     * still holds, and none of them adds a step. */
    for (int i = 1; i <= 5; ++i) {
        ASSERT(show_node_tick(&node, T + (int64_t)i * 2000, &chunk) == -1);
        ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
        ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    }
    ASSERT(node.active[0] == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N5 — an out-of-range segment is rejected, the hold is unchanged    */
/* ------------------------------------------------------------------ */

static int test_n5_out_of_range(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T1 = kT0;
    mc_sync_t s1 = make_sync(T1, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s1, T1 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t a = segment_um(1000000, 15000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                            T1 - SHOW_SYNC_LEAD_US) == 0);
    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&node, T1, T1 + kWinUs, total, &chunks) == 0);

    const int32_t held = mc_axis_held_um(0);
    ASSERT(held == mc_segment_eval_um(&a, kWinUs));

    /* p0 is inside the wire range but p(Tseg) leaves it.  The node buffers
     * the frame, and activation rejects it through mc_trajectory_push. */
    const int64_t T2 = T1 + kWinUs;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 2);
    ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t bad = segment_um(1999000, 1310000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 2, &bad,
                            T2 - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(node.pending_count[0] == 1);

    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T2, &chunk) == -1);
    /* The node reports a failed push as FOLLOWING; the core records RANGE. */
    ASSERT((node.fault & MC_STATUS_FAULT_FOLLOWING) != 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_RANGE) != 0);
    ASSERT(mc_axis_held_um(0) == held);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N6 — a 35 ppm clock is corrected without adding a position step    */
/* ------------------------------------------------------------------ */

static int test_n6_clock_in_node(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t ppm = 35;
    const int windows = 2000;                /* 60 s: 2100 µs of free drift */
    const int64_t window_us = kWinUs;
    mc_segment_t hold = segment_um(500000, 0);
    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    int64_t worst_us = 0;

    for (int w = 0; w < windows; ++w) {
        const int64_t T = (int64_t)w * window_us;
        const int64_t real = T - SHOW_SYNC_LEAD_US;   /* master send time */
        const int64_t local = real + real * ppm / 1000000;
        mc_sync_t s = make_sync(T, 10000, 3, (uint8_t)w);
        ASSERT(show_node_sync(&node, &s, local) == 0);
        ASSERT(show_node_motion(&node, mc_position_field(0),
                                (uint8_t)(w & 7), &hold, local) == 0);

        int64_t to;
        if (w + 1 < windows) {
            const int64_t next_real = (int64_t)(w + 1) * window_us -
                                      SHOW_SYNC_LEAD_US;
            to = next_real + next_real * ppm / 1000000;
        } else {
            to = T + window_us;
        }
        ASSERT(pump(&node, local, to, total, &chunks) == 0);

        const int64_t local_at_T = T + T * ppm / 1000000;
        int64_t err = show_node_master_us(&node, local_at_T) - T;
        if (err < 0) err = -err;
        if (err > worst_us) worst_us = err;
    }

    /* The corrector changes the rate, never the position: a constant-position
     * take must command exactly zero steps over the whole run. */
    ASSERT(total[0] == 0);
    ASSERT(chunks == windows * (int)(window_us / SHOW_CHUNK_US));
    ASSERT(worst_us < 1000);                 /* FR-SYNC-001 */
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N7 — after the sync timeout the node reports and holds             */
/* ------------------------------------------------------------------ */

static int test_n7_sync_timeout(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T = kT0;
    const int64_t local_sync = T - SHOW_SYNC_LEAD_US;
    mc_sync_t s = make_sync(T, 10000, 40, 5);          /* 400 ms window */
    ASSERT(show_node_sync(&node, &s, local_sync) == 0);
    mc_segment_t a = segment_um(1000000, 15000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 5, &a, local_sync) == 0);

    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T, &chunk) == 1);
    /* Exactly at the timeout is still fine; one microsecond past it is not. */
    ASSERT(show_node_tick(&node, local_sync + SHOW_SYNC_TIMEOUT_US,
                          &chunk) == 1);
    ASSERT(show_node_tick(&node, local_sync + SHOW_SYNC_TIMEOUT_US + 1,
                          &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_SYNC_LOST) != 0);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);

    /* A finished show has nothing to hold: silence after the last chunk is
     * not a fault. */
    show_node_t done;
    ASSERT(init_one_axis(&done) == 0);
    mc_sync_t s2 = make_sync(T, 10000, 3, 1);
    ASSERT(show_node_sync(&done, &s2, T - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t b = segment_um(1000000, 0);
    ASSERT(show_node_motion(&done, mc_position_field(0), 1, &b,
                            T - SHOW_SYNC_LEAD_US) == 0);
    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&done, T, T + kWinUs, total, &chunks) == 0);
    ASSERT(done.active[0] == 0 && done.pending_count[0] == 0);
    ASSERT(show_node_tick(&done, T + 2 * SHOW_SYNC_TIMEOUT_US, &chunk) == 0);
    ASSERT(done.fault == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N8 — the stop/fault policy, and why no CAN frame can clear E-stop  */
/* ------------------------------------------------------------------ */

static int test_n8_fault_paths(void) {
    /* The production stop/fault policy is fly_precaution::guard_on_diag over the
     * BSP: only an axis that is actually stepping can be aborted, and the
     * abort invalidates its home reference and stops the generators. */
    fly_precaution::GuardAction a = fly_precaution::guard_on_diag(0x02, 0x02);
    ASSERT(a.abort_mask == 0x02);
    ASSERT(a.invalidate_mask == 0x02);
    ASSERT(a.stop_generators && a.fault);

    /* A latch on a stopped axis is not an abort. */
    a = fly_precaution::guard_on_diag(0x02, 0x00);
    ASSERT(a.abort_mask == 0 && a.invalidate_mask == 0);
    ASSERT(!a.stop_generators && !a.fault);

    /* The mask is four axes, whatever the caller passes. */
    a = fly_precaution::guard_on_diag(0xFF, 0xFF);
    ASSERT(a.abort_mask == 0x0F && a.invalidate_mask == 0x0F);

    /* Type 7 is a reserved identifier, so there is no CAN "fault" frame that
     * could reach the node and clear the hardwired E-stop: the filter drops
     * it before any handler.  (The E-stop itself is a board input, not a
     * shared-core function.) */
    ASSERT(mc_id_make(0, MC_TYPE_FAULT) == -1);
    ASSERT(mc_id_make(0, 15) == -1);
    const uint16_t type7 = (uint16_t)(MC_TYPE_FAULT << 6);
    ASSERT(mc_id_valid(type7) == 0);
    ASSERT(mc_id_type(type7) == MC_TYPE_FAULT);   /* decoded, then rejected */
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N9 — removed: the receive ring is hardware, see the file header.   */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/*  N10 — a foreign position never updates this node                   */
/* ------------------------------------------------------------------ */

static int test_n10_foreign_motor(void) {
    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    map.position[0] = 0;
    map.position[1] = 2;                       /* local axis 1 -> position 2 */
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    const int64_t T = kT0;
    const int64_t local = T - SHOW_SYNC_LEAD_US;
    mc_sync_t s = make_sync(T, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s, local) == 0);

    mc_segment_t mine = segment_um(1000000, 0);
    mc_segment_t foreign = segment_um(1200000, 0);
    ASSERT(show_node_motion(&node, mc_position_field(1), 1, &foreign,
                            local) == 0);
    ASSERT(node.pending_count[0] == 0 && node.pending_count[1] == 0);
    ASSERT(show_node_motion(&node, mc_position_field(2), 1, &mine,
                            local) == 0);
    ASSERT(node.pending_count[1] == 1);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &mine,
                            local) == 0);
    ASSERT(node.pending_count[0] == 1);

    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T, &chunk) == 1);
    /* Both driven axes start at the accepted 1.0 m p0; the 1.2 m frame for
     * position 1 never becomes a command. */
    ASSERT(mc_eval(0, T) == mc_code_to_um(mine.p0));
    ASSERT(mc_eval(1, T) == mc_code_to_um(mine.p0));
    ASSERT(mc_eval(0, T + kWinUs) == mc_code_to_um(mine.p0));
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N11 — a failed fire (D4) freezes the curve, it does not jump       */
/* ------------------------------------------------------------------ */

static int test_n11_following_error(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T1 = kT0;
    mc_sync_t s1 = make_sync(T1, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s1, T1 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t a = segment_um(1999000, 0);         /* 2 m minus 1 mm */
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                            T1 - SHOW_SYNC_LEAD_US) == 0);
    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&node, T1, T1 + kWinUs, total, &chunks) == 0);

    const int32_t end_a = mc_segment_eval_um(&a, kWinUs);
    ASSERT(mc_axis_held_um(0) == end_a);

    /* The next window's frame ends past the top of the stroke
     * (1999500 + 0.1 m/s · 30 ms > 2 000 000 µm): the landing setpoint is
     * out of range, mc_transition_duration has no solution, the fire fails
     * (D4), and the frame itself cannot be played — the axis holds at the
     * last good end and the node reports the fault. */
    const int64_t T2 = T1 + kWinUs;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 2);
    ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t jump = segment_um(1999500, 100000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 2, &jump,
                            T2 - SHOW_SYNC_LEAD_US) == 0);

    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, T2, &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_FOLLOWING) != 0);
    ASSERT((mc_axis_fault_flags(0) & (MC_FAULT_JOIN | MC_FAULT_RANGE)) != 0);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
    /* The curve is held at the last good end, at every later time. */
    ASSERT(mc_axis_held_um(0) == end_a);
    ASSERT(mc_eval(0, T2 + 10000) == end_a);
    ASSERT(mc_eval(0, T2 + 1000000) == end_a);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N12 — node state is per instance                                   */
/* ------------------------------------------------------------------ */

static int test_n12_isolation(void) {
    show_node_t a;
    show_node_t b;
    ASSERT(init_one_axis(&a) == 0);
    ASSERT(init_one_axis(&b) == 0);

    const int64_t T = kT0;
    const int64_t local = T - SHOW_SYNC_LEAD_US;
    mc_sync_t s = make_sync(T, 10000, 3, 1);
    ASSERT(show_node_sync(&a, &s, local) == 0);
    ASSERT(show_node_sync(&b, &s, local) == 0);

    mc_segment_t seg = segment_um(1000000, 0);
    ASSERT(show_node_motion(&b, mc_position_field(0), 1, &seg, local) == 0);
    ASSERT(b.pending_count[0] == 1);

    /* A never received its frame and faults at its window start. */
    show_chunk_t chunk;
    ASSERT(show_node_tick(&a, T, &chunk) == -1);
    ASSERT((a.fault & MC_STATUS_FAULT_UNDERRUN) != 0);

    /* B's position ring, sync and fault flags are untouched. */
    ASSERT(b.fault == 0);
    ASSERT(b.pending_count[0] == 1);
    ASSERT(b.synced == 1);
    ASSERT(b.window_start_us == T);
    /* The trajectory core is one process-global four-axis set (SYS1), so
     * cross-board motion isolation is a firmware property (one MCU per
     * board), not something one host process can run. */
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N13 — master stop keeps the position; a reset needs a new frame    */
/* ------------------------------------------------------------------ */

static int test_n13_master_stop_and_reset(void) {
    default_calibration();
    show_node_t node;
    ASSERT(init_one_axis(&node) == 0);

    const int64_t T = kT0;
    const int64_t local_sync = T - SHOW_SYNC_LEAD_US;
    mc_sync_t s = make_sync(T, 10000, 40, 7);          /* 400 ms window */
    ASSERT(show_node_sync(&node, &s, local_sync) == 0);
    mc_segment_t a = segment_um(1000000, 15000);
    ASSERT(show_node_motion(&node, mc_position_field(0), 7, &a,
                            local_sync) == 0);

    int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    int chunks = 0;
    ASSERT(pump(&node, local_sync, T + 40000, total, &chunks) == 0);
    /* The lookahead fills past the pumped time; the step total must match the
     * chunk end the node actually reached. */
    const int64_t reached_us = node.last_tick_us - T;
    ASSERT(reached_us > 0 && reached_us % SHOW_CHUNK_US == 0);
    ASSERT(chunks == reached_us / SHOW_CHUNK_US);
    ASSERT(total[0] == step_target(0, &a, reached_us) - step_target(0, &a, 0));

    /* The master stops.  Production holds the commanded position: no chunk,
     * no step, and the report is latched on every later poll. */
    show_chunk_t chunk;
    ASSERT(show_node_tick(&node, local_sync + SHOW_SYNC_TIMEOUT_US + 1,
                          &chunk) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_SYNC_LOST) != 0);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
    ASSERT(node.last_tick_us == T + reached_us);
    ASSERT(show_node_tick(&node, local_sync + SHOW_SYNC_TIMEOUT_US + 2001,
                          &chunk) == -1);
    ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
    ASSERT(node.last_tick_us == T + reached_us);

    /* Reset drops the timeline but keeps the POSMAP, and no motion resumes
     * without a new segment. */
    show_node_reset(&node);
    ASSERT(node.positions_valid == 1);
    ASSERT(node.position[0] == 0);
    ASSERT(node.pending_count[0] == 0 && node.active[0] == 0);
    ASSERT(node.synced == 0);
    ASSERT(show_node_tick(&node, T + 60000000, &chunk) == 0);

    const int64_t T2 = T + 2000000;
    mc_sync_t s2 = make_sync(T2, 10000, 3, 1);
    ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t resume = segment_um(1200000, 0);
    ASSERT(show_node_motion(&node, mc_position_field(0), 1, &resume,
                            T2 - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(show_node_tick(&node, T2, &chunk) == 1);
    /* Absolute p0 seeds the step counter: the first chunk is zero, not the
     * 1.2 m jump that a stale step position would command (and which
     * mc_step_chunk would refuse as CHUNK anyway). */
    ASSERT(chunk.steps[0] == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  N14 — property: random dropouts, then an absolute restart          */
/* ------------------------------------------------------------------ */

uint32_t g_xs_state;

uint32_t xorshift32(void) {
    uint32_t x = g_xs_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_xs_state = x;
    return x;
}

static int test_n14_dropout_property(void) {
    const uint32_t seed = 0x12345678u;
    g_xs_state = seed;

    for (int k = 0; k < 1000; ++k) {
        default_calibration();
        show_node_t node;
        if (init_one_axis(&node) != 0) return 1;

        const int64_t T = kT0;
        const int64_t local = T - SHOW_SYNC_LEAD_US;
        mc_sync_t s = make_sync(T, 10000, 3, 1);
        ASSERT(show_node_sync(&node, &s, local) == 0);

        mc_segment_t a = segment_um(1000000, 15000);
        const int drop = (int)(xorshift32() % 5);   /* 0 = frame dropped */
        show_chunk_t chunk;

        if (drop != 0) {
            ASSERT(show_node_motion(&node, mc_position_field(0), 1, &a,
                                    local) == 0);
            int32_t total[MC_AXES_PER_NODE] = {0, 0, 0, 0};
            int chunks = 0;
            ASSERT(pump(&node, T, T + kWinUs, total, &chunks) == 0);
            ASSERT(chunks == kWinUs / SHOW_CHUNK_US);
            /* Every chunk stayed inside the per-chunk limit (pump) and the
             * total is exactly the authored movement. */
            const int32_t want =
                step_target(0, &a, kWinUs) - step_target(0, &a, 0);
            if (total[0] != want) {
                fprintf(stderr,
                        "N14 seed=0x%08X case=%d drop=%d total=%d want=%d\n",
                        (unsigned)seed, k, drop, (int)total[0], (int)want);
                return 1;
            }
        } else {
            ASSERT(show_node_tick(&node, T, &chunk) == -1);
            ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
            ASSERT(chunk.mask == 0 && chunk.steps[0] == 0);
        }

        /* The following good window is a fresh absolute take: `p0` is
         * restored from the frame, not carried from the dropped one. */
        const int64_t T2 = T + kWinUs;
        show_node_reset(&node);
        mc_sync_t s2 = make_sync(T2, 10000, 3, 2);
        ASSERT(show_node_sync(&node, &s2, T2 - SHOW_SYNC_LEAD_US) == 0);
        const int32_t p_new = 800000 + (int32_t)(xorshift32() % 400000);
        mc_segment_t b = segment_um(p_new, 15000);
        ASSERT(show_node_motion(&node, mc_position_field(0), 2, &b,
                                T2 - SHOW_SYNC_LEAD_US) == 0);
        ASSERT(show_node_tick(&node, T2, &chunk) == 1);
        ASSERT(mc_eval(0, T2) == mc_code_to_um(b.p0));
        ASSERT(chunk.steps[0] ==
               step_target(0, &b, 2000) - step_target(0, &b, 0));
        ASSERT(abs_i32(chunk.steps[0]) <= MC_MAX_STEPS_PER_CHUNK);
        const int32_t p_end = mc_eval(0, T2 + kWinUs);
        if (p_end < 0 || p_end > 2000000) {
            fprintf(stderr,
                    "N14 seed=0x%08X case=%d drop=%d p_end=%d\n",
                    (unsigned)seed, k, drop, (int)p_end);
            return 1;
        }
    }
    return 0;
}

}  // namespace

static int reg_n1 = add_test("N1", test_n1_timeline_not_arrival);
static int reg_n2 = add_test("N2", test_n2_missing_segment);
static int reg_n3 = add_test("N3", test_n3_reanchor);
static int reg_n4 = add_test("N4", test_n4_queue_empty_fault);
static int reg_n5 = add_test("N5", test_n5_out_of_range);
static int reg_n6 = add_test("N6", test_n6_clock_in_node);
static int reg_n7 = add_test("N7", test_n7_sync_timeout);
static int reg_n8 = add_test("N8", test_n8_fault_paths);
static int reg_n10 = add_test("N10", test_n10_foreign_motor);
static int reg_n11 = add_test("N11", test_n11_following_error);
static int reg_n12 = add_test("N12", test_n12_isolation);
static int reg_n13 = add_test("N13", test_n13_master_stop_and_reset);
static int reg_n14 = add_test("N14", test_n14_dropout_property);
