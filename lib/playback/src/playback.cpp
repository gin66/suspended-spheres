#include "playback.h"

#include "playback_bsp.h"
#include "show_core/show_core.h"

namespace playback {

/* Global geometry; the panel's PARAM/GEOMETRY updates these.  The defaults
 * are the identity mapping (scale 1, no offset) until the panel's
 * PARAM/GEOMETRY arrives on assign or after a span.  The take extent is the
 * panel's PARAM/TAKE for the loaded show; 0 means "not reported". */
static uint16_t s_top_0p1mm = 0;
static uint16_t s_l_min_0p1mm = 20000;
static uint32_t s_take_max_um = 0;

namespace {

show_node_t s_node;
bool s_active = false;
bool s_faulted = false;
bool s_group_started = false;
uint8_t s_fault = 0;
uint8_t s_fail_where = 0;
uint8_t s_fail_node = 0;
uint16_t s_fail_pending[MC_AXES_PER_NODE] = {0, 0, 0, 0};
int s_fail_code = 0;
uint8_t s_fail_axis = 0;
int16_t s_fail_steps = 0;
uint16_t s_fail_ticks = 0;
/* moveTimed QueueFull (1) and MoveBusy (7): the chunk stays here and the
 * next poll retries it. Any other non-zero code is a hard rejection. */
bool s_chunk_held = false;
show_chunk_t s_held_chunk;
uint8_t s_held_axis = 0;
uint8_t s_depth = 0;
uint8_t s_seq = 0;
uint8_t s_rx[MC_AXES_PER_NODE] = {0, 0, 0, 0};
uint8_t s_position[MC_AXES_PER_NODE] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                                        MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
/* Rolling-tag group report. A new tag 0 starts a group; the first tag 0
 * frame that arrives after the group has seen tag 7 finalizes it — one
 * finalize per 8-window cycle, not per tag-0 frame: a window carries one
 * frame per axis, so window 0 delivers several tag-0 frames and only the
 * wrap of an axis that has seen tag 7 opens the next group (todo/34).
 * The group counter resets on STOP. */
show_miss_t s_miss;

/* An axis that has already received tag 7 has wrapped its rolling tag
 * sequence: the next tag-0 frame opens a new group. */
bool group_seen_tag7() {
    uint8_t or_all = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) or_all |= s_rx[i];
    return (or_all & (uint8_t)(1u << (SHOW_MISS_TAGS - 1))) != 0;
}

void reset_miss() {
    show_miss_init(&s_miss, 0);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
    s_group_started = false;
}

void fail(uint8_t where) {
    /* A lost frame/master is not an emergency stop: decelerate within the
     * configured limit and keep the position reference (FR-MOT-015,
     * NFR-REL-006). */
    s_fail_where = where;
    s_fail_node = (uint8_t)s_node.fault;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        s_fail_pending[i] = s_node.pending_count[i];
    }
    playback_bsp::ops().decelerate_all();
    s_fault = s_node.fault != 0 ? (uint8_t)s_node.fault
                                : MC_STATUS_FAULT_UNDERRUN;
    s_faulted = true;
    s_active = false;
}

void send_miss() {
    show_miss_t tmp = s_miss;
    uint8_t out[8];
    // finalize_group adds all SHOW_MISS_TAGS, so this pack cannot fail.
    show_miss_pack(&tmp, out);
    if (playback_bsp::ops().send_miss(out)) {
        s_miss = tmp;  // commit only when the frame left the node
    }
}

void finalize_group() {
    show_miss_finalize(&s_miss, s_rx, s_position);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
    send_miss();
}

void refresh_depth() {
    int n = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) n += s_node.pending_count[i];
    s_depth = (uint8_t)(n > 255 ? 255 : n);
    s_seq = s_node.sync_seq;
}

bool queue_busy(int code) { return code == 1 || code == 7; }

/* Queue `chunk` from axis `from` onward. A full stepper queue keeps the
 * chunk and returns false without faulting. A hard rejection faults and
 * returns false. */
bool enqueue_chunk(const show_chunk_t& chunk, int from) {
    for (int i = from; i < MC_AXES_PER_NODE; ++i) {
        if ((chunk.mask & (uint8_t)(1u << i)) == 0) continue;
        if (!playback_bsp::ops().axis_enabled((uint8_t)i)) {
            playback_bsp::ops().set_axis_enabled((uint8_t)i, true);
        }
        const int queued = playback_bsp::ops().timed_chunk(
            (uint8_t)i, chunk.steps[i], chunk.ticks);
        if (queue_busy(queued)) {
            s_chunk_held = true;
            s_held_chunk = chunk;
            s_held_axis = (uint8_t)i;
            return false;
        }
        if (queued != 0) {
            s_fail_code = queued;
            s_fail_axis = (uint8_t)i;
            s_fail_steps = chunk.steps[i];
            s_fail_ticks = chunk.ticks;
            s_chunk_held = false;
            fail(4);
            return false;
        }
    }
    s_chunk_held = false;
    s_active = true;
    return true;
}

}  // namespace

void begin() {
    show_node_init(&s_node);
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_fail_where = 0;
    s_fail_node = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_fail_pending[i] = 0;
    s_fail_code = 0;
    s_fail_axis = 0;
    s_fail_steps = 0;
    s_fail_ticks = 0;
    s_chunk_held = false;
    s_depth = 0;
    s_seq = 0;
    reset_miss();
    /* The power-on defaults: the panel re-sends geometry and the take extent
     * after a reboot (RAM-only, whitepaper §4.5), so a fresh engine never
     * maps through a previous boot's values. */
    s_top_0p1mm = 0;
    s_l_min_0p1mm = 20000;
    s_take_max_um = 0;
}

void stop() {
    /* FR-MOT-015: an operational stop decelerates within the configured
     * limit and keeps the position reference; no re-home. */
    playback_bsp::ops().decelerate_all();
    show_node_reset(&s_node);
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_fail_where = 0;
    s_fail_node = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_fail_pending[i] = 0;
    s_fail_code = 0;
    s_fail_axis = 0;
    s_fail_steps = 0;
    s_fail_ticks = 0;
    s_chunk_held = false;
    s_depth = 0;
    reset_miss();
}

void on_sync(const mc_sync_t& sync) {
    if (s_faulted) return;
    if (show_node_sync(&s_node, &sync, playback_bsp::ops().now_us()) != 0) {
        fail(1);
    }
}

void set_geometry(uint16_t top_margin_0p1mm, uint16_t l_min_0p1mm) {
    s_top_0p1mm = top_margin_0p1mm;
    s_l_min_0p1mm = l_min_0p1mm;
}

void set_take_extent(uint32_t take_max_um) {
    s_take_max_um = take_max_um;
}

bool motor_assigned(uint8_t motor) {
    return motor < MC_AXES_PER_NODE &&
           s_position[motor] != MC_POS_UNASSIGNED;
}

void set_posmap(const mc_posmap_t& map) {
    show_node_set_posmap(&s_node, &map);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_position[i] = map.position[i];
}

void on_motion(int field, uint8_t tag, const mc_segment_t& seg) {
    if (s_faulted) return;
    playback_bsp::ops().sine_stop();  // the show owns the axes
    const int motor = playback_bsp::ops().motor_for_field(field);
    if (motor < 0) return;
    if (!playback_bsp::ops().axis_enabled((uint8_t)motor)) {
        playback_bsp::ops().set_axis_enabled((uint8_t)motor, true);
    }
    if (tag == 0) {
        if (!s_group_started) {
            s_group_started = true;  // mid-take join: drop the partial group
            for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
        } else if (group_seen_tag7()) {
            /* This axis has wrapped 7 -> 0: the previous group is complete
             * and finalizes exactly once. The other axes' tag-0 frames of
             * the same window must not finalize again — every spurious
             * finalize packed a single-axis mask, reported a miss that did
             * not exist, and its resend (tag-0 frames included) finalized
             * again: the resend storm of todo/34. */
            finalize_group();  // packs, sends, clears rx
        }
    }
    s_rx[motor] |= (uint8_t)(1u << (tag & 7));
    /* HBP stays as authored; the take extent decides the mapping into the
     * physical stroke (FR-MOT-017, todo/41): a take that fits L_min plays
     * its authored millimetres, a larger one is scaled down, speeds
     * included.  Without a reported extent the legacy nominal-2000 mm
     * mapping applies. */
    mc_segment_t mapped = seg;
    if (s_take_max_um > 0) {
        mc_take_segment_to_physical(&mapped, s_l_min_0p1mm, s_take_max_um);
    } else {
        mc_hbp_segment_to_physical(&mapped, s_top_0p1mm, s_l_min_0p1mm);
    }
    if (show_node_motion_motor(&s_node, motor, tag, &mapped,
                               playback_bsp::ops().now_us()) != 0) {
        fail(2);
    }
}

void poll() {
    if (s_faulted) return;
    // A chunk the stepper queue refused last time goes out before any new one.
    if (s_chunk_held) {
        if (!enqueue_chunk(s_held_chunk, s_held_axis)) {
            refresh_depth();
            return;
        }
    }
    // The queue is filled to SHOW_LOOKAHEAD_US; each call emits one chunk, so
    // a late loop iteration catches up without a gap.
    for (;;) {
        show_chunk_t chunk;
        const int rc = show_node_tick(&s_node, playback_bsp::ops().now_us(),
                                      &chunk);
        if (rc < 0) {
            fail(3);
            return;
        }
        if (rc == 0) break;
        if (!enqueue_chunk(chunk, 0)) {
            refresh_depth();
            return;
        }
        refresh_depth();
    }
    refresh_depth();
}

bool active() {
    // fail() clears s_active, so a faulted engine is never active.
    return s_active;
}

uint8_t fault_flags() {
    return s_faulted ? s_fault : 0;
}

uint8_t buffer_depth() {
    return s_depth;
}

uint8_t last_seq() {
    return s_seq;
}

uint8_t fail_where() { return s_fail_where; }

uint8_t fail_node_flags() { return s_fail_node; }

uint16_t fail_pending(uint8_t motor) {
    if (motor >= MC_AXES_PER_NODE) return 0;
    return s_fail_pending[motor];
}

int fail_code() { return s_fail_code; }

uint8_t fail_axis() { return s_fail_axis; }

int16_t fail_steps() { return s_fail_steps; }

uint16_t fail_ticks() { return s_fail_ticks; }

}  // namespace playback
