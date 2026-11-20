#include "playback.h"

#include <Arduino.h>
#include <pico/stdlib.h>

#include "can_node.h"
#include "show_core/show_core.h"
#include "sine.h"
#include "stepper_axes.h"

namespace playback {
namespace {

show_node_t s_node;
bool s_active = false;
bool s_faulted = false;
uint8_t s_fault = 0;
uint8_t s_depth = 0;
uint8_t s_seq = 0;

/* Rolling-tag group report.  A new tag 0 starts a group; the next tag 0
 * finalizes it.  The group counter resets on STOP so it aligns with the
 * panel, which restarts its own count on start/resume. */
show_miss_t s_miss;
uint8_t s_rx[MC_AXES_PER_NODE] = {0, 0, 0, 0};
bool s_group_started = false;

void send_miss(void) {
    if (!show_miss_due(&s_miss)) return;
    const int bid = can_node::assigned_board_id();
    if (bid < 0) return;
    show_miss_t tmp = s_miss;
    uint8_t out[8];
    if (show_miss_pack(&tmp, out) != 0) return;
    if (can_node::send((uint16_t)mc_id_make(bid, MC_TYPE_MISS), out, 8))
        s_miss = tmp;   /* commit only when the frame left the node */
}

void finalize_group(void) {
    uint8_t received[MC_AXES_PER_NODE];
    for (uint8_t tag = 0; tag < SHOW_MISS_TAGS; ++tag) {
        for (int i = 0; i < MC_AXES_PER_NODE; ++i)
            received[i] = (uint8_t)((s_rx[i] >> tag) & 1u);
        show_miss_add(&s_miss, received, tag);
    }
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
    send_miss();
}

void reset_miss(void) {
    show_miss_init(&s_miss, 0);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
    s_group_started = false;
}

void fail(void) {
    stepper_axes::abortAll();
    s_fault = s_node.fault != 0 ? s_node.fault : MC_STATUS_FAULT_UNDERRUN;
    s_faulted = true;
    s_active = false;
}

void refresh_depth(void) {
    int n = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) n += s_node.pending_count[i];
    s_depth = (uint8_t)(n > 255 ? 255 : n);
    s_seq = s_node.sync_seq;
}

}  // namespace

void begin() {
    show_node_init(&s_node);
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_depth = 0;
    s_seq = 0;
    reset_miss();
}

void stop() {
    stepper_axes::abortAll();
    show_node_reset(&s_node);
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_depth = 0;
    reset_miss();
}

void on_sync(const mc_sync_t& sync) {
    if (s_faulted) return;
    if (show_node_sync(&s_node, &sync, time_us_64()) != 0) fail();
}

void on_motion(int field, uint8_t tag, const mc_segment_t& seg) {
    if (s_faulted) return;
    sine::stop();   /* the show owns the axes; drop a bench sine */
    /* The IRQ filter already resolved the position field to a local motor
     * with its POSMAP copy; use that resolution here too. */
    const int motor = can_node::motor_for_field(field);
    if (motor < 0) return;
    if (!stepper_axes::isAxisEnabled((uint8_t)motor)) {
        stepper_axes::setAxisEnabled((uint8_t)motor, true);
    }
    if (tag == 0) {
        if (s_group_started) {
            finalize_group();
        } else {
            s_group_started = true;   /* mid-take join: drop the partial group */
            for (int i = 0; i < MC_AXES_PER_NODE; ++i) s_rx[i] = 0;
        }
    }
    s_rx[motor] |= (uint8_t)(1u << (tag & 7));
    if (show_node_motion_motor(&s_node, motor, tag, &seg, time_us_64()) != 0) {
        fail();
        return;
    }
}

void poll() {
    if (s_faulted) return;
    /* The queue is filled to SHOW_LOOKAHEAD_US; each call emits one chunk,
     * so a late loop iteration catches up without a gap. */
    for (;;) {
        show_chunk_t chunk;
        const int rc = show_node_tick(&s_node, time_us_64(), &chunk);
        if (rc < 0) {
            fail();
            return;
        }
        if (rc == 0) break;
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            if ((chunk.mask & (uint8_t)(1u << i)) == 0) continue;
            if (!stepper_axes::isAxisEnabled((uint8_t)i)) {
                stepper_axes::setAxisEnabled((uint8_t)i, true);
            }
            if (stepper_axes::timedChunk((uint8_t)i, chunk.steps[i],
                                         chunk.ticks) != 0) {
                fail();
                return;
            }
        }
        s_active = true;
        refresh_depth();
    }
    refresh_depth();
}

bool active() { return s_active && !s_faulted; }
uint8_t fault_flags() { return s_faulted ? s_fault : 0; }
uint8_t buffer_depth() { return s_depth; }
uint8_t last_seq() { return s_seq; }

}  // namespace playback
