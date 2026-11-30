#include "playback_core.h"

namespace playback_core {

namespace {

void reset_miss(Machine* m) {
    show_miss_init(&m->miss, 0);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) m->rx[i] = 0;
    m->group_started = false;
}

void fail(Machine* m, const Ops& ops) {
    ops.abort_all(ops.ctx);
    const uint8_t node_fault = ops.node_fault(ops.ctx);
    m->fault = node_fault != 0 ? node_fault : MC_STATUS_FAULT_UNDERRUN;
    m->faulted = true;
    m->active = false;
}

void send_miss(Machine* m, const Ops& ops) {
    show_miss_t tmp = m->miss;
    uint8_t out[8];
    // finalize_group adds all SHOW_MISS_TAGS, so this pack cannot fail.
    show_miss_pack(&tmp, out);
    if (ops.send_miss(ops.ctx, out)) {
        m->miss = tmp;  // commit only when the frame left the node
    }
}

void finalize_group(Machine* m, const Ops& ops) {
    show_miss_finalize(&m->miss, m->rx, m->position);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) m->rx[i] = 0;
    send_miss(m, ops);
}

void refresh_depth(Machine* m, const Ops& ops) {
    const uint16_t n = ops.node_pending_sum(ops.ctx);
    m->depth = (uint8_t)(n > 255 ? 255 : n);
    m->seq = ops.node_sync_seq(ops.ctx);
}

}  // namespace

void begin(Machine* m, const Ops& ops) {
    ops.node_init(ops.ctx);
    m->active = false;
    m->faulted = false;
    m->fault = 0;
    m->depth = 0;
    m->seq = 0;
    reset_miss(m);
}

void stop(Machine* m, const Ops& ops) {
    ops.abort_all(ops.ctx);
    ops.node_reset(ops.ctx);
    m->active = false;
    m->faulted = false;
    m->fault = 0;
    m->depth = 0;
    reset_miss(m);
}

void set_posmap(Machine* m, const Ops& ops, const mc_posmap_t* map) {
    ops.node_set_posmap(ops.ctx, map);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) m->position[i] = map->position[i];
}

void on_sync(Machine* m, const Ops& ops, const mc_sync_t* sync) {
    if (m->faulted) return;
    if (ops.node_sync(ops.ctx, sync, ops.now_us(ops.ctx)) != 0) fail(m, ops);
}

void on_motion(Machine* m, const Ops& ops, int field, uint8_t tag,
               const mc_segment_t* seg) {
    if (m->faulted) return;
    ops.sine_stop(ops.ctx);  // the show owns the axes; drop a bench sine
    const int motor = ops.motor_for_field(ops.ctx, field);
    if (motor < 0) return;
    if (!ops.axis_enabled(ops.ctx, (uint8_t)motor)) {
        ops.set_axis_enabled(ops.ctx, (uint8_t)motor, true);
    }
    if (tag == 0) {
        if (m->group_started) {
            finalize_group(m, ops);
        } else {
            m->group_started = true;  // mid-take join: drop the partial group
            for (int i = 0; i < MC_AXES_PER_NODE; ++i) m->rx[i] = 0;
        }
    }
    m->rx[motor] |= (uint8_t)(1u << (tag & 7));
    if (ops.node_motion_motor(ops.ctx, motor, tag, seg, ops.now_us(ops.ctx)) !=
        0) {
        fail(m, ops);
    }
}

void poll(Machine* m, const Ops& ops) {
    if (m->faulted) return;
    // The queue is filled to SHOW_LOOKAHEAD_US; each call emits one chunk, so
    // a late loop iteration catches up without a gap.
    for (;;) {
        show_chunk_t chunk;
        const int rc = ops.node_tick(ops.ctx, &chunk);
        if (rc < 0) {
            fail(m, ops);
            return;
        }
        if (rc == 0) break;
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            if ((chunk.mask & (uint8_t)(1u << i)) == 0) continue;
            if (!ops.axis_enabled(ops.ctx, (uint8_t)i)) {
                ops.set_axis_enabled(ops.ctx, (uint8_t)i, true);
            }
            if (ops.timed_chunk(ops.ctx, (uint8_t)i, chunk.steps[i],
                                chunk.ticks) != 0) {
                fail(m, ops);
                return;
            }
        }
        m->active = true;
        refresh_depth(m, ops);
    }
    refresh_depth(m, ops);
}

bool active(const Machine& m) {
    return m.active && !m.faulted;
}

uint8_t fault_flags(const Machine& m) {
    return m.faulted ? m.fault : 0;
}

uint8_t buffer_depth(const Machine& m) {
    return m.depth;
}

uint8_t last_seq(const Machine& m) {
    return m.seq;
}

}  // namespace playback_core
