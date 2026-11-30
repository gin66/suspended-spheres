#include "playback.h"

#include <Arduino.h>
#include <pico/stdlib.h>

#include "can_node.h"
#include "playback_core.h"
#include "show_core/show_core.h"
#include "sine.h"
#include "stepper_axes.h"

// Hardware binding for the node show path. The group/miss bookkeeping and the
// chunk policy live in lib/playback_core; this file owns the show_node_t and
// the CAN/stepper calls.

namespace playback {
namespace {

show_node_t s_node;
playback_core::Machine s_machine;

void op_node_init(void*) { show_node_init(&s_node); }
void op_node_reset(void*) { show_node_reset(&s_node); }
int op_node_set_posmap(void*, const mc_posmap_t* map) {
    return show_node_set_posmap(&s_node, map);
}
int op_node_sync(void*, const mc_sync_t* sync, int64_t local_us) {
    return show_node_sync(&s_node, sync, local_us);
}
int op_node_motion_motor(void*, int motor, uint8_t tag, const mc_segment_t* seg,
                         int64_t local_us) {
    return show_node_motion_motor(&s_node, motor, tag, seg, local_us);
}
int op_node_tick(void*, show_chunk_t* out) {
    return show_node_tick(&s_node, time_us_64(), out);
}
uint16_t op_node_pending_sum(void*) {
    int n = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) n += s_node.pending_count[i];
    return (uint16_t)n;
}
uint8_t op_node_sync_seq(void*) { return s_node.sync_seq; }
uint8_t op_node_fault(void*) { return (uint8_t)s_node.fault; }

void op_abort_all(void*) { stepper_axes::abortAll(); }
void op_sine_stop(void*) { sine::stop(); }
int op_motor_for_field(void*, int field) {
    return can_node::motor_for_field(field);
}
bool op_axis_enabled(void*, uint8_t axis) {
    return stepper_axes::isAxisEnabled(axis);
}
void op_set_axis_enabled(void*, uint8_t axis, bool enable) {
    stepper_axes::setAxisEnabled(axis, enable);
}
int op_timed_chunk(void*, uint8_t axis, int16_t steps, uint16_t ticks) {
    return stepper_axes::timedChunk(axis, steps, ticks);
}
bool op_send_miss(void*, const uint8_t out[8]) {
    const int bid = can_node::assigned_board_id();
    if (bid < 0) return false;
    const int id = mc_id_make(bid, MC_TYPE_MISS);
    if (id < 0) return false;
    return can_node::send((uint16_t)id, out, 8);
}
int64_t op_now_us(void*) { return time_us_64(); }

const playback_core::Ops& ops() {
    static const playback_core::Ops s_ops = [] {
        playback_core::Ops o = {};
        o.ctx = nullptr;
        o.node_init = op_node_init;
        o.node_reset = op_node_reset;
        o.node_set_posmap = op_node_set_posmap;
        o.node_sync = op_node_sync;
        o.node_motion_motor = op_node_motion_motor;
        o.node_tick = op_node_tick;
        o.node_pending_sum = op_node_pending_sum;
        o.node_sync_seq = op_node_sync_seq;
        o.node_fault = op_node_fault;
        o.abort_all = op_abort_all;
        o.sine_stop = op_sine_stop;
        o.motor_for_field = op_motor_for_field;
        o.axis_enabled = op_axis_enabled;
        o.set_axis_enabled = op_set_axis_enabled;
        o.timed_chunk = op_timed_chunk;
        o.send_miss = op_send_miss;
        o.now_us = op_now_us;
        return o;
    }();
    return s_ops;
}

}  // namespace

void begin() {
    playback_core::begin(&s_machine, ops());
}

void stop() {
    playback_core::stop(&s_machine, ops());
}

void on_sync(const mc_sync_t& sync) {
    playback_core::on_sync(&s_machine, ops(), &sync);
}

void set_posmap(const mc_posmap_t& map) {
    playback_core::set_posmap(&s_machine, ops(), &map);
}

void on_motion(int field, uint8_t tag, const mc_segment_t& seg) {
    playback_core::on_motion(&s_machine, ops(), field, tag, &seg);
}

void poll() {
    playback_core::poll(&s_machine, ops());
}

bool active() { return playback_core::active(s_machine); }
uint8_t fault_flags() { return playback_core::fault_flags(s_machine); }
uint8_t buffer_depth() { return playback_core::buffer_depth(s_machine); }
uint8_t last_seq() { return playback_core::last_seq(s_machine); }

}  // namespace playback
