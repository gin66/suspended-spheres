/* test_playback_core.cpp — node show-playback policy over a fake Ops. */

#include "assert.h"
#include "playback_core.h"
#include "test_list.h"

using playback_core::Machine;

namespace {

struct Fake {
    int init_calls = 0;
    int reset_calls = 0;
    int posmap_calls = 0;
    int sync_calls = 0;
    int motion_calls = 0;
    int tick_calls = 0;
    int64_t now = 777;

    int node_sync_rc = 0;
    int node_motion_rc = 0;
    uint8_t node_fault = 0;
    uint16_t pending_sum = 0;
    uint8_t sync_seq = 0;

    int ticks[8] = {0};
    int tick_count = 0;
    int tick_index = 0;
    show_chunk_t chunk = {};
    int timed_rc = 0;
    int timed_calls = 0;
    int16_t timed_steps = 0;
    uint16_t timed_ticks = 0;

    bool enabled[MC_AXES_PER_NODE] = {false, false, false, false};
    int enable_calls = 0;
    int abort_calls = 0;
    int sine_stops = 0;
    int motor = -1;
    bool send_ok = true;
    int send_calls = 0;
    uint8_t last_out[8] = {};
};

void o_init(void* c) { ++static_cast<Fake*>(c)->init_calls; }
void o_reset(void* c) { ++static_cast<Fake*>(c)->reset_calls; }
int o_posmap(void* c, const mc_posmap_t*) {
    ++static_cast<Fake*>(c)->posmap_calls;
    return 0;
}
int o_sync(void* c, const mc_sync_t*, int64_t) {
    Fake* f = static_cast<Fake*>(c);
    ++f->sync_calls;
    return f->node_sync_rc;
}
int o_motion(void* c, int, uint8_t, const mc_segment_t*, int64_t) {
    Fake* f = static_cast<Fake*>(c);
    ++f->motion_calls;
    return f->node_motion_rc;
}
int o_tick(void* c, show_chunk_t* out) {
    Fake* f = static_cast<Fake*>(c);
    ++f->tick_calls;
    *out = f->chunk;
    if (f->tick_index < f->tick_count) {
        return f->ticks[f->tick_index++];
    }
    return 0;
}
uint16_t o_pending(void* c) { return static_cast<Fake*>(c)->pending_sum; }
uint8_t o_seq(void* c) { return static_cast<Fake*>(c)->sync_seq; }
uint8_t o_fault(void* c) { return static_cast<Fake*>(c)->node_fault; }
void o_abort(void* c) { ++static_cast<Fake*>(c)->abort_calls; }
void o_sine(void* c) { ++static_cast<Fake*>(c)->sine_stops; }
int o_motor(void* c, int) { return static_cast<Fake*>(c)->motor; }
bool o_enabled(void* c, uint8_t a) { return static_cast<Fake*>(c)->enabled[a]; }
void o_set_enabled(void* c, uint8_t a, bool e) {
    Fake* f = static_cast<Fake*>(c);
    f->enabled[a] = e;
    ++f->enable_calls;
}
int o_timed(void* c, uint8_t, int16_t steps, uint16_t ticks) {
    Fake* f = static_cast<Fake*>(c);
    ++f->timed_calls;
    f->timed_steps = steps;
    f->timed_ticks = ticks;
    return f->timed_rc;
}
bool o_send(void* c, const uint8_t out[8]) {
    Fake* f = static_cast<Fake*>(c);
    ++f->send_calls;
    for (int i = 0; i < 8; ++i) f->last_out[i] = out[i];
    return f->send_ok;
}
int64_t o_now(void* c) { return static_cast<Fake*>(c)->now; }

playback_core::Ops make_ops(Fake* f) {
    playback_core::Ops o = {};
    o.ctx = f;
    o.node_init = o_init;
    o.node_reset = o_reset;
    o.node_set_posmap = o_posmap;
    o.node_sync = o_sync;
    o.node_motion_motor = o_motion;
    o.node_tick = o_tick;
    o.node_pending_sum = o_pending;
    o.node_sync_seq = o_seq;
    o.node_fault = o_fault;
    o.abort_all = o_abort;
    o.sine_stop = o_sine;
    o.motor_for_field = o_motor;
    o.axis_enabled = o_enabled;
    o.set_axis_enabled = o_set_enabled;
    o.timed_chunk = o_timed;
    o.send_miss = o_send;
    o.now_us = o_now;
    return o;
}

mc_segment_t seg() {
    mc_segment_t s = {};
    return s;
}

}  // namespace

static int test_begin_and_stop(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.faulted = true;
    m.depth = 9;
    m.seq = 9;

    playback_core::begin(&m, ops);
    ASSERT(f.init_calls == 1);
    ASSERT(!m.active);
    ASSERT(!m.faulted);
    ASSERT(m.depth == 0);
    ASSERT(m.seq == 0);
    ASSERT(!m.group_started);

    m.active = true;
    playback_core::stop(&m, ops);
    ASSERT(f.abort_calls == 1);
    ASSERT(f.reset_calls == 1);
    ASSERT(!m.active);
    ASSERT(m.depth == 0);
    return 0;
}

static int test_set_posmap(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_posmap_t map = {};
    map.position[0] = 3;
    map.position[1] = MC_POS_UNASSIGNED;
    map.position[2] = 7;
    map.position[3] = MC_POS_UNASSIGNED;
    playback_core::set_posmap(&m, ops, &map);
    ASSERT(f.posmap_calls == 1);
    ASSERT(m.position[0] == 3);
    ASSERT(m.position[1] == MC_POS_UNASSIGNED);
    ASSERT(m.position[2] == 7);
    return 0;
}

static int test_on_sync(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_sync_t sync = {};

    playback_core::on_sync(&m, ops, &sync);
    ASSERT(f.sync_calls == 1);

    f.node_sync_rc = -1;
    playback_core::on_sync(&m, ops, &sync);
    ASSERT(m.faulted);
    ASSERT(f.abort_calls == 1);
    ASSERT(m.fault == MC_STATUS_FAULT_UNDERRUN);

    m.faulted = false;
    f.node_fault = 0x20;
    playback_core::on_sync(&m, ops, &sync);
    ASSERT(m.fault == 0x20);

    f.sync_calls = 0;
    playback_core::on_sync(&m, ops, &sync);  // faulted: no call
    ASSERT(f.sync_calls == 0);
    return 0;
}

static int test_on_motion_ignores_unowned_field(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_segment_t s = seg();
    f.motor = -1;

    playback_core::on_motion(&m, ops, 9, 0, &s);
    ASSERT(f.sine_stops == 1);
    ASSERT(f.motion_calls == 0);
    ASSERT(!m.group_started);
    return 0;
}

static int test_on_motion_group_and_enable(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_segment_t s = seg();
    f.motor = 1;

    playback_core::on_motion(&m, ops, 9, 3, &s);
    ASSERT(f.enable_calls == 1);
    ASSERT(f.enabled[1]);
    ASSERT(!m.group_started);       // tag 3 is not the group start
    ASSERT(m.rx[1] == (1u << 3));
    ASSERT(f.motion_calls == 1);

    // Tag 0 starts the group; the axis is already enabled.
    playback_core::on_motion(&m, ops, 9, 0, &s);
    ASSERT(m.group_started);
    ASSERT(f.enable_calls == 1);
    // Starting the group clears the partial rx bits, then tag 0 is recorded.
    ASSERT(m.rx[1] == 1u);

    // The next tag 0 finalizes the group. With unassigned positions the
    // finalize marks every tag received, so the report is due.
    playback_core::on_motion(&m, ops, 9, 0, &s);
    ASSERT(f.send_calls == 1);
    ASSERT(m.miss.group == 1);
    ASSERT(m.rx[1] == 1u);
    return 0;
}

static int test_send_miss_failure_does_not_commit(void) {
    Fake f;
    f.send_ok = false;
    f.motor = 0;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_segment_t s = seg();

    playback_core::on_motion(&m, ops, 0, 0, &s);  // start group
    playback_core::on_motion(&m, ops, 0, 0, &s);  // finalize + send (fails)
    ASSERT(f.send_calls == 1);
    ASSERT(m.miss.group == 0);  // not committed
    return 0;
}

static int test_on_motion_faults_the_engine(void) {
    Fake f;
    f.motor = 0;
    f.node_motion_rc = -1;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    mc_segment_t s = seg();

    playback_core::on_motion(&m, ops, 0, 0, &s);
    ASSERT(m.faulted);
    ASSERT(!m.active);
    ASSERT(f.abort_calls == 1);
    ASSERT(m.fault == MC_STATUS_FAULT_UNDERRUN);
    return 0;
}

static int test_poll_faulted_noop(void) {
    Fake f;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    m.faulted = true;
    playback_core::poll(&m, ops);
    ASSERT(f.tick_calls == 0);
    return 0;
}

static int test_poll_tick_fault(void) {
    Fake f;
    f.ticks[0] = -1;
    f.tick_count = 1;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    playback_core::poll(&m, ops);
    ASSERT(m.faulted);
    ASSERT(f.abort_calls == 1);
    return 0;
}

static int test_poll_applies_chunk(void) {
    Fake f;
    f.ticks[0] = 1;
    f.tick_count = 1;
    f.pending_sum = 300;
    f.sync_seq = 42;
    f.chunk.mask = 0x05;  // axes 0 and 2
    f.chunk.steps[0] = 12;
    f.chunk.steps[2] = -7;
    f.chunk.ticks = 3200;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;

    playback_core::poll(&m, ops);
    ASSERT(m.active);
    ASSERT(f.timed_calls == 2);   // axes 0 and 2
    // Axis 0 had to be enabled; axis 2 masked in too.
    ASSERT(f.enable_calls == 2);
    ASSERT(f.timed_ticks == 3200);
    ASSERT(m.depth == 255);       // clamped
    ASSERT(m.seq == 42);
    return 0;
}

static int test_poll_enabled_axis_not_reenabled(void) {
    Fake f;
    f.ticks[0] = 1;
    f.tick_count = 1;
    f.pending_sum = 7;
    f.chunk.mask = 0x01;
    f.enabled[0] = true;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;

    playback_core::poll(&m, ops);
    ASSERT(f.enable_calls == 0);
    ASSERT(m.depth == 7);
    return 0;
}

static int test_poll_empty_chunk(void) {
    Fake f;
    f.ticks[0] = 1;
    f.tick_count = 1;
    f.chunk.mask = 0;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;

    playback_core::poll(&m, ops);
    ASSERT(m.active);
    ASSERT(f.timed_calls == 0);
    return 0;
}

static int test_poll_timed_chunk_fault(void) {
    Fake f;
    f.ticks[0] = 1;
    f.tick_count = 1;
    f.chunk.mask = 0x01;
    f.timed_rc = -3;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;

    playback_core::poll(&m, ops);
    ASSERT(m.faulted);
    ASSERT(!m.active);
    ASSERT(f.abort_calls == 1);
    return 0;
}

static int test_on_motion_faulted_noop(void) {
    Fake f;
    f.motor = 0;
    const playback_core::Ops ops = make_ops(&f);
    Machine m;
    m.faulted = true;
    mc_segment_t s = seg();
    playback_core::on_motion(&m, ops, 0, 0, &s);
    ASSERT(f.sine_stops == 0);
    ASSERT(f.motion_calls == 0);
    return 0;
}

static int test_accessors(void) {
    Machine idle;
    ASSERT(!playback_core::active(idle));

    Machine m;
    m.active = true;
    m.fault = 0x10;
    m.depth = 5;
    m.seq = 6;
    ASSERT(playback_core::active(m));
    ASSERT(playback_core::fault_flags(m) == 0);
    ASSERT(playback_core::buffer_depth(m) == 5);
    ASSERT(playback_core::last_seq(m) == 6);
    m.faulted = true;
    ASSERT(!playback_core::active(m));
    ASSERT(playback_core::fault_flags(m) == 0x10);
    return 0;
}

static int reg_pb1 = add_test("PB1", test_begin_and_stop);
static int reg_pb2 = add_test("PB2", test_set_posmap);
static int reg_pb3 = add_test("PB3", test_on_sync);
static int reg_pb4 = add_test("PB4", test_on_motion_ignores_unowned_field);
static int reg_pb5 = add_test("PB5", test_on_motion_group_and_enable);
static int reg_pb6 = add_test("PB6", test_send_miss_failure_does_not_commit);
static int reg_pb7 = add_test("PB7", test_on_motion_faults_the_engine);
static int reg_pb8 = add_test("PB8", test_poll_faulted_noop);
static int reg_pb9 = add_test("PB9", test_poll_tick_fault);
static int reg_pb10 = add_test("PB10", test_poll_applies_chunk);
static int reg_pb11 = add_test("PB11", test_poll_enabled_axis_not_reenabled);
static int reg_pb12 = add_test("PB12", test_poll_empty_chunk);
static int reg_pb13 = add_test("PB13", test_poll_timed_chunk_fault);
static int reg_pb14 = add_test("PB14", test_accessors);
static int reg_pb15 = add_test("PB15", test_on_motion_faulted_noop);
