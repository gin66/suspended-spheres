/* test_sine_core.cpp — the pure bench-cosine sequencer. */

#include "assert.h"
#include "sine_core.h"
#include "test_list.h"

using sine_core::Machine;
using sine_core::StartResult;

namespace {

struct Fake {
    uint16_t micro[4] = {16, 16, 16, 16};
    bool ready = true;
    bool running = false;
    bool homing = false;
    bool playback = false;
    int32_t pos = 0;
    uint16_t span = 0;

    bool enabled = false;
    int enables = 0;
    int aborts = 0;

    int chunk_rc = 0;
    int chunks = 0;
    int16_t last_steps = 0;
    uint16_t last_ticks = 0;
};

uint16_t f_micro(void* c, uint8_t a) { return static_cast<Fake*>(c)->micro[a]; }
bool f_ready(void* c, uint8_t) { return static_cast<Fake*>(c)->ready; }
bool f_running(void* c, uint8_t) { return static_cast<Fake*>(c)->running; }
int32_t f_pos(void* c, uint8_t) { return static_cast<Fake*>(c)->pos; }
void f_enable(void* c, uint8_t, bool e) {
    Fake* f = static_cast<Fake*>(c);
    f->enabled = e;
    ++f->enables;
}
void f_abort(void* c) { ++static_cast<Fake*>(c)->aborts; }
int f_chunk(void* c, uint8_t, int16_t steps, uint16_t ticks) {
    Fake* f = static_cast<Fake*>(c);
    ++f->chunks;
    f->last_steps = steps;
    f->last_ticks = ticks;
    return f->chunk_rc;
}
bool f_homing(void* c) { return static_cast<Fake*>(c)->homing; }
uint16_t f_span(void* c, uint8_t) { return static_cast<Fake*>(c)->span; }
bool f_playback(void* c) { return static_cast<Fake*>(c)->playback; }

sine_core::Ops make_ops(Fake* f) {
    sine_core::Ops o = {};
    o.ctx = f;
    o.microsteps = f_micro;
    o.driver_ready = f_ready;
    o.axis_running = f_running;
    o.axis_position = f_pos;
    o.set_axis_enabled = f_enable;
    o.abort_all = f_abort;
    o.timed_chunk = f_chunk;
    o.homing_busy = f_homing;
    o.span_turns = f_span;
    o.playback_active = f_playback;
    return o;
}

StartResult try_start(Machine* m, const sine_core::Ops& ops) {
    return sine_core::start(m, ops, 0, 10, 2000, 80, -1, 1);
}

}  // namespace

static int test_init(void) {
    Machine m;
    m.active = true;
    m.faulted = true;
    m.done = true;
    m.axis = 2;
    m.chunk_index = 5;
    m.chunk_total = 9;
    sine_core::init(&m);
    ASSERT(!m.active);
    ASSERT(!m.faulted);
    ASSERT(!m.done);
    ASSERT(m.axis == 0xFF);
    ASSERT(m.chunk_index == 0);
    ASSERT(m.chunk_total == 0);
    return 0;
}

static int test_rejections(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;

    m.active = true;
    ASSERT(try_start(&m, ops) == StartResult::Busy);
    m.active = false;

    ASSERT(sine_core::start(&m, ops, 4, 10, 2000, 80, -1, 1) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 0, 2000, 80, -1, 1) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 10, 0, 80, -1, 1) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 10, 2000, 0, -1, 1) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 10, 2000, 80, -1, 0) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 10, 2000, 80, -1, 101) ==
           StartResult::BadArgument);
    ASSERT(sine_core::start(&m, ops, 0, 10, 2000, 80, 0, 1) ==
           StartResult::BadArgument);

    ASSERT(sine_core::start(&m, ops, 0, 10, 99, 80, -1, 1) ==
           StartResult::BadPeriod);
    ASSERT(sine_core::start(&m, ops, 0, 10, 60001, 80, -1, 1) ==
           StartResult::BadPeriod);

    f.homing = true;
    ASSERT(try_start(&m, ops) == StartResult::HomingActive);
    f.homing = false;
    f.playback = true;
    ASSERT(try_start(&m, ops) == StartResult::PlaybackActive);
    f.playback = false;
    f.ready = false;
    ASSERT(try_start(&m, ops) == StartResult::DriverNotReady);
    f.ready = true;
    f.running = true;
    ASSERT(try_start(&m, ops) == StartResult::AxisRunning);
    return 0;
}

static int test_amplitude_too_small(void) {
    Fake f;
    f.micro[0] = 0;  // spm = 0
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    ASSERT(try_start(&m, ops) == StartResult::AmplitudeTooSmall);
    return 0;
}

static int test_peak_too_high(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    ASSERT(sine_core::start(&m, ops, 0, 10000, 100, 80, -1, 1) ==
           StartResult::PeakTooHigh);
    return 0;
}

static int test_total_overflow(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    // 100 cycles * 60000 ms = 6e9 us > 2^32.
    ASSERT(sine_core::start(&m, ops, 0, 1, 60000, 80, -1, 100) ==
           StartResult::TotalOverflow);
    return 0;
}

static int test_span_start_not_below_stop(void) {
    Fake f;
    f.span = 10;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    // down_sign = +1, start_steps negative -> start is above the crest.
    f.pos = -5;
    ASSERT(try_start(&m, ops) == StartResult::StartNotBelowStop);
    return 0;
}

static int test_span_start_beyond_stroke(void) {
    Fake f;
    f.span = 1;  // stroke = 1 * 100 * 16 = 1600
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    f.pos = 1600;
    ASSERT(try_start(&m, ops) == StartResult::StartNotBelowStop);
    return 0;
}

static int test_span_amplitude_too_large(void) {
    Fake f;
    f.span = 10;  // stroke = 16000
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    f.pos = 0;
    // spm = 200*16/80 = 40; 300 mm -> 12000 steps, 2x > 16000.
    ASSERT(sine_core::start(&m, ops, 0, 300, 60000, 80, -1, 1) ==
           StartResult::AmplitudeTooLarge);
    return 0;
}

static int test_success_without_span(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    ASSERT(try_start(&m, ops) == StartResult::Ok);
    ASSERT(m.active);
    ASSERT(m.span_unset);
    ASSERT(f.enabled);
    ASSERT(f.enables == 1);
    ASSERT(m.axis == 0);
    ASSERT(m.chunk_us == 2000);
    ASSERT(m.total_us == 2000000);
    ASSERT(m.chunk_total == 1000);
    ASSERT(sine_core::active(m));
    return 0;
}

static int test_success_with_span(void) {
    Fake f;
    f.span = 10;
    f.pos = 0;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    // up_sign = +1 also exercises the other sign branch of the argument check.
    ASSERT(sine_core::start(&m, ops, 0, 10, 2000, 80, 1, 1) ==
           StartResult::Ok);
    ASSERT(!m.span_unset);
    ASSERT(m.down_sign == -1);
    return 0;
}

static int test_last_chunk_rounding(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    // period 100 ms -> total 100000 us; amp 79 mm -> ~198548 step/s, so
    // chunk_us = 644 and the last chunk is 180 us (dropped).
    ASSERT(sine_core::start(&m, ops, 0, 79, 100, 80, -1, 1) ==
           StartResult::Ok);
    ASSERT(m.chunk_us == 644);
    ASSERT(m.total_us == 100000);
    ASSERT(m.chunk_total == 155);  // ceil(156.25) = 156, then drop the 180 us tail
    return 0;
}

static int test_poll_queues_and_finishes(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 1000;
    m.total_us = 1000;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;

    sine_core::poll(&m, ops);
    ASSERT(f.chunks == 1);
    ASSERT(f.last_steps == 0);
    ASSERT(f.last_ticks == 16000);
    ASSERT(m.chunk_index == 1);
    ASSERT(m.active);

    // Last chunk queued; running keeps it active, stopped finishes it.
    f.running = true;
    sine_core::poll(&m, ops);
    ASSERT(m.active);
    ASSERT(!m.done);
    f.running = false;
    sine_core::poll(&m, ops);
    ASSERT(!m.active);
    ASSERT(m.done);
    return 0;
}

static int test_poll_truncates_at_total(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 1000;
    m.total_us = 500;  // t1 = min(1000, 500) -> 500 us = 8000 ticks
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(f.last_ticks == 8000);
    return 0;
}

static int test_poll_chunk_steps_fault(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 1000;
    m.total_us = 1000;
    m.period_us = 2000;   // angle = pi at t1
    m.amp_steps = 1000;   // 1-cos(pi) = 2 -> delta 2000
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(!m.active);
    ASSERT(m.faulted);
    ASSERT(m.fault_reason == sine_core::FaultReason::ChunkSteps);
    ASSERT(f.aborts == 1);
    return 0;
}

static int test_poll_chunk_ticks_low_fault(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 100;    // 1600 ticks
    m.total_us = 100;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(m.fault_reason == sine_core::FaultReason::ChunkTicks);
    ASSERT(f.chunks == 0);
    return 0;
}

static int test_poll_chunk_ticks_high_fault(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 5000;   // 80000 ticks
    m.total_us = 10000;
    m.period_us = 20000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(m.fault_reason == sine_core::FaultReason::ChunkTicks);
    return 0;
}

static int test_poll_timed_chunk_fault(void) {
    Fake f;
    f.chunk_rc = -1;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 1000;
    m.total_us = 1000;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(m.fault_reason == sine_core::FaultReason::TimedChunk);
    ASSERT(f.aborts == 1);
    return 0;
}

static int test_poll_queue_full_retries(void) {
    Fake f;
    f.chunk_rc = 1;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 2;
    m.chunk_us = 1000;
    m.total_us = 2000;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(m.active);
    ASSERT(!m.faulted);
    ASSERT(m.chunk_index == 0);
    ASSERT(f.chunks == 1);
    return 0;
}

static int test_poll_negative_delta(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 1;
    m.chunk_us = 1000;
    m.total_us = 1000;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 100;  // target 0 -> delta -100
    sine_core::poll(&m, ops);
    ASSERT(f.chunks == 1);
    ASSERT(f.last_steps == -100);
    ASSERT(m.last_steps == 0);
    return 0;
}

static int test_poll_two_chunks(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    m.active = true;
    m.axis = 0;
    m.chunk_index = 0;
    m.chunk_total = 2;
    m.chunk_us = 1000;
    m.total_us = 2000;
    m.period_us = 2000;
    m.amp_steps = 0;
    m.start_steps = 0;
    m.last_steps = 0;
    sine_core::poll(&m, ops);
    ASSERT(f.chunks == 2);   // the inner loop continues while index < total
    ASSERT(m.chunk_index == 2);
    ASSERT(m.active);
    return 0;
}

static int test_poll_inactive_noop(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    sine_core::poll(&m, ops);
    ASSERT(f.chunks == 0);
    ASSERT(!sine_core::active(m));
    ASSERT(sine_core::fault_flags(m) == 0);
    return 0;
}

static int test_stop(void) {
    Fake f;
    const sine_core::Ops ops = make_ops(&f);
    Machine m;
    sine_core::stop(&m, ops);  // already idle: no abort
    ASSERT(f.aborts == 0);

    m.active = true;
    m.axis = 1;
    m.chunk_total = 3;
    sine_core::stop(&m, ops);
    ASSERT(f.aborts == 1);
    ASSERT(!m.active);
    ASSERT(m.axis == 0xFF);
    ASSERT(m.chunk_total == 0);
    return 0;
}

static int test_fault_flags(void) {
    Machine m;
    ASSERT(sine_core::fault_flags(m) == 0);
    m.faulted = true;
    m.fault = 1;
    ASSERT(sine_core::fault_flags(m) == 1);
    return 0;
}

static int reg_si1 = add_test("SI1", test_init);
static int reg_si2 = add_test("SI2", test_rejections);
static int reg_si3 = add_test("SI3", test_amplitude_too_small);
static int reg_si4 = add_test("SI4", test_peak_too_high);
static int reg_si5 = add_test("SI5", test_total_overflow);
static int reg_si6 = add_test("SI6", test_span_start_not_below_stop);
static int reg_si7 = add_test("SI7", test_span_start_beyond_stroke);
static int reg_si8 = add_test("SI8", test_span_amplitude_too_large);
static int reg_si9 = add_test("SI9", test_success_without_span);
static int reg_si10 = add_test("SI10", test_success_with_span);
static int reg_si11 = add_test("SI11", test_last_chunk_rounding);
static int reg_si12 = add_test("SI12", test_poll_queues_and_finishes);
static int reg_si13 = add_test("SI13", test_poll_truncates_at_total);
static int reg_si14 = add_test("SI14", test_poll_chunk_steps_fault);
static int reg_si15 = add_test("SI15", test_poll_chunk_ticks_low_fault);
static int reg_si16 = add_test("SI16", test_poll_chunk_ticks_high_fault);
static int reg_si17 = add_test("SI17", test_poll_timed_chunk_fault);
static int reg_si18 = add_test("SI18", test_poll_queue_full_retries);
static int reg_si19 = add_test("SI19", test_poll_inactive_noop);
static int reg_si22 = add_test("SI22", test_poll_negative_delta);
static int reg_si23 = add_test("SI23", test_poll_two_chunks);
static int reg_si20 = add_test("SI20", test_stop);
static int reg_si21 = add_test("SI21", test_fault_flags);
