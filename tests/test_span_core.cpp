/* test_span_core.cpp — the pure double-home span sequencer. */

#include "assert.h"
#include "span_core.h"
#include "test_list.h"

namespace {

struct Fake {
    uint32_t now = 0;
    uint16_t micro[4] = {16, 16, 16, 16};
    bool ready[4] = {true, true, true, true};
    bool valid[4] = {true, true, true, true};
    bool running[4] = {false, false, false, false};
    bool faulted = false;
    bool homing_busy = false;
    int32_t last_accept = 0;
    span_core::HomingDefaults defaults = {100, 50, 2000, 3000};
    bool start_ok = true;
    bool move_ok = true;

    int starts = 0;
    int cancels = 0;
    int stops = 0;
    int moves = 0;
    int speeds = 0;
    int accels = 0;
    int span_sets = 0;
    int reports = 0;

    uint8_t start_axis = 0xFF;
    int8_t start_up = 0;
    int32_t start_cap = 0;
    uint8_t span_axis = 0xFF;
    uint16_t span_turns = 0;
    int32_t move_steps = 0;
    uint32_t set_hz = 0;
    uint32_t set_hz2 = 0;

    uint8_t rep_axis = 0xFF;
    uint8_t rep_status = 0xFF;
    uint16_t rep_turns = 0;
    int32_t rep_accept = 0;
};

uint32_t f_now(void* c) { return static_cast<Fake*>(c)->now; }
uint16_t f_micro(void* c, uint8_t a) { return static_cast<Fake*>(c)->micro[a]; }
bool f_ready(void* c, uint8_t a) { return static_cast<Fake*>(c)->ready[a]; }
bool f_valid(void* c, uint8_t a) { return static_cast<Fake*>(c)->valid[a]; }
bool f_running(void* c, uint8_t a) { return static_cast<Fake*>(c)->running[a]; }
void f_stop(void* c, uint8_t) { ++static_cast<Fake*>(c)->stops; }
bool f_move(void* c, uint8_t, int32_t steps) {
    Fake* f = static_cast<Fake*>(c);
    ++f->moves;
    f->move_steps = steps;
    return f->move_ok;
}
void f_speed(void* c, uint8_t, uint32_t hz) {
    Fake* f = static_cast<Fake*>(c);
    ++f->speeds;
    f->set_hz = hz;
}
void f_accel(void* c, uint8_t, uint32_t hz2) {
    Fake* f = static_cast<Fake*>(c);
    ++f->accels;
    f->set_hz2 = hz2;
}
bool f_faulted(void* c) { return static_cast<Fake*>(c)->faulted; }
bool f_busy(void* c) { return static_cast<Fake*>(c)->homing_busy; }
void f_cancel(void* c) { ++static_cast<Fake*>(c)->cancels; }
bool f_start(void* c, uint8_t axis, int8_t up, int32_t cap) {
    Fake* f = static_cast<Fake*>(c);
    ++f->starts;
    f->start_axis = axis;
    f->start_up = up;
    f->start_cap = cap;
    return f->start_ok;
}
int32_t f_last(void* c) { return static_cast<Fake*>(c)->last_accept; }
span_core::HomingDefaults f_defaults(void* c, uint8_t) {
    return static_cast<Fake*>(c)->defaults;
}
bool f_span(void* c, uint8_t axis, uint16_t turns) {
    Fake* f = static_cast<Fake*>(c);
    ++f->span_sets;
    f->span_axis = axis;
    f->span_turns = turns;
    return true;
}
void f_report(void* c, uint8_t axis, uint8_t status, uint16_t turns,
              int32_t accept) {
    Fake* f = static_cast<Fake*>(c);
    ++f->reports;
    f->rep_axis = axis;
    f->rep_status = status;
    f->rep_turns = turns;
    f->rep_accept = accept;
}

span_core::Ops make_ops(Fake* f) {
    span_core::Ops o = {};
    o.ctx = f;
    o.now_ms = f_now;
    o.microsteps = f_micro;
    o.driver_ready = f_ready;
    o.stepper_axis_valid = f_valid;
    o.stepper_running = f_running;
    o.stepper_stop = f_stop;
    o.stepper_move = f_move;
    o.stepper_set_speed = f_speed;
    o.stepper_set_accel = f_accel;
    o.homing_faulted = f_faulted;
    o.homing_busy = f_busy;
    o.homing_cancel = f_cancel;
    o.homing_start = f_start;
    o.homing_last_accept_position = f_last;
    o.homing_defaults = f_defaults;
    o.homing_set_span_turns = f_span;
    o.send_report = f_report;
    return o;
}

// per_turn = 200 * 16 = 3200 with the default microstep table.
constexpr uint32_t kPerTurn = 3200;

}  // namespace

static int test_start_rejections(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;

    ASSERT(!span_core::start(&m, ops, 4, 10));       // axis out of range
    ASSERT(!span_core::start(&m, ops, 0, 0));        // zero turns

    m.state = span_core::State::HomeA;
    ASSERT(!span_core::start(&m, ops, 0, 10));       // not idle
    m.state = span_core::State::Idle;

    f.homing_busy = true;
    ASSERT(!span_core::start(&m, ops, 0, 10));
    f.homing_busy = false;

    f.ready[0] = false;
    ASSERT(!span_core::start(&m, ops, 0, 10));
    f.ready[0] = true;

    f.valid[0] = false;
    ASSERT(!span_core::start(&m, ops, 0, 10));
    f.valid[0] = true;

    f.running[0] = true;
    ASSERT(!span_core::start(&m, ops, 0, 10));
    f.running[0] = false;

    f.defaults.backoff_steps = f.defaults.pre_down_steps;
    ASSERT(!span_core::start(&m, ops, 0, 10));
    f.defaults.backoff_steps = 100;

    ASSERT(!f.reports);  // every rejection was silent
    return 0;
}

static int test_start_clears_a_prior_fault(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    f.faulted = true;

    ASSERT(span_core::start(&m, ops, 1, 10));
    ASSERT(f.cancels == 1);
    ASSERT(f.starts == 1);
    ASSERT(f.start_axis == 1);
    ASSERT(f.start_up == -1);            // HomeA runs the -1 direction
    ASSERT(f.start_cap == (int32_t)(10 * kPerTurn));
    ASSERT(m.state == span_core::State::HomeA);
    ASSERT(m.started_ms == f.now);
    ASSERT(m.timeout_ms == 10u * kPerTurn * 1000u / 2000u + 30000u);
    return 0;
}

static int test_start_failure_reports(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    f.start_ok = false;

    ASSERT(!span_core::start(&m, ops, 2, 5));
    ASSERT(m.state == span_core::State::Idle);
    ASSERT(f.reports == 1);
    ASSERT(f.rep_status == 1);
    ASSERT(f.rep_axis == 2);
    return 0;
}

static int test_cap_floor_and_zero_micro(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;

    f.micro[0] = 0;  // per_turn = 200; the two-turn floor is 400
    ASSERT(span_core::start(&m, ops, 0, 1));
    ASSERT(f.start_cap == 400);
    return 0;
}

static int test_cap_clamp(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;

    f.micro[0] = 65535;  // per_turn = 13,107,000; 65535 turns overflows int32
    ASSERT(span_core::start(&m, ops, 0, 65535));
    ASSERT(f.start_cap == 2000000000);
    return 0;
}

static int test_poll_idle_and_busy(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;

    span_core::poll(&m, ops);  // idle: nothing
    ASSERT(f.reports == 0);

    m.state = span_core::State::HomeA;
    m.axis = 0;
    m.started_ms = 0;
    m.timeout_ms = 1000;
    f.homing_busy = true;
    f.now = 100;
    span_core::poll(&m, ops);  // homing still running
    ASSERT(m.state == span_core::State::HomeA);
    ASSERT(f.reports == 0);
    return 0;
}

static int test_poll_faulted_finishes(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeA;
    m.axis = 0;
    f.faulted = true;

    span_core::poll(&m, ops);
    ASSERT(m.state == span_core::State::Idle);
    ASSERT(f.rep_status == 1);
    return 0;
}

static int test_poll_timeout_cancels(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeA;
    m.axis = 0;
    m.started_ms = 100;
    m.timeout_ms = 50;
    f.now = 151;

    span_core::poll(&m, ops);
    ASSERT(f.cancels == 1);
    ASSERT(f.stops == 1);
    ASSERT(m.state == span_core::State::Idle);
    ASSERT(f.rep_status == 1);
    return 0;
}

static int test_home_a_starts_home_b(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeA;
    m.axis = 0;
    m.max_turns = 8;
    m.up_b = 1;

    span_core::poll(&m, ops);
    ASSERT(m.state == span_core::State::HomeB);
    ASSERT(f.starts == 1);
    ASSERT(f.start_up == 1);
    ASSERT(f.start_cap == (int32_t)(8 * kPerTurn));
    return 0;
}

static int test_home_b_full_excursion(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    m.up_b = 1;
    m.timeout_ms = 100000;
    f.last_accept = -(int32_t)(10 * kPerTurn);  // 10 turns, negative
    f.now = 1000;

    span_core::poll(&m, ops);
    ASSERT(m.accept_steps == (int32_t)(10 * kPerTurn));
    ASSERT(m.turns_x100 == 1000);
    ASSERT(f.span_sets == 1);
    ASSERT(f.span_axis == 0);
    ASSERT(f.span_turns == 10);
    // half = 16000, backoff = 100 -> 15900 steps down (-1 * 15900).
    ASSERT(f.speeds == 1);
    ASSERT(f.accels == 1);
    ASSERT(f.set_hz == 2000);
    ASSERT(f.set_hz2 == 3000);
    ASSERT(f.moves == 1);
    ASSERT(f.move_steps == -15900);
    ASSERT(m.state == span_core::State::MoveBottom);
    ASSERT(m.timeout_ms == 15900u * 1000u / 2000u + 15000u);

    // While the bottom move runs, poll does nothing.
    f.running[0] = true;
    span_core::poll(&m, ops);
    ASSERT(m.state == span_core::State::MoveBottom);
    ASSERT(f.reports == 0);

    // Stopped: success report.
    f.running[0] = false;
    span_core::poll(&m, ops);
    ASSERT(m.state == span_core::State::Idle);
    ASSERT(f.rep_status == 0);
    ASSERT(f.rep_turns == 1000);
    ASSERT(f.rep_accept == (int32_t)(10 * kPerTurn));
    return 0;
}

static int test_home_b_zero_excursion(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    f.last_accept = 0;

    span_core::poll(&m, ops);
    ASSERT(m.turns_x100 == 0);
    ASSERT(f.rep_status == 1);
    ASSERT(m.state == span_core::State::Idle);
    return 0;
}

static int test_home_b_short_excursion_finishes_ok(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    m.up_b = 1;
    f.last_accept = 100;  // half = 50, backoff = 100 -> no bottom move

    span_core::poll(&m, ops);
    ASSERT(m.turns_x100 == 3);
    ASSERT(f.moves == 0);
    ASSERT(f.rep_status == 0);
    ASSERT(f.rep_turns == 3);
    ASSERT(m.state == span_core::State::Idle);
    return 0;
}

static int test_home_b_move_failure(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    m.up_b = 1;
    f.last_accept = (int32_t)(10 * kPerTurn);
    f.move_ok = false;

    span_core::poll(&m, ops);
    ASSERT(f.moves == 1);
    ASSERT(f.rep_status == 1);
    ASSERT(m.state == span_core::State::Idle);
    return 0;
}

static int test_home_b_turn_clamp(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    m.timeout_ms = 100000;
    f.micro[0] = 0;  // per_turn = 200 -> a huge turn count
    f.last_accept = 2000000000;
    f.now = 5;

    span_core::poll(&m, ops);
    ASSERT(f.span_sets == 1);
    ASSERT(f.span_turns == 0xFFFF);
    return 0;
}

static int test_finish_clamps_report_turns(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;
    m.state = span_core::State::HomeB;
    m.axis = 0;
    m.timeout_ms = 100000;
    f.micro[0] = 0;                 // per_turn = 200
    f.last_accept = 200000000;      // turns_x100 = 100,000,000 (> 0xFFFF)
    f.defaults.backoff_steps = 200000000;  // half <= backoff: no bottom move

    span_core::poll(&m, ops);
    ASSERT(f.reports == 1);
    ASSERT(f.rep_status == 0);
    ASSERT(f.rep_turns == 0xFFFF);
    ASSERT(m.state == span_core::State::Idle);
    return 0;
}

static int test_cancel(void) {
    Fake f;
    const span_core::Ops ops = make_ops(&f);
    span_core::Machine m;

    span_core::cancel(&m, ops);  // idle: no calls, no report
    ASSERT(f.cancels == 0);
    ASSERT(f.reports == 0);

    m.state = span_core::State::HomeB;
    m.axis = 2;
    span_core::cancel(&m, ops);
    ASSERT(f.cancels == 1);
    ASSERT(f.stops == 1);
    ASSERT(f.reports == 1);
    ASSERT(f.rep_status == 2);
    ASSERT(m.state == span_core::State::Idle);
    ASSERT(!span_core::busy(m));
    return 0;
}

static int reg_sp1 = add_test("SP1", test_start_rejections);
static int reg_sp2 = add_test("SP2", test_start_clears_a_prior_fault);
static int reg_sp3 = add_test("SP3", test_start_failure_reports);
static int reg_sp4 = add_test("SP4", test_cap_floor_and_zero_micro);
static int reg_sp5 = add_test("SP5", test_cap_clamp);
static int reg_sp6 = add_test("SP6", test_poll_idle_and_busy);
static int reg_sp7 = add_test("SP7", test_poll_faulted_finishes);
static int reg_sp8 = add_test("SP8", test_poll_timeout_cancels);
static int reg_sp9 = add_test("SP9", test_home_a_starts_home_b);
static int reg_sp10 = add_test("SP10", test_home_b_full_excursion);
static int reg_sp11 = add_test("SP11", test_home_b_zero_excursion);
static int reg_sp12 = add_test("SP12", test_home_b_short_excursion_finishes_ok);
static int reg_sp13 = add_test("SP13", test_home_b_move_failure);
static int reg_sp14 = add_test("SP14", test_home_b_turn_clamp);
static int reg_sp15 = add_test("SP15", test_cancel);
static int reg_sp16 = add_test("SP16", test_finish_clamps_report_turns);
