#include "span_measure_bsp_pc.h"

#include "span_measure_bsp.h"
#include "span_world.h"

namespace span_fake {

bool world_mode = false;

uint32_t now_ms = 0;
uint16_t micro[4] = {16, 16, 16, 16};
bool ready[4] = {true, true, true, true};
bool valid[4] = {true, true, true, true};
bool running[4] = {false, false, false, false};
bool faulted = false;
bool homing_busy = false;
int32_t last_accept = 0;
uint16_t microsteps = 16;
uint32_t settle_ms = 1000;
homing_core::Config start_cfg;
uint16_t fast_speed_mm_s = 300;
uint16_t fast_accel_mm_s2 = 500;
int32_t steps_per_mm_q16 = 655360;  /* 10.0 steps/mm */
int32_t backoff = 100;
int32_t predown = 50;
uint32_t speed_hz = 2000;
uint32_t accel_hz2 = 3000;
bool start_ok = true;
bool move_ok = true;
int fail_move_at = 0;

int starts = 0;
int cancels = 0;
int stops = 0;
int moves = 0;
int speeds = 0;
int accels = 0;
int span_sets = 0;
int reports = 0;

uint8_t start_axis = 0xFF;
bool start_search_down = false;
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

void reset() {
    now_ms = 0;
    for (int i = 0; i < 4; ++i) {
        micro[i] = 16;
        ready[i] = true;
        valid[i] = true;
        running[i] = false;
    }
    faulted = false;
    homing_busy = false;
    last_accept = 0;
    microsteps = 16;
    settle_ms = 1000;
    fast_speed_mm_s = 300;
    fast_accel_mm_s2 = 500;
    steps_per_mm_q16 = 655360;
    backoff = 100;
    predown = 50;
    speed_hz = 2000;
    accel_hz2 = 3000;
    start_ok = true;
    move_ok = true;
    fail_move_at = 0;
    starts = 0;
    cancels = 0;
    stops = 0;
    moves = 0;
    speeds = 0;
    accels = 0;
    span_sets = 0;
    reports = 0;
    start_axis = 0xFF;
    start_search_down = false;
    start_cap = 0;
    span_axis = 0xFF;
    span_turns = 0;
    move_steps = 0;
    set_hz = 0;
    set_hz2 = 0;
    rep_axis = 0xFF;
    rep_status = 0xFF;
    rep_turns = 0;
    rep_accept = 0;
}

}  // namespace span_fake

namespace span_measure_bsp {
namespace {

uint32_t op_now() { return span_fake::now_ms; }
uint16_t op_micro(uint8_t a) { return span_fake::micro[a]; }
bool op_ready(uint8_t a) { return span_fake::ready[a]; }
bool op_valid(uint8_t a) { return span_fake::valid[a]; }
bool op_running(uint8_t a) { return span_fake::running[a]; }
void op_stop(uint8_t) { ++span_fake::stops; }
bool op_move(uint8_t, int32_t steps) {
    ++span_fake::moves;
    span_fake::move_steps = steps;
    if (span_fake::fail_move_at != 0 &&
        span_fake::moves == span_fake::fail_move_at) {
        return false;
    }
    return span_fake::move_ok;
}
void op_set_speed(uint8_t, uint32_t hz) {
    ++span_fake::speeds;
    span_fake::set_hz = hz;
}
void op_set_accel(uint8_t, uint32_t hz2) {
    ++span_fake::accels;
    span_fake::set_hz2 = hz2;
}
bool op_faulted() { return span_fake::faulted; }
bool op_busy() { return span_fake::homing_busy; }
void op_cancel() { ++span_fake::cancels; }
bool op_start(uint8_t axis, const homing_core::Config& cfg) {
    ++span_fake::starts;
    span_fake::start_axis = axis;
    span_fake::start_search_down = cfg.search_down;
    span_fake::start_cap = cfg.max_travel_steps;
    span_fake::start_cfg = cfg;
    return span_fake::start_ok;
}
int32_t op_last() { return span_fake::last_accept; }
HomingDefaults op_defaults(uint8_t) {
    HomingDefaults d;
    d.backoff_steps = span_fake::backoff;
    d.pre_down_steps = span_fake::predown;
    d.speed_hz = span_fake::speed_hz;
    d.accel_hz2 = span_fake::accel_hz2;
    d.fast_speed_mm_s = span_fake::fast_speed_mm_s;
    d.fast_accel_mm_s2 = span_fake::fast_accel_mm_s2;
    d.steps_per_mm_q16 = span_fake::steps_per_mm_q16;
    d.microsteps = span_fake::microsteps;
    d.settle_ms = span_fake::settle_ms;
    return d;
}
bool op_span(uint8_t axis, uint16_t turns) {
    ++span_fake::span_sets;
    span_fake::span_axis = axis;
    span_fake::span_turns = turns;
    return true;
}
void op_report(uint8_t axis, uint8_t status, uint16_t turns, int32_t accept) {
    ++span_fake::reports;
    span_fake::rep_axis = axis;
    span_fake::rep_status = status;
    span_fake::rep_turns = turns;
    span_fake::rep_accept = accept;
}

}  // namespace

const Ops& ops() {
    if (span_fake::world_mode) return span_world::span_ops();
    static const Ops s_ops = {
        op_now,       op_micro,   op_ready,  op_valid,  op_running,
        op_stop,      op_move,    op_set_speed, op_set_accel,
        op_faulted,   op_busy,    op_cancel, op_start,  op_last,
        op_defaults,  op_span,    op_report,
    };
    return s_ops;
}

}  // namespace span_measure_bsp
