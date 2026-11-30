#include "span_measure.h"

#include <Arduino.h>

#include "can_node.h"
#include "homing.h"
#include "motion_core.h"
#include "span_core.h"
#include "stepper_axes.h"
#include "tmc2209.h"

// Hardware binding for the span sequencer. The decisions live in
// lib/span_core; this file only supplies homing, the stepper and the CAN
// report.

namespace span_measure {
namespace {

span_core::Machine s_machine;

uint32_t op_now_ms(void*) { return millis(); }
uint16_t op_microsteps(void*, uint8_t axis) { return tmc2209::microsteps(axis); }
bool op_driver_ready(void*, uint8_t axis) { return tmc2209::ready(axis); }
bool op_axis_valid(void*, uint8_t axis) {
    return stepper_axes::axis(axis) != nullptr;
}
bool op_running(void*, uint8_t axis) { return stepper_axes::isRunning(axis); }
void op_stop(void*, uint8_t axis) { stepper_axes::stop(axis); }
bool op_move(void*, uint8_t axis, int32_t steps) {
    return stepper_axes::move(axis, steps);
}
void op_set_speed(void*, uint8_t axis, uint32_t hz) {
    stepper_axes::setSpeed(axis, hz);
}
void op_set_accel(void*, uint8_t axis, uint32_t hz2) {
    stepper_axes::setAcceleration(axis, hz2);
}

bool op_homing_faulted(void*) { return homing::faulted(); }
bool op_homing_busy(void*) { return homing::busy(); }
void op_homing_cancel(void*) { homing::cancel(); }
bool op_homing_start(void*, uint8_t axis, int8_t up_sign,
                     int32_t max_travel_steps) {
    homing::Config cfg = homing::defaults();
    cfg.use_span_cap = false;
    cfg.up_sign = up_sign;
    cfg.max_travel_steps = max_travel_steps;
    return homing::start((uint8_t)(1u << axis), &cfg);
}
int32_t op_last_accept(void*) { return homing::lastAcceptPositionSteps(); }
span_core::HomingDefaults op_homing_defaults(void*, uint8_t axis) {
    span_core::HomingDefaults d;
    d.backoff_steps = homing::defaultBackoffSteps(axis);
    d.pre_down_steps = homing::defaultPreDownSteps(axis);
    d.speed_hz = homing::defaults().speed_hz;
    d.accel_hz2 = homing::defaults().accel_hz2;
    return d;
}
bool op_set_span(void*, uint8_t axis, uint16_t turns) {
    return homing::setSpanTurns(axis, turns);
}

void op_send_report(void*, uint8_t axis, uint8_t status, uint16_t turns_x100,
                    int32_t accept_steps) {
    if (status == 0) {
        Serial.print("span: axis ");
        Serial.print(axis);
        Serial.print(" turns=");
        Serial.print((unsigned long)turns_x100 / 100ul);
        Serial.print(".");
        Serial.print((unsigned long)turns_x100 % 100ul);
        Serial.print(" accept=");
        Serial.println(accept_steps);
    } else {
        Serial.print("span: axis ");
        Serial.print(axis);
        Serial.println(" failed");
    }

    const int board = can_node::assigned_board_id();
    if (board < 0) return;
    mc_span_report_t report = {};
    report.axis = axis;
    report.status = status;
    report.turns_x100 = turns_x100;
    report.accept_steps = accept_steps;
    uint8_t payload[8];
    if (mc_pack_span_report(&report, payload) != 0) return;
    const int id = mc_id_make(board, MC_TYPE_SPAN_REPORT);
    if (id >= 0) can_node::send((uint16_t)id, payload, 8);
}

span_core::Ops make_ops() {
    span_core::Ops o = {};
    o.ctx = nullptr;
    o.now_ms = op_now_ms;
    o.microsteps = op_microsteps;
    o.driver_ready = op_driver_ready;
    o.stepper_axis_valid = op_axis_valid;
    o.stepper_running = op_running;
    o.stepper_stop = op_stop;
    o.stepper_move = op_move;
    o.stepper_set_speed = op_set_speed;
    o.stepper_set_accel = op_set_accel;
    o.homing_faulted = op_homing_faulted;
    o.homing_busy = op_homing_busy;
    o.homing_cancel = op_homing_cancel;
    o.homing_start = op_homing_start;
    o.homing_last_accept_position = op_last_accept;
    o.homing_defaults = op_homing_defaults;
    o.homing_set_span_turns = op_set_span;
    o.send_report = op_send_report;
    return o;
}

const span_core::Ops& ops() {
    static const span_core::Ops s_ops = make_ops();
    return s_ops;
}

}  // namespace

bool start(uint8_t axis, uint16_t max_turns) {
    return span_core::start(&s_machine, ops(), axis, max_turns);
}

void poll() {
    span_core::poll(&s_machine, ops());
}

void cancel() {
    span_core::cancel(&s_machine, ops());
}

bool busy() {
    return span_core::busy(s_machine);
}

}  // namespace span_measure
