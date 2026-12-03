#include "span_measure_bsp.h"

#include <Arduino.h>

#include "can_node.h"
#include "homing.h"
#include "motion_core.h"
#include "span_measure.h"
#include "stepper_axes.h"
#include "tmc2209.h"

// Platform implementation of the span-measurement BSP. The sequencer lives in
// lib/span_measure.

namespace span_measure_bsp {
namespace {

uint32_t op_now_ms() { return millis(); }
uint16_t op_microsteps(uint8_t axis) { return tmc2209::microsteps(axis); }
bool op_driver_ready(uint8_t axis) { return tmc2209::ready(axis); }
bool op_axis_valid(uint8_t axis) {
    return stepper_axes::axis(axis) != nullptr;
}
bool op_running(uint8_t axis) { return stepper_axes::isRunning(axis); }
void op_stop(uint8_t axis) { stepper_axes::stop(axis); }
bool op_move(uint8_t axis, int32_t steps) {
    return stepper_axes::move(axis, steps);
}
void op_set_speed(uint8_t axis, uint32_t hz) {
    stepper_axes::setSpeed(axis, hz);
}
void op_set_accel(uint8_t axis, uint32_t hz2) {
    stepper_axes::setAcceleration(axis, hz2);
}

bool op_homing_faulted() { return homing::faulted(); }
bool op_homing_busy() { return homing::busy(); }
void op_homing_cancel() { homing::cancel(); }
bool op_homing_start_final(uint8_t axis, int8_t up_sign,
                           int32_t max_travel_steps) {
    homing::Config cfg = homing::defaults();
    cfg.pre_down_steps = 0;          /* already positioned below the top */
    cfg.use_span_cap = false;
    cfg.up_sign = up_sign;
    cfg.max_travel_steps = max_travel_steps;
    cfg.sgthrs = homing::lastSgthrs();
    return homing::start((uint8_t)(1u << axis), &cfg);
}
bool op_homing_start(uint8_t axis, int8_t up_sign,
                     int32_t max_travel_steps) {
    homing::Config cfg = homing::defaults();
    cfg.use_span_cap = false;
    cfg.up_sign = up_sign;
    cfg.max_travel_steps = max_travel_steps;
    // The span measurement only needs the accept positions, not a long hold;
    // keep each of the two homes short so a double-home does not sit 2x10 s.
    cfg.settle_ms = 1000;
    return homing::start((uint8_t)(1u << axis), &cfg);
}
int32_t op_last_accept() { return homing::lastAcceptPositionSteps(); }
HomingDefaults op_homing_defaults(uint8_t axis) {
    HomingDefaults d;
    d.backoff_steps = homing::defaultBackoffSteps(axis);
    d.pre_down_steps = homing::defaultPreDownSteps(axis);
    d.speed_hz = homing::defaults().speed_hz;
    d.accel_hz2 = homing::defaults().accel_hz2;
    const int32_t q = mc_axis_steps_per_mm_q16(axis);
    const homing::Config& hc = homing::defaults();
    d.fast_speed_hz =
        (uint32_t)(((int64_t)hc.fast_speed_mm_s * q) / 65536LL);
    d.fast_accel_hz2 =
        (uint32_t)(((int64_t)hc.fast_accel_mm_s2 * q) / 65536LL);
    if (d.fast_speed_hz < 1000u) d.fast_speed_hz = 1000u;
    if (d.fast_accel_hz2 < 1000u) d.fast_accel_hz2 = 1000u;
    d.up_sign = homing::upSign(axis);
    return d;
}
bool op_set_span(uint8_t axis, uint16_t turns) {
    return homing::setSpanTurns(axis, turns);
}

void op_send_report(uint8_t axis, uint8_t status, uint16_t turns_x100,
                    int32_t accept_steps) {
    char line[64];
    if (span_measure::format_report(axis, status, turns_x100, accept_steps,
                                    line, sizeof(line)) > 0) {
        Serial.println(line);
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

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {
        op_now_ms,
        op_microsteps,
        op_driver_ready,
        op_axis_valid,
        op_running,
        op_stop,
        op_move,
        op_set_speed,
        op_set_accel,
        op_homing_faulted,
        op_homing_busy,
        op_homing_cancel,
        op_homing_start,
        op_homing_start_final,
        op_last_accept,
        op_homing_defaults,
        op_set_span,
        op_send_report,
    };
    return s_ops;
}

}  // namespace span_measure_bsp
