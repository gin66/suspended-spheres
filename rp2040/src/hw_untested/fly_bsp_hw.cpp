#include "fly_bsp_hw.h"

#include <Arduino.h>
#include <FastAccelStepper.h>

#include "bsp.h"
#include "katapult_enter.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace {

constexpr uint8_t kSgResult = 0x41;

bool op_diag_pending(void*, uint8_t axis) {
    return tmc2209::diagPending(axis);
}

bool op_diag_take(void*, uint8_t axis) {
    return tmc2209::takeDiag(axis);
}

bool op_diag_sticky(void*, uint8_t axis) {
    return tmc2209::diagSticky(axis);
}

void op_diag_clear(void*, uint8_t axis) {
    tmc2209::clearDiag(axis);
}

fly_bsp::SgRead op_sg_read(void*, uint8_t axis, bool stop_on_diag,
                           uint16_t* sg) {
    uint32_t value = 0;
    const bool ok = tmc2209::readRegister(axis, kSgResult, &value,
                                          stop_on_diag);
    if (tmc2209::takeDiagAborted()) {
        return fly_bsp::SgRead::DiagAbort;
    }
    if (!ok) {
        return fly_bsp::SgRead::ReadFail;
    }
    *sg = (uint16_t)(value & 0x3FFu);
    return fly_bsp::SgRead::Ok;
}

bool op_reg_write(void*, uint8_t axis, uint8_t reg, uint32_t value) {
    return tmc2209::writeRaw(axis, reg, value);
}

bool op_reg_read(void*, uint8_t axis, uint8_t reg, uint32_t* value) {
    return tmc2209::readRaw(axis, reg, value);
}

bool op_set_stall_guard(void*, uint8_t axis, uint8_t sgthrs) {
    return tmc2209::setStallGuard(axis, sgthrs);
}

bool op_set_tcoolthrs(void*, uint8_t axis, uint32_t value) {
    return tmc2209::setTcoolthrs(axis, value);
}

bool op_set_currents(void*, uint8_t axis, uint16_t run_ma, uint16_t hold_ma) {
    return tmc2209::setCurrents(axis, run_ma, hold_ma);
}

bool op_set_spread_cycle(void*, uint8_t axis, bool enable) {
    return tmc2209::setSpreadCycle(axis, enable);
}

bool op_stepper_start(void*, uint8_t axis, int32_t steps) {
    return stepper_axes::move(axis, steps);
}

void op_stepper_stop(void*, uint8_t axis) {
    stepper_axes::stop(axis);
}

void op_stepper_abort(void*, uint8_t axis) {
    FastAccelStepper* stepper = stepper_axes::axis(axis);
    if (stepper != nullptr) {
        // forceStop() only suspends commands and stops the ramp; the PIO
        // queue still holds the (large) finite search move, and resumeCommands
        // then re-enables it, so the motor runs on. Empty the queue with
        // forceStopAndNewPosition(), then re-enable commands for the next
        // move. Do NOT call getCurrentPosition() here: reading the executed
        // position while the move is running blocks on the PIO RX for the
        // whole move (this froze the main loop). The homing stop zeroes the
        // position anyway, so 0 is the right target.
        stepper->forceStopAndNewPosition(0);
        stepper->resumeCommands();
    }
}

void op_stepper_set_position(void*, uint8_t axis, int32_t position) {
    // Replace the commanded position without moving. Do NOT use
    // forceStopAndNewPosition here: it suspends commands (ignore_commands),
    // so the following backoff move would be silently dropped and the axis
    // would never retract. setCurrentPosition only re-bases the counter.
    FastAccelStepper* stepper = stepper_axes::axis(axis);
    if (stepper != nullptr) {
        stepper->setCurrentPosition(position);
    }
}

bool op_stepper_stopped(void*, uint8_t axis) {
    return !stepper_axes::isRunning(axis);
}

bool op_stepper_enable(void*, uint8_t axis, bool enable) {
    if (enable && !tmc2209::ready(axis)) {
        return false;
    }
    stepper_axes::setAxisEnabled(axis, enable);
    return true;
}

int32_t op_stepper_position(void*, uint8_t axis) {
    return stepper_axes::currentPosition(axis);
}

bool op_stepper_configure(void*, uint8_t axis, uint32_t speed_hz,
                          uint32_t accel_hz2) {
    if (stepper_axes::axis(axis) == nullptr) {
        return false;
    }
    stepper_axes::setSpeed(axis, speed_hz);
    stepper_axes::setAcceleration(axis, accel_hz2);
    return true;
}

bool op_driver_ready(void*, uint8_t axis) {
    return tmc2209::ready(axis);
}

void op_drivers_enable(void*, bool enable) {
    stepper_axes::setEnabled(enable);
}

void op_request_bootloader_reset(void*) {
    katapult_enter::request();
}

uint32_t op_now_ms(void*) {
    return millis();
}

}  // namespace

const fly_bsp::Ops& fly_hw_bsp() {
    static const fly_bsp::Ops ops = [] {
        fly_bsp::Ops o = {};
        o.diag_pending = op_diag_pending;
        o.diag_take = op_diag_take;
        o.diag_sticky = op_diag_sticky;
        o.diag_clear = op_diag_clear;
        o.sg_read = op_sg_read;
        o.reg_write = op_reg_write;
        o.reg_read = op_reg_read;
        o.set_stall_guard = op_set_stall_guard;
        o.set_tcoolthrs = op_set_tcoolthrs;
        o.set_currents = op_set_currents;
        o.set_spread_cycle = op_set_spread_cycle;
        o.stepper_start = op_stepper_start;
        o.stepper_stop = op_stepper_stop;
        o.stepper_abort = op_stepper_abort;
        o.stepper_set_position = op_stepper_set_position;
        o.stepper_stopped = op_stepper_stopped;
        o.stepper_enable = op_stepper_enable;
        o.stepper_position = op_stepper_position;
        o.stepper_configure = op_stepper_configure;
        o.driver_ready = op_driver_ready;
        o.drivers_enable = op_drivers_enable;
        o.request_bootloader_reset = op_request_bootloader_reset;
        o.now_ms = op_now_ms;
        return o;
    }();
    return ops;
}

bool fly_hw_diag_level(uint8_t axis) {
    const bsp::Ops& o = bsp::ops();
    return o.gpio_read(o.ctx, o.diag_pin(o.ctx, axis));
}
