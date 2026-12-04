#include "fly_bsp_hw.h"

#include <Arduino.h>
#include <FastAccelStepper.h>

#include "bsp.h"
#include "katapult_enter.h"
#include "stepper_axes.h"
#include "stepper_core.h"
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

// The live DIAG pin level. Same GPIO the latch is taken from; this call does
// not read or acknowledge the edge register, so a running home's edge stays.
bool op_diag_level(void*, uint8_t axis) {
    const bsp::Ops& o = bsp::ops();
    return o.gpio_read(o.ctx, o.diag_pin(o.ctx, axis));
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

void force_stop_fn(void* ctx) {
    static_cast<FastAccelStepper*>(ctx)->forceStop();
}

void resume_commands_fn(void* ctx) {
    static_cast<FastAccelStepper*>(ctx)->resumeCommands();
}

void set_position_fn(void* ctx, int32_t position) {
    static_cast<FastAccelStepper*>(ctx)->setCurrentPosition(position);
}

// Never called by the accept path; declared for the contract double.
int32_t get_position_fn(void* ctx) {
    return static_cast<FastAccelStepper*>(ctx)->getCurrentPosition();
}

const stepper_core::RebaseOps kRebaseOps = {
    force_stop_fn, resume_commands_fn, set_position_fn, get_position_fn};

void op_stepper_abort(void*, uint8_t axis) {
    FastAccelStepper* stepper = stepper_axes::axis(axis);
    if (stepper != nullptr) {
        // Stop the generator: forceStop() ends the ramp and drains the queue,
        // resumeCommands() re-arms it so the backoff move is accepted. No
        // position rebase (that is the set_position effect), no
        // getCurrentPosition (it suspends the call and drops the move).
        stepper_core::stop_generator(kRebaseOps, stepper);
    }
}

void op_stepper_set_position(void*, uint8_t axis, int32_t position) {
    // Rebase the commanded position with setCurrentPosition — never
    // forceStopAndNewPosition (it suspends the next command and drops the
    // backoff move) and never getCurrentPosition (it suspends the call).
    FastAccelStepper* stepper = stepper_axes::axis(axis);
    if (stepper != nullptr) {
        stepper_core::rebase_position(kRebaseOps, stepper, position);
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
        o.diag_level = op_diag_level;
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
