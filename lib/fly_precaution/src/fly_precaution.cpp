#include "fly_precaution.h"

namespace fly_precaution {

GuardAction guard_on_diag(uint8_t latch_mask, uint8_t running_mask) {
    GuardAction action = {};
    action.abort_mask = (uint8_t)(latch_mask & running_mask) &
                        (uint8_t)((1u << fly_bsp::kAxisCount) - 1u);
    action.invalidate_mask = action.abort_mask;
    action.stop_generators = action.abort_mask != 0;
    action.fault = action.abort_mask != 0;
    return action;
}

ThermalAction thermal_step(const ThermalFacts& facts, ThermalState* state) {
    ThermalAction action = {};
    action.kind = state->kind;
    if (state->latched) {
        action.latched = true;
        return action;
    }

    const uint8_t diag = (uint8_t)(facts.diag_present_mask & 0x0Fu);
    if (diag == 0) {
        if (state->suspect_mask != 0) {
            action.suspect_clear = state->suspect_mask;
            state->suspect_mask = 0;
        }
        state->timing = false;
        state->sampled = false;
        state->first_ms = 0;
        return action;
    }

    if (!state->timing) {
        state->timing = true;
        state->sampled = false;
        state->first_ms = facts.now_ms;
        return action;
    }

    if (!state->sampled) {
        if ((uint32_t)(facts.now_ms - state->first_ms) >= kThermalHoldMs) {
            action.sample = true;
        }
        return action;
    }

    // The registers decide (todo/15): only bits from a DRV_STATUS read that
    // succeeded this sample are trusted. OT/OTPW anywhere in the trusted set
    // is thermal; power-stage short bits are a driver error. A held DIAG with
    // clean, valid registers is not a driver fault at all: the driver is
    // healthy, so the DIAG net itself is suspect (jumper removed / wiring).
    const uint8_t fresh = (uint8_t)(state->valid_mask & diag);
    const uint8_t trusted = state->valid_mask;
    ThermalKind kind = ThermalKind::None;
    if ((((state->ot_mask | state->otpw_mask) & trusted) != 0) ||
        (facts.mcu_temp_c >= kThermalMcuTempC)) {
        kind = ThermalKind::Thermal;
    }
    if (kind == ThermalKind::Thermal) {
        state->latched = true;
        state->kind = kind;
        action.trip = true;
        action.latched = true;
        action.kind = kind;
        return action;
    }

    if (facts.homing_busy) {
        // The search is pressing the stop, not faulting. Keep the sample
        // watch alive: re-arm the hold so a later OT still trips. If any
        // held-DIAG axis did not read, do not call it an endstop either.
        state->first_ms = facts.now_ms;
        state->sampled = false;
        return action;
    }

    if ((state->fault_mask & trusted) != 0) {
        kind = ThermalKind::DriverError;
        state->latched = true;
        state->kind = kind;
        action.trip = true;
        action.latched = true;
        action.kind = kind;
        return action;
    }

    if (fresh == diag) {
        // Clean, valid registers on every held axis: report the suspect DIAG
        // lines, do not stop and do not latch (bench 27 Dec: pulling the
        // jumper pulled the line high through the board pull-up while
        // DRV_STATUS stayed clean — the old policy latched a driver-error
        // emergency stop and demanded a power cycle for that). Re-arm the
        // hold: the registers keep being watched, and a real fault that
        // appears while the line stays high still trips (PR19).
        action.suspect_set = (uint8_t)(diag & (uint8_t)~state->suspect_mask);
        state->suspect_mask |= diag;
        state->first_ms = facts.now_ms;
        state->sampled = false;
        return action;
    }

    // A held axis could not be read: untrusted, stay conservative.
    kind = ThermalKind::DriverError;
    state->latched = true;
    state->kind = kind;
    action.trip = true;
    action.latched = true;
    action.kind = kind;
    return action;
}

void thermal_sample(ThermalState* state, uint8_t ot_mask, uint8_t otpw_mask,
                    uint8_t valid_mask, uint8_t fault_mask) {
    state->ot_mask = ot_mask;
    state->otpw_mask = otpw_mask;
    state->fault_mask = fault_mask;
    state->valid_mask = (uint8_t)(valid_mask & 0x0Fu);
    state->sampled = true;
}

bool bootloader_step(const fly_bsp::Ops& ops) {
    uint8_t moving = 0;
    for (uint8_t axis = 0; axis < fly_bsp::kAxisCount; ++axis) {
        if (!ops.stepper_stopped(ops.ctx, axis)) {
            moving |= (uint8_t)(1u << axis);
        }
    }
    if (moving != 0) {
        for (uint8_t axis = 0; axis < fly_bsp::kAxisCount; ++axis) {
            if ((moving & (uint8_t)(1u << axis)) != 0) {
                ops.stepper_stop(ops.ctx, axis);
            }
        }
        return false;
    }
    ops.drivers_enable(ops.ctx, false);
    ops.request_bootloader_reset(ops.ctx);
    return true;
}

}  // namespace fly_precaution
