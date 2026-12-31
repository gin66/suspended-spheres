#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Precaution policy for the Fly node: the runtime endstop guard and the
// bootloader entry order. Pure over the BSP. No Arduino, no Pico SDK, no
// FastAccelStepper.

namespace fly_precaution {

struct GuardAction {
    uint8_t abort_mask;       // running axes whose DIAG latch is set
    uint8_t invalidate_mask;  // the same axes: drop their home reference
    bool stop_generators;     // true when abort_mask is non-zero
    bool fault;               // true in the same case
};

// `latch_mask` is the set of DIAG rising-edge latches; `running_mask` is the
// set of axes whose stepper is running. An event on a non-running axis
// produces an empty action.
GuardAction guard_on_diag(uint8_t latch_mask, uint8_t running_mask);

// Thermal / driver-error emergency. DIAG is active-high and is asserted by a
// stall or by a driver error (overtemperature, short to GND / low-side short,
// power-stage disable). The registers decide (todo/15): after the hold the
// policy samples DRV_STATUS and classifies from bits whose read succeeded.
// OT/OTPW or power-stage short bits trip the emergency stop; a held DIAG
// with clean, valid registers is a suspect DIAG net (jumper removed / wiring)
// and is reported without stopping or latching; an unreadable sample stays a
// conservative driver-error trip.
//
// The policy is a pure state machine over the held DIAG mask. On the hold
// expiry it asks the caller for one fresh DRV_STATUS sample (the production
// loop does no UART work while moving), then classifies the event as thermal,
// a driver error, or a wiring suspect from that sample and the MCU
// temperature. A real trip stays latched; only constructing a fresh state (a
// power cycle) clears it. The suspect state clears when the line goes low.
constexpr uint32_t kThermalHoldMs = 1000;
constexpr int8_t kThermalMcuTempC = 85;

enum class ThermalKind : uint8_t { None, Thermal, DriverError };

struct ThermalFacts {
    uint32_t now_ms;
    uint8_t diag_present_mask;  // live DIAG level per axis (not the edge latch)
    int8_t mcu_temp_c;
    // During a homing search DIAG is the endstop: a held level without a
    // thermal flag must not trip. The sample is still taken, so an actual
    // overtemperature during homing is still caught.
    bool homing_busy;
};

struct ThermalState {
    bool latched = false;
    bool timing = false;
    bool sampled = false;
    bool drivers_disabled = false;
    uint32_t first_ms = 0;
    uint8_t ot_mask = 0;
    uint8_t otpw_mask = 0;
    // Non-thermal driver fault bits per axis (s2ga/s2gb/s2vsa/s2vsb: short
    // to GND / low-side short, the bits that disable the power stage). From
    // the same DRV_STATUS sample as ot/otpw (todo/15).
    uint8_t fault_mask = 0;
    uint8_t valid_mask = 0;  // axes whose DRV_STATUS read succeeded this sample
    // Axes whose DIAG line is held high while their registers read clean:
    // the driver is healthy, so the DIAG net itself is suspect (jumper
    // removed / wiring). Reported, never latched, cleared when the line
    // goes low (todo/15, bench 27 Dec).
    uint8_t suspect_mask = 0;
    ThermalKind kind = ThermalKind::None;
};

struct ThermalAction {
    bool trip = false;    // latch this iteration: fire the emergency effects
    bool latched = false; // latched (trip or earlier): keep the board stopped
    bool sample = false;  // caller must refresh DRV_STATUS for these axes
    ThermalKind kind = ThermalKind::None;
    uint8_t suspect_set = 0;   // axes newly reported as DIAG-wiring suspect
    uint8_t suspect_clear = 0; // axes whose DIAG line returned low
};

ThermalAction thermal_step(const ThermalFacts& facts, ThermalState* state);

// Supply the fresh DRV_STATUS sample the policy asked for. `valid_mask` is
// the set of axes whose read succeeded in this sample; an axis that failed
// is not trusted for classification. `fault_mask` carries the non-thermal
// driver fault bits (power-stage shorts) from the same sample. Call only
// after a `sample` action.
void thermal_sample(ThermalState* state, uint8_t ot_mask, uint8_t otpw_mask,
                    uint8_t valid_mask, uint8_t fault_mask = 0);

// One poll of the "stop, wait until stopped, disable, then reset" order.
// Returns true only in the poll that disables the drivers and requests the
// reset (the hardware does not return from the reset).
bool bootloader_step(const fly_bsp::Ops& ops);

}  // namespace fly_precaution
