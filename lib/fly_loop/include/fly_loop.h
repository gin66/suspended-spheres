#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Loop composition for the Fly node: the policies the live loop runs every
// iteration. Pure over an explicit facts struct and a caller-owned State.
// No Arduino, no Pico SDK, no Serial, no GPIO. The wiring in
// rp2040/src/hw_untested/main.cpp applies the effects and keeps the pacing
// delays.
//
// Pending frames are already unpacked by the caller (decoded values in the
// facts struct); this library never sees raw CAN bytes.

namespace fly_loop {

// Once-per-second cadence for the supply-loss guard. The caller advances
// `last_check_ms` only when the guard's condition is met.
constexpr uint32_t kSupplyCheckMs = 1000;

// Complete readiness: a bit per axis, all axes ready.
inline constexpr uint8_t kTmcAll = (uint8_t)((1u << fly_bsp::kAxisCount) - 1u);

struct State {
    uint32_t last_check_ms = 0;   // last time the supply guard ran
    bool supply_lost = false;     // the guard has latched a loss
};

struct Facts {
    uint8_t tmc_ready = 0;        // bit per axis; must be kTmcAll to sample
    bool homing_busy = false;
    bool span_busy = false;
    bool playback_active = false;
    bool sine_active = false;
    bool any_axis_running = false;
    uint8_t supply_lost_mask = 0; // bit per axis: VM absent / charge pump low
    uint8_t diag_latch_mask = 0;  // DIAG rising-edge latches (later steps)
};

struct Effects {
    bool disable_axes = false;    // disable every axis (VM-loss edge)
    bool tmc_ready_changed = false; // `tmc_ready` below is the new value
    uint8_t tmc_ready = 0;
    bool wait_driver = false;     // force MC_STATUS_WAIT_DRIVER
};

// Sampled on a kSupplyCheckMs cadence only when the TMC was fully ready and
// homing, span, playback, sine and stepping are all idle. On a non-zero loss
// mask the first sample while idle returns disable_all_axes, tmc_ready 0 and
// wait_driver; a repeat sample in the same lost state emits nothing. On a
// zero mask after a loss, the lost flag clears and tmc_ready goes to 0 so
// the idle retry re-runs the TMC bring-up. It does not enable the axes.
Effects poll(uint32_t now_ms, const Facts& facts, State& state);

}  // namespace fly_loop
