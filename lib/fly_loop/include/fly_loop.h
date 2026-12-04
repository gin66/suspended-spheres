#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "motion_core.h"

// Loop composition for the Fly node: the policies the live loop runs every
// iteration. Pure over an explicit facts struct and a caller-owned State.
// No Arduino, no Pico SDK, no Serial, no GPIO. The wiring in
// rp2040/src/hw_untested/main.cpp applies the effects in order and keeps the
// pacing delays; the effect list is the single source of the loop's order
// and exclusions (motion_streaming_whitepaper §5.8.2). The reinit TMC begin
// is the one effect whose result the caller supplies: fly_loop emits it, the
// caller runs tmc2209::begin() and then replaces `node_state` with
// reinit_state(begin_result).
//
// Pending frames are already unpacked by the caller (decoded values in the
// facts struct); this library never sees raw CAN bytes.

namespace fly_node {
struct Heartbeat;
}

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
    uint8_t axis_running_mask = 0; // stepper running, bit per axis
    uint8_t supply_lost_mask = 0;  // bit per axis: VM absent / charge pump low
    uint8_t diag_latch_mask = 0;   // DIAG rising-edge latches
    int board_id = -1;             // assignment; < 0 means unidentified
    uint8_t current_state = MC_STATUS_IDLE;  // before this iteration
    bool homing_faulted = false;   // the homing machine has faulted
    uint32_t playback_fault_flags = 0;
    bool reinit_requested = false; // the bench console asked to re-init
    bool bootloader_pending = false; // bootloader_step has not finished
};

enum class EffectKind : uint8_t {
    BootloaderStep,        // the only effect while bootloader_pending
    DiagAbortAxes,         // `mask` = axes to abort
    DiagStopGenerators,    // stop playback, stop sine, cancel span
    DiagInvalidateHomes,   // `mask` = axes whose home bits to clear
    DiagFault,             // node state becomes FAULT
    PlaybackPoll,
    SinePoll,
    SupplyLoss,            // VM-loss edge: disable axes, tmc_ready 0, WAIT_DRIVER
    TmcPoll,               // only while homing is idle
    HomingPoll,
    SpanPoll,
    ReinitAbortHoming,     // homing::abort, not cancel
    ReinitStopAllAxes,
    ReinitDisableAllAxes,
    ReinitTmcBegin,        // caller runs tmc2209::begin(); result overrides state
    HeartbeatReset,        // status/health/position reset (board_id < 0)
    HeartbeatStatusSend,   // due, per fly_node::heartbeat_status
    HeartbeatHealthSend,   // due, per fly_node::heartbeat_health
    HeartbeatPositionSend, // due, per fly_node::heartbeat_position
};

constexpr uint8_t kMaxEffects = 24;

struct Effect {
    EffectKind kind;
    uint8_t mask = 0;   // DiagAbortAxes / DiagInvalidateHomes
};

struct Effects {
    Effect effects[kMaxEffects];
    uint8_t count = 0;
    // Derived final node state for this iteration. Not meaningful after the
    // caller applies ReinitTmcBegin: replace it with reinit_state(result).
    uint8_t node_state = MC_STATUS_IDLE;
    // VM-loss side effects (SupplyLoss effect): the loss edge disables every
    // axis, forces tmc_ready to 0 and requests WAIT_DRIVER. The recovery
    // edge only forces tmc_ready to 0 so the idle retry re-runs bring-up.
    bool disable_axes = false;
    bool tmc_ready_changed = false;
    uint8_t tmc_ready = 0;
    bool wait_driver = false;
};

// The one-iteration policy. `status_beat`, `health_beat` and `position_beat`
// are the caller-owned fly_node::Heartbeat cadences; they are called with the
// derived node state and mutated on the due path, exactly as the live loop
// calls them. `now_ms` is the same millis() the points use.
//
// When bootloader_pending is set, the returned list is exactly
// [BootloaderStep] and nothing else: no DIAG, playback, tmc, homing, span,
// reinit, heartbeats, or derive. Otherwise the list is, in order:
//   DiagGuard effects (only while homing is idle), PlaybackPoll, SinePoll,
//   SupplyLoss (only on an edge), TmcPoll (only while homing is idle),
//   HomingPoll, SpanPoll, Reinit effects (only when requested), Heartbeats.
// A DIAG mask while homing is busy produces no abort. A possible abort puts
// abort, stop-generators, invalidate-homes and fault ahead of everything.
Effects poll(uint32_t now_ms, const Facts& facts, State& state,
             fly_node::Heartbeat* status_beat,
             fly_node::Heartbeat* health_beat,
             fly_node::Heartbeat* position_beat);

// Final node state after a reinit TMC begin. IDLE only when every driver
// answered; otherwise WAIT_DRIVER.
uint8_t reinit_state(uint8_t tmc_begin_result);

}  // namespace fly_loop
