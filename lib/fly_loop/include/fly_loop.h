#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "fly_node.h"
#include "fly_precaution.h"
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

// One DRV_STATUS read every kTmcStatusPeriodMs, round-robin over the ready
// drivers. One register frame (~650 us) each, so the worst-case interrupt
// mask is one read, and each axis is refreshed once per second. This feeds
// the health frame's OT/OTPW and the cached supply-loss mask without the six
// reads of refresh().
constexpr uint32_t kTmcStatusPeriodMs = 250;

// Complete readiness: a bit per axis, all axes ready.
inline constexpr uint8_t kTmcAll = (uint8_t)((1u << fly_bsp::kAxisCount) - 1u);

struct State {
    uint32_t last_check_ms = 0;   // last time the supply guard ran
    bool supply_lost = false;     // the guard has latched a loss
    fly_precaution::ThermalState thermal;  // held-DIAG emergency latch
    uint32_t tmc_status_next_ms = 0;   // round-robin DRV_STATUS poll slot
    uint8_t tmc_status_axis = 0;       // next axis to poll
};

struct Facts {
    uint8_t tmc_ready = 0;        // bit per axis; must be kTmcAll to sample
    bool homing_busy = false;
    bool span_busy = false;
    bool playback_active = false;
    bool sine_active = false;
    uint8_t axis_running_mask = 0; // stepper running, bit per axis
    uint8_t supply_lost_mask = 0;  // bit per axis: DRV_STATUS unreadable (VM absent)
    uint8_t diag_latch_mask = 0;   // DIAG rising-edge latches
    uint8_t diag_present_mask = 0; // DIAG held per axis (sticky level)
    int8_t mcu_temp_c = 0;         // MCU temperature for the thermal classify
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
    ThermalStopGenerators, // stop playback/span and drop sine state, no axis abort
    ThermalDecelerate,     // `mask` = running axes: stopMove with deceleration
    ThermalDisableDrivers, // standstill reached: clear queue, then ENN high
    ThermalSample,         // `mask` = axes whose DRV_STATUS the caller refreshes
    DiagSuspectSet,        // `mask` = axes: DIAG held high, registers clean (todo/15)
    DiagSuspectClear,      // `mask` = axes: DIAG line returned low
    TmcStatusPoll,         // `mask` = one axis: cheap DRV_STATUS refresh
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
    // Held-DIAG thermal emergency. Once set the caller must discard every
    // motion/animation command until a power cycle.
    bool thermal_latched = false;
    bool thermal_trip = false;   // true only in the iteration that latches
    fly_precaution::ThermalKind thermal_kind = fly_precaution::ThermalKind::None;
};

// The one-iteration policy. `status_beat`, `health_beat` and `position_beat`
// are the caller-owned fly_node::Heartbeat cadences; they are called with the
// derived node state and mutated on the due path, exactly as the live loop
// calls them. `now_ms` is the same millis() the points use.
//
// When bootloader_pending is set, the returned list is exactly
// [BootloaderStep] and nothing else: no DIAG, playback, tmc, homing, span,
// reinit, heartbeats, or derive. Otherwise the list is, in order:
//   ThermalSample (while a held DIAG is being classified),
//   DiagGuard effects (only while homing is idle), PlaybackPoll, SinePoll,
//   SupplyLoss (only on an edge), TmcPoll (only while homing is idle),
//   HomingPoll, SpanPoll, TmcStatusPoll (round-robin, once per 250 ms),
//   Reinit effects (only when requested), Heartbeats.
// A DIAG mask while homing is busy produces no abort. A possible abort puts
// abort, stop-generators, invalidate-homes and fault ahead of everything.
// When the thermal latch is set, the list is the whole-board stop (once) and
// the heartbeats only: no poll, reinit, supply or DIAG guard runs.
Effects poll(uint32_t now_ms, const Facts& facts, State& state,
             fly_node::Heartbeat* status_beat,
             fly_node::Heartbeat* health_beat,
             fly_node::Heartbeat* position_beat);

// Final node state after a reinit TMC begin. IDLE only when every driver
// answered; otherwise WAIT_DRIVER.
uint8_t reinit_state(uint8_t tmc_begin_result);

// --- Frame fan-out (decoded CAN frame -> ordered effects) ---------------
// STOP/REIDENTIFY, MOTOR_ENABLE/DISABLE, HOME, ENTER_BOOTLOADER, and the
// jog/move-to fan-out. `fly_node` keeps the pure planners; this composition
// keeps the order and the state question in one host-tested place
// (motion_streaming_whitepaper §5.8.2, doc/rp2040_audit.md §4.1).

enum class FrameKind : uint8_t {
    Stop,
    Reidentify,
    MotorEnable,
    MotorDisable,
    Bootloader,
    Jog,
    MoveTo,
    Home,
};

struct FrameFacts {
    FrameKind kind = FrameKind::Stop;
    uint8_t axis_mask = 0;
    bool jog_up = false;      // Jog only
    uint16_t distance_mm = 0; // Jog distance; MoveTo target (mm)
    uint16_t speed_mm_s = 0;  // Jog
    mc_home_t home = {};      // Home only
    // Jog/MoveTo: per-axis facts filled from the driver by the caller,
    // including current_steps. fly_loop never calls currentPosition itself.
    const fly_node::AxisFacts* axis_facts = nullptr;
    // Home: caller-supplied calibration; fly_loop never queries hardware.
    const uint16_t (*microsteps)[MC_AXIS_COUNT] = nullptr;
    const int32_t (*steps_per_mm_q16)[MC_AXIS_COUNT] = nullptr;
};

enum class FrameEffectKind : uint8_t {
    CancelSpan,
    CancelHoming,
    StopPlayback,
    StopSine,
    StopAxes,    // `mask` = resolved axis mask
    DisableAxes, // `mask` = resolved axis mask
    EnableAxes,  // `mask` = resolved axis mask
    StartSpan,   // `mask` = span axis; turns in `HomePlan::span_turns`
    StartHoming, // normal home; use `HomePlan` for config overrides
};

struct FrameEffect {
    FrameEffectKind kind;
    uint8_t mask = 0;
};

constexpr uint8_t kMaxFrameEffects = 12;

struct FrameEffects {
    FrameEffect effects[kMaxFrameEffects];
    uint8_t count = 0;
    // Jog/MoveTo: the fly_node plans, applied by the caller.
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    uint8_t plan_count = 0;
    // Home: the decoded plan. span_axis/span_turns are valid only for Span.
    fly_node::HomePlan home = {};
    bool start_pending = false;        // Home: caller must run the start
    bool bootloader_pending = false;   // Bootloader
    bool node_state_set = false;       // Stop/Reidentify/MoveTo
    uint8_t node_state = MC_STATUS_IDLE;
};

// The ordered effects for one decoded frame. The caller applies
// `effects` in order. For Home with kind Span or Normal, `start_pending` is
// true and the caller must run the start (span_measure::start with
// `home.span_axis`/`home.span_turns`, or homing::start with the config
// built from `home`); `home_frame_state` turns the caller's start result
// into the node state to store. HomeKind::Reject returns no start and leaves
// the node state alone. Reidentify is the STOP path with every axis mask.
FrameEffects frame_effects(const FrameFacts& facts);

// HOME accepted -> HOMING; rejected -> the state the caller already had.
inline uint8_t home_frame_state(bool start_accepted, uint8_t previous_state) {
    return start_accepted ? MC_STATUS_HOMING : previous_state;
}

}  // namespace fly_loop
