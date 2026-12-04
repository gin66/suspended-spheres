#include "fly_loop.h"

#include "fly_node.h"
#include "fly_safety.h"

namespace fly_loop {

namespace {

void add_effect(Effects& effects, EffectKind kind, uint8_t mask = 0) {
    if (effects.count >= kMaxEffects) {
        return;
    }
    effects.effects[effects.count] = {kind, mask};
    ++effects.count;
}

}  // namespace

Effects poll(uint32_t now_ms, const Facts& facts, State& state,
             fly_node::Heartbeat* status_beat,
             fly_node::Heartbeat* health_beat,
             fly_node::Heartbeat* position_beat) {
    // Bootloader pending: the step is the only effect. No DIAG, playback,
    // sine, tmc, homing, span, reinit or heartbeats run.
    if (facts.bootloader_pending) {
        Effects effects;
        effects.node_state = facts.current_state;
        add_effect(effects, EffectKind::BootloaderStep);
        return effects;
    }

    Effects effects;

    // DIAG guard: considered only while homing is idle. A DIAG edge owned by
    // the endstop search (homing busy) is not an abort.
    bool guard_fault = false;
    if (!facts.homing_busy) {
        const fly_safety::GuardAction guard =
            fly_safety::guard_on_diag(facts.diag_latch_mask,
                                      facts.axis_running_mask);
        if (guard.abort_mask != 0) {
            add_effect(effects, EffectKind::DiagAbortAxes, guard.abort_mask);
            add_effect(effects, EffectKind::DiagStopGenerators);
            add_effect(effects, EffectKind::DiagInvalidateHomes,
                       guard.invalidate_mask);
            add_effect(effects, EffectKind::DiagFault);
            guard_fault = guard.fault;
        }
    }

    add_effect(effects, EffectKind::PlaybackPoll);
    add_effect(effects, EffectKind::SinePoll);

    // VM-loss guard: idle and fully ready, one-second cadence. An edge on
    // the loss mask disables every axis and forces WAIT_DRIVER; a recovery
    // only forces tmc_ready to 0 so the idle retry re-runs bring-up.
    const bool idle = !facts.homing_busy && !facts.span_busy &&
                      !facts.playback_active && !facts.sine_active &&
                      (facts.axis_running_mask & ((uint8_t)(1u << fly_bsp::kAxisCount) - 1u)) == 0;
    if (facts.tmc_ready == kTmcAll && idle &&
        (uint32_t)(now_ms - state.last_check_ms) >= kSupplyCheckMs) {
        state.last_check_ms = now_ms;
        const uint8_t lost = facts.supply_lost_mask & ((uint8_t)(1u << fly_bsp::kAxisCount) - 1u);
        if (lost != 0 && !state.supply_lost) {
            state.supply_lost = true;
            add_effect(effects, EffectKind::SupplyLoss);
            effects.disable_axes = true;
            effects.tmc_ready_changed = true;
            effects.tmc_ready = 0;
            effects.wait_driver = true;
        } else if (lost == 0 && state.supply_lost) {
            state.supply_lost = false;
            add_effect(effects, EffectKind::SupplyLoss);
            effects.tmc_ready_changed = true;
            effects.tmc_ready = 0;
        }
    }

    // tmc2209::poll is absent while homing is busy (homing owns the axis).
    if (!facts.homing_busy) {
        add_effect(effects, EffectKind::TmcPoll);
    }

    add_effect(effects, EffectKind::HomingPoll);
    add_effect(effects, EffectKind::SpanPoll);

    if (facts.reinit_requested) {
        add_effect(effects, EffectKind::ReinitAbortHoming);
        add_effect(effects, EffectKind::ReinitStopAllAxes);
        add_effect(effects, EffectKind::ReinitDisableAllAxes);
        add_effect(effects, EffectKind::ReinitTmcBegin);
    }

    // Derive the final node state after the frame effects of this iteration.
    // A home that start accepted leaves homing busy, which derive maps to
    // HOMING. A guard fault wins over derive.
    uint8_t state_final = fly_node::derive_node_state(
        facts.span_busy, facts.homing_busy, facts.homing_faulted,
        facts.playback_fault_flags, facts.tmc_ready == kTmcAll,
        facts.playback_active, facts.current_state);
    if (guard_fault) {
        state_final = MC_STATUS_FAULT;
    }
    if (effects.wait_driver) {
        // The VM-loss edge forces the panel to WAIT_DRIVER.
        state_final = MC_STATUS_WAIT_DRIVER;
    }
    effects.node_state = state_final;

    // Heartbeats: the caller-supplied cadence via the existing fly_node
    // heartbeat functions. They are called with the derived node state.
    if (facts.board_id < 0) {
        fly_node::heartbeat_reset(status_beat);
        fly_node::heartbeat_reset(health_beat);
        fly_node::heartbeat_reset(position_beat);
        add_effect(effects, EffectKind::HeartbeatReset);
    } else {
        if (fly_node::heartbeat_status(status_beat, facts.board_id,
                                       effects.node_state, now_ms)) {
            add_effect(effects, EffectKind::HeartbeatStatusSend);
        }
        if (fly_node::heartbeat_health(health_beat, facts.board_id, now_ms)) {
            add_effect(effects, EffectKind::HeartbeatHealthSend);
        }
        if (fly_node::heartbeat_position(position_beat, facts.board_id, now_ms)) {
            add_effect(effects, EffectKind::HeartbeatPositionSend);
        }
    }

    return effects;
}

uint8_t reinit_state(uint8_t tmc_begin_result) {
    return tmc_begin_result == kTmcAll ? MC_STATUS_IDLE : MC_STATUS_WAIT_DRIVER;
}

}  // namespace fly_loop
