#include "fly_loop.h"

#include "fly_node.h"
#include "fly_precaution.h"

namespace fly_loop {

namespace {

void add_effect(Effects& effects, EffectKind kind, uint8_t mask = 0) {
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

    // Held-DIAG thermal emergency: a DIAG that stays asserted for
    // kThermalHoldMs stops the whole board and stays latched until a power
    // cycle. The per-edge DIAG guard below is unchanged; this escalation only
    // adds the held-level trip and its recovery rule.
    const fly_precaution::ThermalFacts thermal_facts = {
        now_ms, facts.diag_present_mask, facts.mcu_temp_c, facts.homing_busy};
    const fly_precaution::ThermalAction thermal =
        fly_precaution::thermal_step(thermal_facts, &state.thermal);
    const bool thermal_lock = thermal.latched;

    // DIAG guard: considered only while homing is idle. A DIAG edge owned by
    // the endstop search (homing busy) is not an abort.
    bool guard_fault = false;

    if (thermal_lock) {
        const uint8_t all = (uint8_t)((1u << fly_bsp::kAxisCount) - 1u);
        const uint8_t running = (uint8_t)(facts.axis_running_mask & all);
        if (thermal.trip) {
            add_effect(effects, EffectKind::ThermalStopGenerators);
            add_effect(effects, EffectKind::DiagInvalidateHomes, all);
            add_effect(effects, EffectKind::DiagFault);
            effects.thermal_trip = true;
        }
        // Decelerate anything still moving; once the board is at standstill,
        // raise ENN so the drivers cool. Disabling while moving would drop a
        // suspended ball, so the two steps are ordered.
        if (running != 0) {
            add_effect(effects, EffectKind::ThermalDecelerate, all);
        } else if (!state.thermal.drivers_disabled) {
            add_effect(effects, EffectKind::ThermalDisableDrivers);
            state.thermal.drivers_disabled = true;
        }
    } else {
        if (thermal.sample) {
            add_effect(effects, EffectKind::ThermalSample,
                       (uint8_t)(facts.diag_present_mask &
                                 ((1u << fly_bsp::kAxisCount) - 1u)));
        }
        // todo/15: a held DIAG with clean, valid driver registers is a broken
        // DIAG connection (jumper/wiring), reported without stopping.
        if (thermal.suspect_set != 0) {
            add_effect(effects, EffectKind::DiagSuspectSet, thermal.suspect_set);
        }
        if (thermal.suspect_clear != 0) {
            add_effect(effects, EffectKind::DiagSuspectClear,
                       thermal.suspect_clear);
        }

        if (!facts.homing_busy) {
            const fly_precaution::GuardAction guard =
                fly_precaution::guard_on_diag(facts.diag_latch_mask,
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

        // VM-loss guard: fully ready, one-second cadence. The mask is the
        // cached result of the round-robin DRV_STATUS poll, so this now also
        // runs while the axes move. It is not run while homing owns an axis:
        // DRV_STATUS reads fail transiently during a search
        // and the crawl back-down, so disabling then would kill an in-flight
        // home (the same exemption as the DIAG guard and tmc2209::poll).

        // (three) so a single lost frame is not a loss. An edge disables every
        // axis and forces WAIT_DRIVER; a recovery forces tmc_ready to 0 so the
        // idle retry re-runs bring-up.
        if (!facts.homing_busy && facts.tmc_ready == kTmcAll &&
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

        // Cheap DRV_STATUS round-robin: one axis per 250 ms. Placed after the
        // polls so the DIAG/homing order ahead of it is unchanged.
        if ((int32_t)(now_ms - state.tmc_status_next_ms) >= 0) {
            const uint8_t ready = (uint8_t)(facts.tmc_ready &
                                            ((1u << fly_bsp::kAxisCount) - 1u));
            for (uint8_t k = 0; k < fly_bsp::kAxisCount; ++k) {
                const uint8_t axis =
                    (uint8_t)((state.tmc_status_axis + k) %
                              fly_bsp::kAxisCount);
                const uint8_t bit = (uint8_t)(1u << axis);
                if ((ready & bit) != 0) {
                    add_effect(effects, EffectKind::TmcStatusPoll, bit);
                    state.tmc_status_axis =
                        (uint8_t)((axis + 1) % fly_bsp::kAxisCount);
                    state.tmc_status_next_ms = now_ms + kTmcStatusPeriodMs;
                    break;
                }
            }
        }

        if (facts.reinit_requested) {
            add_effect(effects, EffectKind::ReinitAbortHoming);
            add_effect(effects, EffectKind::ReinitStopAllAxes);
            add_effect(effects, EffectKind::ReinitDisableAllAxes);
            add_effect(effects, EffectKind::ReinitTmcBegin);
        }
    }

    // Derive the final node state after the frame effects of this iteration.
    // A home that start accepted leaves homing busy, which derive maps to
    // HOMING. A guard fault or the thermal latch wins over derive.
    uint8_t state_final = fly_node::derive_node_state(
        facts.span_busy, facts.homing_busy, facts.homing_faulted,
        facts.playback_fault_flags, facts.tmc_ready == kTmcAll,
        facts.playback_active, facts.current_state);
    if (guard_fault) {
        state_final = MC_STATUS_FAULT;
    }
    if (thermal_lock) {
        state_final = MC_STATUS_FAULT;
    }
    if (effects.wait_driver) {
        // The VM-loss edge forces the panel to WAIT_DRIVER.
        state_final = MC_STATUS_WAIT_DRIVER;
    }
    effects.node_state = state_final;
    effects.thermal_latched = thermal_lock;
    effects.thermal_kind = state.thermal.kind;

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

namespace fly_loop {

namespace {

constexpr fly_node::AxisFacts empty_facts[MC_AXIS_COUNT] = {};
constexpr uint16_t empty_microsteps[MC_AXIS_COUNT] = {};
constexpr int32_t empty_q16[MC_AXIS_COUNT] = {};

void add_frame_effect(FrameEffects& fx, FrameEffectKind kind, uint8_t mask = 0) {
    fx.effects[fx.count] = {kind, mask};
    ++fx.count;
}

uint8_t resolved_mask(uint8_t mask) {
    return mask == 0 ? (uint8_t)MC_AXIS_MASK_ALL : mask;
}

/* The axes a jog/move-to plan actually moves. begin() disables every output
 * at boot and HOME/sine auto-enable, so a manual command auto-enables its own
 * axes too: without this the state machine runs and the counter
 * counts while the ball hangs. Only the planned axes are enabled — a zero
 * mask would enable every axis — and an empty plan enables nothing. The
 * driver-ready interlock is applied where the effect runs, as for
 * MOTOR_ENABLE. */
uint8_t planned_mask(const FrameEffects& fx) {
    uint8_t mask = 0;
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        mask |= (uint8_t)(1u << fx.plans[k].axis);
    }
    return mask;
}

void add_plan_enable(FrameEffects& fx) {
    const uint8_t mask = planned_mask(fx);
    if (mask != 0) {
        add_frame_effect(fx, FrameEffectKind::EnableAxes, mask);
    }
}

}  // namespace

FrameEffects frame_effects(const FrameFacts& facts) {
    FrameEffects fx;

    switch (facts.kind) {
    case FrameKind::Stop:
    case FrameKind::Reidentify: {
        const fly_node::StopPlan plan = fly_node::plan_stop(facts.axis_mask);
        for (uint8_t k = 0; k < plan.count; ++k) {
            const fly_node::StopAction action = plan.actions[k];
            if (action == fly_node::StopAction::CancelSpan) {
                add_frame_effect(fx, FrameEffectKind::CancelSpan);
            } else if (action == fly_node::StopAction::CancelHoming) {
                add_frame_effect(fx, FrameEffectKind::CancelHoming);
            } else if (action == fly_node::StopAction::StopPlayback) {
                add_frame_effect(fx, FrameEffectKind::StopPlayback);
            } else if (action == fly_node::StopAction::StopSine) {
                add_frame_effect(fx, FrameEffectKind::StopSine);
            } else {
                add_frame_effect(fx, FrameEffectKind::StopAxes, plan.axis_mask);
            }
        }
        // Re-identify and STOP share the plan, including the state: the
        // wiring stops axes but never drives them disabled.
        fx.node_state_set = true;
        fx.node_state = plan.node_state;
        return fx;
    }
    case FrameKind::MotorEnable: {
        add_frame_effect(fx, FrameEffectKind::EnableAxes, resolved_mask(facts.axis_mask));
        return fx;
    }
    case FrameKind::MotorDisable: {
        add_frame_effect(fx, FrameEffectKind::CancelHoming);
        add_frame_effect(fx, FrameEffectKind::CancelSpan);
        add_frame_effect(fx, FrameEffectKind::StopPlayback);
        add_frame_effect(fx, FrameEffectKind::StopSine);
        add_frame_effect(fx, FrameEffectKind::DisableAxes, resolved_mask(facts.axis_mask));
        return fx;
    }
    case FrameKind::Bootloader: {
        add_frame_effect(fx, FrameEffectKind::CancelHoming);
        add_frame_effect(fx, FrameEffectKind::StopPlayback);
        add_frame_effect(fx, FrameEffectKind::StopSine);
        fx.bootloader_pending = true;
        return fx;
    }
    case FrameKind::Jog: {
        add_frame_effect(fx, FrameEffectKind::StopPlayback);
        add_frame_effect(fx, FrameEffectKind::StopSine);
        fx.plan_count = fly_node::plan_jog(facts.jog_up, facts.axis_mask,
                                           facts.distance_mm,
                                           facts.speed_mm_s,
                                           facts.axis_facts ? facts.axis_facts
                                                             : empty_facts,
                                           fx.plans);
        add_plan_enable(fx);
        return fx;
    }
    case FrameKind::MoveTo: {
        add_frame_effect(fx, FrameEffectKind::StopPlayback);
        add_frame_effect(fx, FrameEffectKind::StopSine);
        fx.plan_count = fly_node::plan_move_to(facts.axis_mask, facts.distance_mm,
                                               facts.axis_facts ? facts.axis_facts
                                                                 : empty_facts,
                                               fx.plans);
        add_plan_enable(fx);
        fx.node_state_set = true;
        fx.node_state = MC_STATUS_HOLDING;
        return fx;
    }
    case FrameKind::Home: {
        add_frame_effect(fx, FrameEffectKind::StopPlayback);
        add_frame_effect(fx, FrameEffectKind::StopSine);
        const uint16_t* microsteps = facts.microsteps ? facts.microsteps[0] : nullptr;
        const int32_t* q16 = facts.steps_per_mm_q16 ? facts.steps_per_mm_q16[0] : nullptr;
        fx.home = fly_node::plan_home(facts.home,
                                      microsteps ? microsteps : empty_microsteps,
                                      q16 ? q16 : empty_q16);
        if (fx.home.kind == fly_node::HomeKind::Reject) {
            // No start, no state change: the caller applies the stops and
            // leaves the node state untouched.
            return fx;
        }
        fx.start_pending = true;
        if (fx.home.kind == fly_node::HomeKind::Span) {
            add_frame_effect(fx, FrameEffectKind::StartSpan, fx.home.span_axis);
        } else {
            add_frame_effect(fx, FrameEffectKind::StartHoming);
        }
        return fx;
    }
    }
    return fx;
}

}  // namespace fly_loop
