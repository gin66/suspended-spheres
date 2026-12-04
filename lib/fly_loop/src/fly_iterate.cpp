// The Fly node's one iteration, above the BSP. The order is the live loop's
// order (doc/motion_streaming_whitepaper.md §5.8.2): CAN service, console,
// facts, fly_loop::poll, the effect list in order, the VM-loss side effects,
// the idle TMC retry, status LED, and the pacing result. Every hardware touch
// is either the passed fly_bsp::Ops, one of the lib modules below it, or a
// Runtime callback the adapter fills.

#include "fly_iterate.h"

#include <stdarg.h>
#include <stdio.h>

#include "fly_safety.h"
#include "playback.h"
#include "sine.h"
#include "span_measure.h"
#include "status_led.h"
#include "tmc2209.h"

namespace fly_loop {
namespace {

void emit(const Runtime& rt, const char* fmt, ...) {
    if (rt.log_line == nullptr) return;
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) rt.log_line(rt.ctx, buf);
}

int boardId(const Runtime& rt) {
    return rt.board_id != nullptr ? rt.board_id(rt.ctx) : -1;
}

void sendCan(const Runtime& rt, int id, const uint8_t* payload, uint8_t dlc) {
    if (id < 0 || rt.send_can == nullptr) return;
    rt.send_can(rt.ctx, id, payload, dlc);
}

void sendStatus(const Runtime& rt, const AppState& s) {
    fly_node::StatusFacts facts;
    facts.state = s.node_state;
    facts.fault_flags = playback::fault_flags();
    facts.buffer_depth = playback::buffer_depth();
    facts.last_seq = playback::last_seq();
    mc_status_t st = {};
    if (fly_node::build_status(facts, &st) != 0) return;
    uint8_t payload[8];
    if (mc_pack_status(&st, payload) != 0) return;
    const int id = mc_id_make(boardId(rt), MC_TYPE_STATUS);
    sendCan(rt, id, payload, 8);
}

void sendHealth(const Runtime& rt, const homing::Controller& homing_ctrl,
                AppState& s) {
    int temp_c = 0;
    if (rt.mcu_temp_c != nullptr) temp_c = rt.mcu_temp_c(rt.ctx);
    if (temp_c < -128) temp_c = -128;
    if (temp_c > 127) temp_c = 127;

    fly_node::HealthFacts facts;
    facts.mcu_temp_c = (int8_t)temp_c;
    facts.otpw_mask = tmc2209::otpwMask();
    facts.ot_mask = tmc2209::otMask();
    facts.driver_status_valid = tmc2209::statusValid();
    facts.diag_mask = 0;
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if (tmc2209::diagSticky(i)) facts.diag_mask |= (uint8_t)(1u << i);
    }
    facts.homed_mask = homing::homedMask(homing_ctrl);
    facts.seq = s.health_seq++;

    mc_health_t h = {};
    if (fly_node::build_health(facts, &h) != 0) return;
    uint8_t payload[8];
    if (mc_pack_health(&h, payload) != 0) return;
    const int id = mc_id_make(boardId(rt), MC_TYPE_HEALTH);
    sendCan(rt, id, payload, 8);
}

void sendPosition(const Runtime& rt, const homing::Controller& homing_ctrl,
                  const fly_bsp::Ops& bsp) {
    const mc_geometry_t* g =
        rt.geometry != nullptr ? rt.geometry(rt.ctx) : nullptr;
    if (g == nullptr) return;

    mc_position_bits_t b = {};
    b.sub = MC_PARAM_POSITION;
    const uint8_t homed = homing::homedMask(homing_ctrl);
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        uint16_t v = MC_POSITION_BITS_UNHOMED;
        if ((homed & (uint8_t)(1u << i)) != 0) {
            const uint16_t payout = mc_position_payout_0p1mm(
                bsp.stepper_position(bsp.ctx, i),
                mc_axis_steps_per_mm_q16(i), homing::upSign(homing_ctrl, i));
            v = mc_folded_position_0p1mm(payout, g->top_margin_0p1mm,
                                         g->l_axis_0p1mm[i],
                                         g->bottom_margin_0p1mm);
        }
        switch (i) {
            case 0: b.axis0 = v; break;
            case 1: b.axis1 = v; break;
            case 2: b.axis2 = v; break;
            default: b.axis3 = v; break;
        }
    }
    uint8_t payload[8];
    if (mc_pack_position_bits(&b, payload) != 0) return;
    sendCan(rt, mc_id_make(boardId(rt), MC_TYPE_PARAM), payload, 8);
}

bool anyAxisRunning(const fly_bsp::Ops& bsp) {
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if (!bsp.stepper_stopped(bsp.ctx, i)) return true;
    }
    return false;
}

}  // namespace

uint32_t iterate(const fly_bsp::Ops& bsp, const Runtime& rt,
                 homing::Controller& homing_ctrl, AppState& state) {
    // 1. CAN: tick, drain and handle the frames already pulled by the adapter,
    //    and take a re-identify request. Frame handling moves here at
    //    doc/todo/hostgate-09.
    if (rt.service_can != nullptr) rt.service_can(rt.ctx);

    // 2. Drain the bench console before the facts so a `reinit` seen this
    //    iteration is acted on this iteration.
    if (rt.poll_console != nullptr) rt.poll_console(rt.ctx);

    const uint32_t now = bsp.now_ms(bsp.ctx);
    const int id = boardId(rt);

    // 3. Gather the facts the loop policy reads.
    Facts facts = {};
    facts.tmc_ready = state.tmc_ready;
    facts.homing_busy = homing::busy(homing_ctrl);
    facts.span_busy = span_measure::busy();
    facts.playback_active = playback::active();
    facts.sine_active = sine::active();
    facts.axis_running_mask = 0;
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if (!bsp.stepper_stopped(bsp.ctx, i)) {
            facts.axis_running_mask |= (uint8_t)(1u << i);
        }
    }
    facts.supply_lost_mask =
        rt.supply_lost_mask != nullptr ? rt.supply_lost_mask(rt.ctx) : 0;
    facts.diag_latch_mask =
        rt.take_diag_events != nullptr ? rt.take_diag_events(rt.ctx) : 0;
    facts.board_id = id;
    facts.current_state = state.node_state;
    facts.homing_faulted = homing::faulted(homing_ctrl);
    facts.playback_fault_flags = playback::fault_flags();
    facts.reinit_requested =
        rt.take_reinit != nullptr && rt.take_reinit(rt.ctx);
    facts.bootloader_pending = state.bootloader_pending;

    const Effects effects =
        poll(now, facts, state.loop_state, &state.status_beat,
             &state.health_beat, &state.position_beat);

    state.node_state = effects.node_state;

    int32_t diag_position = 0;
    uint8_t diag_abort_mask = 0;
    bool diag_aborted = false;

    // 4. Apply the effect list in order.
    for (uint8_t i = 0; i < effects.count; ++i) {
        const Effect& e = effects.effects[i];
        switch (e.kind) {
            case EffectKind::BootloaderStep:
                if (fly_safety::bootloader_step(bsp)) {
                    return 1000;  // the hardware reset follows
                }
                break;
            case EffectKind::DiagAbortAxes: {
                diag_abort_mask = e.mask;
                diag_aborted = true;
                for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                    if (e.mask & (uint8_t)(1u << a)) {
                        if (diag_position == 0) {
                            diag_position = bsp.stepper_position(bsp.ctx, a);
                        }
                        bsp.stepper_abort(bsp.ctx, a);
                    }
                }
                break;
            }
            case EffectKind::DiagStopGenerators:
                playback::stop();
                sine::stop();
                span_measure::cancel();
                break;
            case EffectKind::DiagInvalidateHomes:
                homing::invalidate(homing_ctrl, e.mask);
                break;
            case EffectKind::DiagFault:
                state.node_state = MC_STATUS_FAULT;
                break;
            case EffectKind::PlaybackPoll:
                playback::poll();
                break;
            case EffectKind::SinePoll:
                sine::poll();
                break;
            case EffectKind::SupplyLoss:
                if (effects.wait_driver) {
                    emit(rt,
                         "tmc: motor supply lost (mask=0x%02X); axes "
                         "disabled\n",
                         (unsigned)facts.supply_lost_mask);
                } else {
                    emit(rt, "tmc: motor supply present; re-init\n");
                }
                break;
            case EffectKind::TmcPoll:
                if (rt.tmc_poll != nullptr) rt.tmc_poll(rt.ctx, now);
                break;
            case EffectKind::HomingPoll:
                homing::poll(homing_ctrl, bsp, bsp.now_ms(bsp.ctx));
                break;
            case EffectKind::SpanPoll:
                span_measure::poll();
                break;
            case EffectKind::ReinitAbortHoming:
                homing::abort(homing_ctrl);
                break;
            case EffectKind::ReinitStopAllAxes:
                for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                    bsp.stepper_stop(bsp.ctx, a);
                }
                break;
            case EffectKind::ReinitDisableAllAxes:
                bsp.drivers_enable(bsp.ctx, false);
                break;
            case EffectKind::ReinitTmcBegin: {
                const uint8_t ready =
                    rt.tmc_begin != nullptr ? rt.tmc_begin(rt.ctx) : 0;
                state.tmc_ready = ready;
                state.node_state = reinit_state(ready);
                if (ready == kTmcAll) status_led::clear_fault();
                emit(rt, "reinit: TMC ready=0x%02X; axes stay disabled\n",
                     (unsigned)ready);
                break;
            }
            case EffectKind::HeartbeatReset:
                break;
            case EffectKind::HeartbeatStatusSend:
                sendStatus(rt, state);
                break;
            case EffectKind::HeartbeatHealthSend:
                sendHealth(rt, homing_ctrl, state);
                break;
            case EffectKind::HeartbeatPositionSend:
                sendPosition(rt, homing_ctrl, bsp);
                break;
        }
    }

    // 5. VM-loss side effects.
    if (effects.disable_axes) bsp.drivers_enable(bsp.ctx, false);
    if (effects.tmc_ready_changed) state.tmc_ready = effects.tmc_ready;
    if (diag_aborted) {
        emit(rt,
             "endstop: emergency stop mask=0x%02X; home invalidated; "
             "position=%ld\n",
             (unsigned)diag_abort_mask, (long)diag_position);
    }

    // 6. Idle TMC bring-up retry while nothing moves.
    const bool tmc_idle = !homing::busy(homing_ctrl) && !span_measure::busy() &&
                          !playback::active() && !sine::active() &&
                          !anyAxisRunning(bsp);
    if (state.tmc_ready != kTmcAll &&
        fly_node::tmc_idle_retry_due(&state.tmc_retry, now, tmc_idle)) {
        const uint8_t ready =
            rt.tmc_begin != nullptr ? rt.tmc_begin(rt.ctx) : 0;
        state.tmc_ready = ready;
        if (ready == kTmcAll) {
            status_led::clear_fault();
            state.node_state = MC_STATUS_IDLE;
            emit(rt, "tmc: driver power ready\n");
        } else {
            emit(rt, "tmc: still not ready (0x%02X); retrying\n",
                 (unsigned)ready);
        }
    }

    // 7. Boot LED and the one-second CAN stats line.
    if (!state.boot_done && (int32_t)(now - state.boot_start_ms) >= 500) {
        state.boot_done = true;
    }
    if (state.boot_done) {
        if (id < 0) {
            status_led::set(status_led::State::Unidentified);
        } else {
            status_led::set_mc_state(state.node_state);
        }
    }
    status_led::tick(now);

    if ((int32_t)(now - state.next_report_ms) >= 0) {
        if (rt.console_stats == nullptr || rt.console_stats(rt.ctx)) {
            state.next_report_ms = now + 1000;
        }
    }

    return (playback::active() || sine::active()) ? 250u : 1000u;
}

}  // namespace fly_loop
