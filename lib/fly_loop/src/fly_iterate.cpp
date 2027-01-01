// The Fly node's one iteration, above the BSP. The order is the live loop's
// order (doc/motion_streaming_whitepaper.md §5.8.2): CAN service, console,
// facts, fly_loop::poll, the effect list in order, the VM-loss side effects,
// the idle TMC retry, status LED, and the pacing result. Every hardware touch
// is either the passed fly_bsp::Ops, one of the lib modules below it, or a
// Runtime callback the adapter fills.

#include "fly_iterate.h"

#include <stdarg.h>
#include <stdio.h>

#include "fly_precaution.h"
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
    if (s.loop_state.thermal.latched) {
        facts.fault_flags |= MC_STATUS_FAULT_THERMAL;
    }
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
    facts.diag_suspect_mask = s.loop_state.thermal.suspect_mask;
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
                mc_axis_steps_per_mm_q16(i));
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

// ---- Frame decode and apply (doc/todo/hostgate-09) ----------------------

void axisFacts(const Runtime& rt, const homing::Controller& homing_ctrl,
               fly_node::AxisFacts* out) {
    const uint8_t homed = homing::homedMask(homing_ctrl);
    const mc_geometry_t *g =
        rt.geometry != nullptr ? rt.geometry(rt.ctx) : nullptr;
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        AxisInput in;
        if (rt.axis_input != nullptr) rt.axis_input(rt.ctx, i, &in);
        out[i].driver_ready = in.driver_ready;
        out[i].steps_per_mm_q16 = in.steps_per_mm_q16;
        out[i].current_steps = in.current_steps;
        const uint16_t turns = homing::spanTurns(homing_ctrl, i);
        out[i].homed = (homed & (uint8_t)(1u << i)) != 0;
        /* FR-MOT-017 range knowledge: the stored double-home span the node
         * measured (spanTurns), or — after a reboot, before the node ever
         * measures again — the range the panel persisted and pushed as
         * geometry (todo/36).  The planners and the show gate read the same
         * "has a range" fact the band push below uses. */
        /* The span is the ONE-WAY stroke. The node's own
         * double-home measurement is the round trip (top -> bottom
         * turnaround -> top; the homing cap uses (turns + 1) x 200 x
         * microsteps), so its one-way stroke is half of it — the same
         * halving the sine path does. The panel's pushed l_axis is already
         * one-way (the stored span minus both precaution margins, 0.1 mm
         * precision) and is the accurate one, so it wins over the node's
         * whole-turn rounded measurement. span_steps == 0 stays "no range":
         * the planners and the show gate read it as such. */
        const int32_t l_axis =
            g != nullptr ? (int32_t)g->l_axis_0p1mm[i] : 0;
        if (l_axis > 0 && in.steps_per_mm_q16 > 0) {
            out[i].span_steps = (int32_t)mc_um_to_steps_q16(
                l_axis * 100, in.steps_per_mm_q16);
        } else if (turns > 0) {
            /* Round trip in steps = turns x 200 x microsteps; the one-way
             * stroke is half of it (200 is even, so this is exact). */
            out[i].span_steps = (int32_t)((uint64_t)turns * 100u *
                                          homing_ctrl.defaults.microsteps);
        } else {
            out[i].span_steps = 0;
        }
        /* One coordinate system for the whole node. Micrometres and step
         * counts both increase downward, so the playable band pushed here
         * is the band mc_step_chunk holds. The commanded position stays at
         * the band edge instead of running into an endstop.
         *
         * Band: the panel's persisted geometry carries l_axis (the stored
         * double-home span minus top+bottom precaution margins, 0 when no span is
         * stored).  Without geometry, fall back to the node's own measured
         * spanTurns halved to the one-way stroke, minus the bottom margin;
         * without either, no range is stored (FR-MOT-017 refuses the run). */
        /* Coordinates: the node convention is 0 at the homed top-margin
         * position, negative inside the top endstop zone, playable
         * downward.  l_axis (stored double-home span minus both precaution
         * margins) is therefore the whole playable band: [0, l_axis].  The
         * top margin belongs to the panel's wire-scale mapping, not to the
         * node floor; adding it here would double-count and hold a legal
         * show at the first window. */
        if (l_axis > 0) {
            mc_set_axis_floor_um(i, 0);
            mc_set_axis_span_um(i, l_axis * 100);
        } else if (out[i].span_steps > 0 && in.steps_per_mm_q16 > 0) {
            const int32_t q = in.steps_per_mm_q16;
            int32_t span_um = (int32_t)(
                ((int64_t)out[i].span_steps * 65536LL * 1000LL + q / 2) / q);
            if (g != nullptr)
                span_um -= (int32_t)g->bottom_margin_0p1mm * 100;
            if (span_um > 0) {
                mc_set_axis_floor_um(i, 0);
                mc_set_axis_span_um(i, span_um);
            }
        }
    }
}

/* D5 (todo/20): position knowledge comes from the step counter.  At every
 * sync the node tries to seed each homed axis from the driver's commanded
 * step count.  mc_axis_seed only acts while the axis is idle, so this
 * seeds exactly at show start (the first sync after a reset/stop, and a
 * restarted master's re-anchor) and is a no-op once the show owns the
 * axis; the show then converges with the general rule from the seeded
 * position — no MOVE_TO involved.  An axis that was never homed is not
 * seeded: its position stays unknown and its windows behave as before
 * (the homing gate).  The payout is the endstop-origin position in 0.1 mm;
 * the show frame is that height in µm (mc_hbp_to_physical_um maps HBP 0 to
 * the usable top, i.e. payout = T). */
void seedHomedAxes(const fly_bsp::Ops& bsp, const Runtime& rt,
                   homing::Controller& homing_ctrl) {
    const mc_geometry_t *g =
        rt.geometry != nullptr ? rt.geometry(rt.ctx) : nullptr;
    const uint8_t homed = homing::homedMask(homing_ctrl);
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if ((homed & (uint8_t)(1u << i)) == 0) continue;
        const uint16_t payout = mc_position_payout_0p1mm(
            bsp.stepper_position(bsp.ctx, i),
            mc_axis_steps_per_mm_q16(i));
        if (payout == MC_POSITION_UNHOMED) continue;
        int32_t p_um = (int32_t)payout * 100;
        if (g != nullptr) {
            /* Fold at the margins: a payout past the bottom stop wraps,
             * and the seed must be the physical height, not the wrapped
             * payout. */
            const int32_t pos = mc_position_from_endstop_0p1mm(
                payout, g->top_margin_0p1mm, g->l_axis_0p1mm[i],
                g->bottom_margin_0p1mm);
            if (pos != MC_POSITION_POS_UNHOMED)
                p_um = (pos + (int32_t)g->top_margin_0p1mm) * 100;
        }
        if (p_um < 0 || p_um > 2000000) continue;  /* out of stroke */
        mc_axis_seed(i, p_um);
    }
}

void applyFrameEffect(const fly_bsp::Ops& bsp, const Runtime& rt,
                      homing::Controller& homing_ctrl, AppState& state,
                      const FrameEffect& fx) {
    switch (fx.kind) {
        case FrameEffectKind::CancelSpan:
            span_measure::cancel();
            break;
        case FrameEffectKind::CancelHoming:
            homing::cancel(homing_ctrl, bsp);
            break;
        case FrameEffectKind::StopPlayback:
            playback::stop();
            break;
        case FrameEffectKind::StopSine:
            sine::stop();
            break;
        case FrameEffectKind::StopAxes:
            for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) bsp.stepper_stop(bsp.ctx, i);
            }
            break;
        case FrameEffectKind::DisableAxes:
            for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) {
                    bsp.stepper_enable(bsp.ctx, i, false);
                }
            }
            break;
        case FrameEffectKind::EnableAxes:
            for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) {
                    // Precaution interlock: never enable an unready driver.
                    if (bsp.driver_ready(bsp.ctx, i)) {
                        bsp.stepper_enable(bsp.ctx, i, true);
                    }
                }
            }
            break;
        case FrameEffectKind::StartSpan:
        case FrameEffectKind::StartHoming:
            break;  // the home path starts its own axis (handleHome)
    }
    (void)rt;
    (void)state;
}

void applyFrame(const fly_bsp::Ops& bsp, const Runtime& rt,
                homing::Controller& homing_ctrl, AppState& state,
                const FrameEffects& fx) {
    for (uint8_t i = 0; i < fx.count; ++i) {
        applyFrameEffect(bsp, rt, homing_ctrl, state, fx.effects[i]);
    }
    if (fx.node_state_set) state.node_state = fx.node_state;
    if (fx.bootloader_pending) state.bootloader_pending = true;
}

void handleJog(const fly_bsp::Ops& bsp, const Runtime& rt,
               const FrameEffects& fx, bool up, uint8_t mask, uint8_t seq) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        bsp.stepper_configure(bsp.ctx, fx.plans[k].axis, fx.plans[k].speed_hz,
                              fx.plans[k].accel_hz2);
        bsp.stepper_start(bsp.ctx, fx.plans[k].axis, fx.plans[k].steps);
    }
    const uint8_t shown_mask = mask == 0 ? MC_AXIS_MASK_ALL : mask;
    emit(rt,
         "command: %s mask=0x%02X steps=%ld hz=%u seq=%u\n",
         up ? "UP" : "DOWN", (unsigned)shown_mask,
         (long)(fx.plan_count > 0 ? fx.plans[0].steps : 0),
         (unsigned)(fx.plan_count > 0 ? fx.plans[0].speed_hz : 0),
         (unsigned)seq);
}

void handleMoveTo(const fly_bsp::Ops& bsp, const Runtime& rt,
                  const FrameEffects& fx, uint16_t target_mm,
                  const fly_node::AxisFacts* axis_facts) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        bsp.stepper_configure(bsp.ctx, fx.plans[k].axis, fx.plans[k].speed_hz,
                              fx.plans[k].accel_hz2);
        bsp.stepper_start(bsp.ctx, fx.plans[k].axis, fx.plans[k].steps);
        char currentbuf[24] = "";
        if (axis_facts != nullptr) {
            snprintf(currentbuf, sizeof(currentbuf), " current=%ld",
                     (long)axis_facts[fx.plans[k].axis].current_steps);
        }
        emit(rt,
             "move_to: axis %u target_mm=%u%s delta=%ld speed=%u accel=%u\n",
             (unsigned)fx.plans[k].axis, (unsigned)target_mm, currentbuf,
             (long)fx.plans[k].steps, (unsigned)fx.plans[k].speed_hz,
             (unsigned)fx.plans[k].accel_hz2);
    }
}

void handleHome(const fly_bsp::Ops& bsp, const Runtime& rt,
                homing::Controller& homing_ctrl, AppState& state,
                const FrameEffects& fx, const mc_home_t& home) {
    if (fx.home.kind == fly_node::HomeKind::Reject) {
        emit(rt, "span: rejected\n");
        return;
    }
    if (!fx.start_pending) return;

    if (fx.home.kind == fly_node::HomeKind::Span) {
        if (!span_measure::start(fx.home.span_axis, fx.home.span_turns)) {
            emit(rt, "span: rejected\n");
            return;
        }
        state.node_state = home_frame_state(true, state.node_state);
        emit(rt, "span: start axis %u\n", (unsigned)fx.home.span_axis);
        return;
    }

    homing::Config cfg = homing::defaults(homing_ctrl);
    fly_node::apply_home_plan(fx.home, &cfg);
    if (!homing::start(homing_ctrl, bsp, home.axis_mask, &cfg)) {
        // Name the gate that fired (busy / invalid mask / not-ready axis /
        // running axis) instead of a lumped "rejected" line.
        switch (homing::startReject(homing_ctrl)) {
            case homing::StartReject::Busy:
                emit(rt, "home: rejected (busy) mask=0x%02X\n",
                     (unsigned)home.axis_mask);
                break;
            case homing::StartReject::NotReady:
                emit(rt, "home: rejected (axis %u not ready) mask=0x%02X\n",
                     homing::startRejectAxis(homing_ctrl),
                     (unsigned)home.axis_mask);
                break;
            case homing::StartReject::Running:
                emit(rt, "home: rejected (axis %u running) mask=0x%02X\n",
                     homing::startRejectAxis(homing_ctrl),
                     (unsigned)home.axis_mask);
                break;
            default:
                emit(rt, "home: rejected (invalid axis mask) mask=0x%02X\n",
                     (unsigned)home.axis_mask);
        }
        state.node_state = home_frame_state(false, state.node_state);
        return;
    }
    state.node_state = home_frame_state(true, state.node_state);
    emit(rt, "home: start (mask=0x%02X turns=%u)\n",
         (unsigned)home.axis_mask, (unsigned)home.max_turns);
}

void handleCommand(const fly_bsp::Ops& bsp, const Runtime& rt,
                   homing::Controller& homing_ctrl, AppState& state,
                   const RawFrame& f, int board, bool homing_busy) {
    mc_command_t cmd;
    if (mc_unpack_command(f.data, f.dlc, &cmd) != 0) return;
    if (!fly_node::accept_command_action(cmd.action, mc_id_field(f.id), board,
                                         homing_busy, state.node_state)) {
        return;
    }

    FrameFacts facts = {};
    facts.axis_mask = cmd.axis_mask;
    switch (cmd.action) {
        case MC_CMD_STOP:
            facts.kind = FrameKind::Stop;
            break;
        case MC_CMD_UP:
            facts.kind = FrameKind::Jog;
            facts.jog_up = true;
            facts.distance_mm = cmd.distance_mm;
            facts.speed_mm_s = cmd.speed_mm_s;
            break;
        case MC_CMD_DOWN:
            facts.kind = FrameKind::Jog;
            facts.jog_up = false;
            facts.distance_mm = cmd.distance_mm;
            facts.speed_mm_s = cmd.speed_mm_s;
            break;
        case MC_CMD_MOVE_TO:
            facts.kind = FrameKind::MoveTo;
            facts.distance_mm = cmd.distance_mm;
            break;
        case MC_CMD_MOTOR_ENABLE:
            facts.kind = FrameKind::MotorEnable;
            break;
        case MC_CMD_MOTOR_DISABLE:
            facts.kind = FrameKind::MotorDisable;
            break;
        case MC_CMD_ENTER_BOOTLOADER:
            facts.kind = FrameKind::Bootloader;
            break;
        default:
            return;
    }

    fly_node::AxisFacts axis_facts[MC_AXIS_COUNT] = {};
    if (facts.kind == FrameKind::Jog || facts.kind == FrameKind::MoveTo) {
        axisFacts(rt, homing_ctrl, axis_facts);
        facts.axis_facts = axis_facts;
    }

    const FrameEffects fx = frame_effects(facts);
    applyFrame(bsp, rt, homing_ctrl, state, fx);

    if (facts.kind == FrameKind::Jog) {
        handleJog(bsp, rt, fx, facts.jog_up, cmd.axis_mask, cmd.seq);
    } else if (facts.kind == FrameKind::MoveTo) {
        handleMoveTo(bsp, rt, fx, cmd.distance_mm, axis_facts);
    } else if (facts.kind == FrameKind::Bootloader) {
        // the effect set the pending flag
    } else if (facts.kind == FrameKind::MotorDisable ||
               facts.kind == FrameKind::MotorEnable) {
        const uint8_t mask =
            cmd.axis_mask == 0 ? MC_AXIS_MASK_ALL : cmd.axis_mask;
        emit(rt, "command: MOTORS %s mask=0x%02X\n",
             facts.kind == FrameKind::MotorEnable ? "ON" : "OFF",
             (unsigned)mask);
    } else {
        emit(rt, "command: STOP\n");
    }
}

void handleHomeFrame(const fly_bsp::Ops& bsp, const Runtime& rt,
                     homing::Controller& homing_ctrl, AppState& state,
                     const RawFrame& f) {
    mc_home_t home = {};
    if (mc_unpack_home_ex(f.data, f.dlc, &home) != 0) return;

    uint16_t microsteps[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        microsteps[i] = tmc2209::microsteps(i);
        q16[i] = mc_axis_steps_per_mm_q16(i);
    }

    FrameFacts facts = {};
    facts.kind = FrameKind::Home;
    facts.home = home;
    facts.microsteps = &microsteps;
    facts.steps_per_mm_q16 = &q16;

    const FrameEffects fx = frame_effects(facts);
    applyFrame(bsp, rt, homing_ctrl, state, fx);
    handleHome(bsp, rt, homing_ctrl, state, fx, home);
}

/* FR-MOT-017: the node refuses the run when a motor the show would move has
 * no stored range.  "Would move" is the board's position map: every motor
 * assigned to it.  The range is the span motion_core holds for the axis —
 * the double-home measurement or the range the panel persisted and pushed
 * as geometry — refreshed by the axisFacts push at the top of iterate(). */
bool showRangesKnown() {
    for (uint8_t i = 0; i < fly_bsp::kAxisCount; ++i) {
        if (!playback::motor_assigned(i)) continue;
        if (mc_axis_span_um(i) == 0) return false;
    }
    return true;
}

void handleFrame(const fly_bsp::Ops& bsp, const Runtime& rt,
                 homing::Controller& homing_ctrl, AppState& state,
                 const RawFrame& f) {
    const int board = boardId(rt);
    const int field = mc_id_field(f.id);

    /* PARAM/TAKE: the panel reports the loaded take's extent so the node can
     * map it (FR-MOT-017, todo/41).  In production can_core lets this one
     * PARAM through to the frame queue; every other PARAM is applied in the
     * CAN path. */
    if (mc_id_type(f.id) == MC_TYPE_PARAM) {
        uint32_t take_max_um = 0;
        uint8_t seq = 0;
        if (mc_unpack_param_take(f.data, f.dlc, &take_max_um, &seq) == 0) {
            playback::set_take_extent(take_max_um);
        }
        return;
    }

    fly_node::FrameInput in = {};
    in.id = f.id;
    in.board = board;
    in.homing_busy = homing::busy(homing_ctrl);
    in.node_state = state.node_state;
    in.owns_motion_field = rt.owns_motion_field != nullptr &&
                           rt.owns_motion_field(rt.ctx, field);

    switch (fly_node::classify(in)) {
        case fly_node::Incoming::Ignore:
            return;
        case fly_node::Incoming::Motion: {
            /* The refusal drops the motion frames too: the pending ring must
             * not fill with a run that will never activate. */
            if (!showRangesKnown()) return;
            mc_segment_t seg;
            if (mc_unpack_frame(f.data, f.dlc, 0, &seg) != 0) return;
            const int window = mc_id_window(f.id);
            playback::on_motion(field, (uint8_t)(window < 0 ? 0 : window), seg);
            return;
        }
        case fly_node::Incoming::Sync: {
            if (!showRangesKnown()) return;  // FR-MOT-017: refuse the run
            mc_sync_t sync;
            if (mc_unpack_sync(f.data, &sync) != 0) return;
            seedHomedAxes(bsp, rt, homing_ctrl);  /* D5: step-counter seed */
            playback::on_sync(sync);
            return;
        }
        case fly_node::Incoming::Command:
            handleCommand(bsp, rt, homing_ctrl, state, f, board,
                          in.homing_busy);
            return;
        case fly_node::Incoming::Home:
            handleHomeFrame(bsp, rt, homing_ctrl, state, f);
            return;
    }
}

}  // namespace

namespace {
homing_trace::Entry s_homing_log[kHomingLogSize];
}  // namespace

void init_homing(homing::Controller& c, const HomingHooks& hooks) {
    homing::init(c, homing::Config{}, s_homing_log);
    c.log_line = hooks.log_line;
    c.log_ctx = hooks.log_ctx;
    c.log_room = hooks.log_room;
    c.driver_config = hooks.driver_config;
    c.steps_per_mm_q16 = hooks.steps_per_mm_q16;
}

uint32_t iterate(const fly_bsp::Ops& bsp, const Runtime& rt,
                 homing::Controller& homing_ctrl, AppState& state) {
    // A held-DIAG thermal latch ignores every new motion/animation command
    // for the rest of this power cycle. Frames are still drained so the CAN
    // queue cannot back up; they are simply not applied.
    const bool thermal_lock = state.loop_state.thermal.latched;
    if (rt.set_motion_lock != nullptr) {
        rt.set_motion_lock(rt.ctx, thermal_lock);
    }

    // 0. Push the wiring sign and the playable band into motion_core before
    //    any frame is applied.  A show is SYNC plus motion frames and never
    //    sends a jog/move-to command, so a per-frame push would leave the
    //    show path clamped by nothing at all (todo/18 incident #2).  The
    //    show gate (FR-MOT-017) reads the same push: every motion producer
    //    is covered, and the gate sees this iteration's geometry.
    {
        fly_node::AxisFacts pushed[MC_AXIS_COUNT];
        axisFacts(rt, homing_ctrl, pushed);
    }

    // 1. CAN: tick, then decode and apply every frame the adapter pulls.
    if (rt.service_can != nullptr) rt.service_can(rt.ctx);
    if (rt.next_frame != nullptr) {
        RawFrame f;
        while (rt.next_frame(rt.ctx, &f)) {
            if (thermal_lock) continue;
            handleFrame(bsp, rt, homing_ctrl, state, f);
        }
    }
    if (!thermal_lock && !state.bootloader_pending &&
        rt.take_reidentify != nullptr && rt.take_reidentify(rt.ctx)) {
        /* Re-identify drops the RAM board ID: stop the axes but never drive
         * them disabled. */
        FrameFacts rfacts = {};
        rfacts.kind = FrameKind::Reidentify;
        rfacts.axis_mask = MC_AXIS_MASK_ALL;
        const FrameEffects rex = frame_effects(rfacts);
        applyFrame(bsp, rt, homing_ctrl, state, rex);
        emit(rt, "command: re-identify; axes stopped\n");
    }

    // 2. Drain the bench console before the facts so a `reinit` seen this
    //    iteration is acted on this iteration.
    if (rt.poll_console != nullptr) rt.poll_console(rt.ctx);

    const uint32_t now = bsp.now_ms(bsp.ctx);
    const int id = boardId(rt);

    int temp_c = 0;
    if (rt.mcu_temp_c != nullptr) temp_c = rt.mcu_temp_c(rt.ctx);
    if (temp_c < -128) temp_c = -128;
    if (temp_c > 127) temp_c = 127;

    // 3. Gather the facts the loop policy reads.
    Facts facts = {};
    facts.mcu_temp_c = (int8_t)temp_c;
    facts.diag_present_mask =
        rt.diag_level_mask != nullptr ? rt.diag_level_mask(rt.ctx) : 0;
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
    const bool reinit_requested =
        rt.take_reinit != nullptr && rt.take_reinit(rt.ctx);
    facts.reinit_requested = reinit_requested && !thermal_lock;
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
                if (fly_precaution::bootloader_step(bsp)) {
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
                        bsp.stepper_stop(bsp.ctx, a);  // decelerate, not slam
                    }
                }
                break;
            }
            case EffectKind::ThermalSample: {
                uint8_t ot = 0;
                uint8_t otpw = 0;
                uint8_t fault = 0;
                uint8_t valid = 0;
                if (rt.thermal_sample != nullptr) {
                    valid = rt.thermal_sample(rt.ctx, e.mask, &ot, &otpw,
                                              &fault);
                }
                fly_precaution::thermal_sample(&state.loop_state.thermal, ot, otpw,
                                           valid, fault);
                break;
            }
            case EffectKind::DiagSuspectSet:
                // todo/15: DIAG held high while the driver registers read
                // clean is a broken DIAG connection (jumper removed / wiring),
                // not a driver fault. Report; never an e-stop, never latched.
                for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                    if (e.mask & (uint8_t)(1u << a)) {
                        emit(rt,
                             "diag: tmc%u line held high, driver registers "
                             "clean - DIAG jumper/wiring suspect\n",
                             (unsigned)a);
                    }
                }
                break;
            case EffectKind::DiagSuspectClear:
                for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                    if (e.mask & (uint8_t)(1u << a)) {
                        emit(rt, "diag: tmc%u line low - suspect cleared\n",
                             (unsigned)a);
                    }
                }
                break;
            case EffectKind::ThermalStopGenerators:
                // No axis abort here: the deceleration below owns the stop.
                playback::stop();   // decelerate_all
                sine::cancel();     // drop state only
                span_measure::cancel();
                break;
            case EffectKind::ThermalDecelerate:
                for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                    if (e.mask & (uint8_t)(1u << a)) {
                        bsp.stepper_stop(bsp.ctx, a);  // decelerating stop
                    }
                }
                break;
            case EffectKind::ThermalDisableDrivers:
                // Reached only at confirmed standstill. With ENN high there
                // is no torque, so any queued steps are harmless; the node
                // never re-enables and requires a power cycle.
                bsp.drivers_enable(bsp.ctx, false);
                break;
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
            case EffectKind::TmcStatusPoll:
                if (rt.tmc_status_poll != nullptr) {
                    for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
                        if (e.mask & (uint8_t)(1u << a)) {
                            rt.tmc_status_poll(rt.ctx, a);
                        }
                    }
                }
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
    if (effects.thermal_trip) {
        emit(rt,
             "precaution: emergency stop kind=%s; decelerating all axes, then "
             "drivers off; power cycle required\n",
             effects.thermal_kind == fly_precaution::ThermalKind::Thermal
                 ? "thermal"
                 : "driver-error");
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

#ifdef SS_BENCH_OUTPUTS_OFF
    {
        static uint8_t fault_seen = 0;
        const uint8_t flags = playback::fault_flags();
        if (flags != 0 && fault_seen == 0) {
            fault_seen = 1;
            emit(rt,
                 "playback fault where=%u node=0x%02X flags=0x%02X "
                 "pending=%u,%u,%u,%u seq=%u code=%d axis=%u steps=%d ticks=%u\n",
                 (unsigned)playback::fail_where(),
                 (unsigned)playback::fail_node_flags(), (unsigned)flags,
                 (unsigned)playback::fail_pending(0),
                 (unsigned)playback::fail_pending(1),
                 (unsigned)playback::fail_pending(2),
                 (unsigned)playback::fail_pending(3),
                 (unsigned)playback::last_seq(), playback::fail_code(),
                 (unsigned)playback::fail_axis(),
                 (int)playback::fail_steps(),
                 (unsigned)playback::fail_ticks());
        }
        if (flags == 0) fault_seen = 0;
    }
#endif

    return (playback::active() || sine::active()) ? 250u : 1000u;
}

}  // namespace fly_loop
