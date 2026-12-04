/* main.cpp - Fly-Micro4 node firmware entry point.
 *
 * Core 1  vanilla can2040 on PIO1: init, IRQ handler and all receive work
 * Core 0  FastAccelStepper on PIO0: one state machine per drive
 *
 * PIO1 and its interrupt stay on core 1 so the CAN parser is not delayed by
 * the stepper task, the USB stack or the status printing on core 0.
 *
 * Core 0 decodes COMMAND (type 4) and HOME (type 5) frames. Commands drive
 * the four axes through stepper_axes; HOME runs the StallGuard state machine
 * in homing.cpp one axis at a time. A broadcast REIDENTIFY drops the RAM board
 * ID so a rebooted master can find the board again. The TMC2209s are
 * configured over UART at boot.
 *
 * The loop body and the frame fan-out are the fly_loop composition: the
 * loop gathers facts from CAN/millis/GPIO and applies the effect lists.
 * This file is the adapter; the policies live in lib/fly_loop and
 * lib/fly_node. Serial text stays here; the effects do not print.
 */

#include <Arduino.h>
#include <math.h>
#include <pico/stdlib.h>

#include "bench_console.h"
#include "board_pins.h"
#include "can_node.h"
#include "fly_bsp_hw.h"
#include "fly_loop.h"
#include "fly_node.h"
#include "fly_safety.h"
#include "homing.h"
#include "motion_core.h"
#include "playback.h"
#include "sine.h"
#include "span_measure.h"
#include "status_led.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "tmc_log.h"

namespace {

void tmc_log_line(const char* text) { Serial.print(text); }

#if defined(SS_RELEASE)
/* The bench sine stimulus is not part of the field image; keep the call sites
 * so the CAN/stop paths stay identical. These stubs swallow the stop-sine and
 * poll-sine effects — the two-program gap stays visibly here (release keeps
 * no sine) until rp2040-e10-serial-arm removes them. */
inline void stop_sine() {}
inline bool sine_active() { return false; }
inline void poll_sine() {}
#else
inline void stop_sine() { sine::stop(); }
inline bool sine_active() { return sine::active(); }
inline void poll_sine() { sine::poll(); }
#endif

uint8_t s_node_state = MC_STATUS_IDLE;
uint8_t s_tmc_ready = 0;
constexpr uint8_t kTmcAll = (1u << board::kDriveCount) - 1u;
fly_node::TmcRetry s_tmc_retry;
fly_loop::State s_loop_state;
bool s_boot_done = false;
bool s_bootloader_pending = false;
uint32_t s_boot_start_ms = 0;
fly_node::Heartbeat s_status_beat;
fly_node::Heartbeat s_health_beat;
fly_node::Heartbeat s_position_beat;
uint8_t s_health_seq = 0;

void send_status(int board_id) {
    fly_node::StatusFacts facts;
    facts.state = s_node_state;
    facts.fault_flags = playback::fault_flags();
    facts.buffer_depth = playback::buffer_depth();
    facts.last_seq = playback::last_seq();
    mc_status_t st = {};
    if (fly_node::build_status(facts, &st) != 0) {
        return;
    }

    uint8_t payload[8];
    if (mc_pack_status(&st, payload) != 0) {
        return;
    }
    int id = mc_id_make(board_id, MC_TYPE_STATUS);
    if (id >= 0) {
        can_node::send((uint16_t)id, payload, 8);
    }
}

void send_health(int board_id) {
    float t = analogReadTemp();
    if (t < -128.0f) t = -128.0f;
    if (t > 127.0f) t = 127.0f;

    fly_node::HealthFacts facts;
    facts.mcu_temp_c = (int8_t)lroundf(t);
    facts.otpw_mask = tmc2209::otpwMask();
    facts.ot_mask = tmc2209::otMask();
    facts.driver_status_valid = tmc2209::statusValid();
    facts.diag_mask = 0;
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (tmc2209::diagSticky(i)) {
            facts.diag_mask |= (uint8_t)(1u << i);
        }
    }
    facts.homed_mask = homing::homedMask();
    facts.seq = s_health_seq++;

    mc_health_t h = {};
    if (fly_node::build_health(facts, &h) != 0) {
        return;
    }

    uint8_t payload[8];
    if (mc_pack_health(&h, payload) != 0) {
        return;
    }
    int id = mc_id_make(board_id, MC_TYPE_HEALTH);
    if (id >= 0) {
        can_node::send((uint16_t)id, payload, 8);
    }
}

/* 1 Hz position from the endstop in 0.1 mm.  FastAccelStepper 2.0.2's
 * getCurrentPosition() discards at most four stale PIO RX words and then reads
 * a current sample; it no longer blocks for the rest of the move (the old
 * homing note predates 2.0.2).  The value leads the step pin by the driver
 * pipeline, which is irrelevant at 1 Hz. */
void send_position(int board_id) {
    mc_position_bits_t b = {};
    b.sub = MC_PARAM_POSITION;
    const mc_geometry_t& g = can_node::geometry();
    const uint8_t homed = homing::homedMask();
    for (uint8_t i = 0; i < board::kDriveCount; ++i) {
        uint16_t v = MC_POSITION_BITS_UNHOMED;
        if ((homed & (uint8_t)(1u << i)) != 0) {
            /* 1 Hz telemetry read, not on the homing accept path: the PIO is
               idle outside a search, so the read cannot suspend the loop. */
            const uint16_t payout = mc_position_payout_0p1mm(
                stepper_axes::currentPosition(i), mc_axis_steps_per_mm_q16(i),
                homing::upSign(i));
            v = mc_folded_position_0p1mm(payout, g.top_margin_0p1mm,
                                         g.l_axis_0p1mm[i],
                                         g.bottom_margin_0p1mm);
        }
        switch (i) {
            case 0: b.axis0 = v; break;
            case 1: b.axis1 = v; break;
            case 2: b.axis2 = v; break;
            default: b.axis3 = v; break;
        }
    }
    uint8_t payload[8];
    if (mc_pack_position_bits(&b, payload) != 0) {
        return;
    }
    const int id = mc_id_make(board_id, MC_TYPE_PARAM);
    if (id >= 0) {
        can_node::send((uint16_t)id, payload, 8);
    }
}

bool any_axis_running() {
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::isRunning(i)) {
            return true;
        }
    }
    return false;
}

/* Apply one frame effect in order. StartSpan/StartHoming are the home path's
 * own business (the start result is the state decision); they are skipped
 * here so the home case can run the start after the generic stops. */
void apply_frame_effect(const fly_loop::FrameEffect& fx) {
    switch (fx.kind) {
        case fly_loop::FrameEffectKind::CancelSpan:
            span_measure::cancel();
            break;
        case fly_loop::FrameEffectKind::CancelHoming:
            homing::cancel();
            break;
        case fly_loop::FrameEffectKind::StopPlayback:
            playback::stop();
            break;
        case fly_loop::FrameEffectKind::StopSine:
            stop_sine();
            break;
        case fly_loop::FrameEffectKind::StopAxes:
            for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) {
                    stepper_axes::stop(i);
                }
            }
            break;
        case fly_loop::FrameEffectKind::DisableAxes:
            for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) {
                    stepper_axes::setAxisEnabled(i, false);
                }
            }
            break;
        case fly_loop::FrameEffectKind::EnableAxes:
            for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                if (fx.mask & (uint8_t)(1u << i)) {
                    stepper_axes::setAxisEnabled(i, true);
                }
            }
            break;
        case fly_loop::FrameEffectKind::StartSpan:
        case fly_loop::FrameEffectKind::StartHoming:
            break;
    }
}

void apply_frame(const fly_loop::FrameEffects& fx) {
    for (uint8_t i = 0; i < fx.count; ++i) {
        apply_frame_effect(fx.effects[i]);
    }
    if (fx.node_state_set) {
        s_node_state = fx.node_state;
    }
    if (fx.bootloader_pending) {
        s_bootloader_pending = true;
    }
}

void handle_jog(const fly_loop::FrameEffects& fx, bool up, uint8_t mask,
                uint8_t seq, bool logs) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        stepper_axes::setSpeed(fx.plans[k].axis, fx.plans[k].speed_hz);
        stepper_axes::setAcceleration(fx.plans[k].axis, fx.plans[k].accel_hz2);
        stepper_axes::move(fx.plans[k].axis, fx.plans[k].steps);
    }

    if (logs) {
        const uint8_t shown_mask = mask == 0 ? MC_AXIS_MASK_ALL : mask;
        Serial.print("command: ");
        Serial.print(up ? "UP" : "DOWN");
        Serial.print(" mask=0x");
        Serial.print((unsigned)shown_mask, HEX);
        Serial.print(" steps=");
        Serial.print(fx.plan_count > 0 ? fx.plans[0].steps : 0);
        Serial.print(" hz=");
        Serial.print(fx.plan_count > 0 ? fx.plans[0].speed_hz : 0);
        Serial.print(" seq=");
        Serial.println((unsigned)seq);
    }
}

void handle_move_to(const fly_loop::FrameEffects& fx, uint16_t target_mm,
                    const fly_node::AxisFacts* axis_facts, bool logs) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        stepper_axes::setSpeed(fx.plans[k].axis, fx.plans[k].speed_hz);
        stepper_axes::setAcceleration(fx.plans[k].axis, fx.plans[k].accel_hz2);
        stepper_axes::move(fx.plans[k].axis, fx.plans[k].steps);
        if (logs) {
            Serial.print("move_to: axis ");
            Serial.print(fx.plans[k].axis);
            Serial.print(" target_mm=");
            Serial.print(target_mm);
            if (axis_facts != nullptr) {
                Serial.print(" current=");
                Serial.print(axis_facts[fx.plans[k].axis].current_steps);
            }
            Serial.print(" delta=");
            Serial.print(fx.plans[k].steps);
            Serial.print(" speed=");
            Serial.print(fx.plans[k].speed_hz);
            Serial.print(" accel=");
            Serial.println(fx.plans[k].accel_hz2);
        }
    }
}

void handle_home(const fly_loop::FrameEffects& fx, const mc_home_t& home,
                 bool logs) {
    if (fx.home.kind == fly_node::HomeKind::Reject) {
        if (logs) {
            Serial.println("span: rejected");
        }
        return;
    }

    if (fx.start_pending) {
        if (fx.home.kind == fly_node::HomeKind::Span) {
            if (!span_measure::start(fx.home.span_axis, fx.home.span_turns)) {
                if (logs) {
                    Serial.println("span: rejected");
                }
                return;
            }
            s_node_state = fly_loop::home_frame_state(true, s_node_state);
            if (logs) {
                Serial.print("span: start axis ");
                Serial.println(fx.home.span_axis);
            }
            return;
        }

        homing::Config cfg = homing::defaults();
        fly_node::apply_home_plan(fx.home, &cfg);
        if (!homing::start(home.axis_mask, &cfg)) {
            if (logs) {
                Serial.print("home: rejected (mask=0x");
                Serial.print((unsigned)home.axis_mask, HEX);
                Serial.println(")");
            }
            s_node_state = fly_loop::home_frame_state(false, s_node_state);
            return;
        }
        s_node_state = fly_loop::home_frame_state(true, s_node_state);
        if (logs) {
            Serial.print("home: start (mask=0x");
            Serial.print((unsigned)home.axis_mask, HEX);
            Serial.print(" turns=");
            Serial.print(home.max_turns);
            Serial.println(")");
        }
    }
}

void handle_frame(const can_node::Frame& frame) {
    const int id = frame.id;
    const int board = can_node::assigned_board_id();
    const int field = mc_id_field(id);

    fly_node::FrameInput in = {};
    in.id = id;
    in.board = board;
    in.homing_busy = homing::busy();
    in.node_state = s_node_state;
    in.owns_motion_field = can_node::owns_motion_field(field);

    const bool logs = bench_console::logs_enabled();

    switch (fly_node::classify(in)) {
        case fly_node::Incoming::Ignore:
            return;

        case fly_node::Incoming::Motion: {
            mc_segment_t seg;
            if (mc_unpack_frame(frame.data, frame.dlc, 0, &seg) != 0) return;
            const int window = mc_id_window(id);
            playback::on_motion(field, (uint8_t)(window < 0 ? 0 : window), seg);
            return;
        }

        case fly_node::Incoming::Sync: {
            mc_sync_t sync;
            if (mc_unpack_sync(frame.data, &sync) != 0) return;
            playback::on_sync(sync);
            return;
        }

        case fly_node::Incoming::Command: {
            mc_command_t cmd;
            if (mc_unpack_command(frame.data, frame.dlc, &cmd) != 0) {
                return;
            }
            if (!fly_node::accept_command_action(cmd.action, field, board,
                                                 in.homing_busy,
                                                 in.node_state)) {
                return;
            }

            fly_loop::FrameFacts facts = {};
            facts.axis_mask = cmd.axis_mask;
            switch (cmd.action) {
                case MC_CMD_STOP:
                    facts.kind = fly_loop::FrameKind::Stop;
                    break;
                case MC_CMD_UP:
                    facts.kind = fly_loop::FrameKind::Jog;
                    facts.jog_up = true;
                    facts.distance_mm = cmd.distance_mm;
                    facts.speed_mm_s = cmd.speed_mm_s;
                    break;
                case MC_CMD_DOWN:
                    facts.kind = fly_loop::FrameKind::Jog;
                    facts.jog_up = false;
                    facts.distance_mm = cmd.distance_mm;
                    facts.speed_mm_s = cmd.speed_mm_s;
                    break;
                case MC_CMD_MOVE_TO:
                    facts.kind = fly_loop::FrameKind::MoveTo;
                    facts.distance_mm = cmd.distance_mm;
                    break;
                case MC_CMD_MOTOR_ENABLE:
                    facts.kind = fly_loop::FrameKind::MotorEnable;
                    break;
                case MC_CMD_MOTOR_DISABLE:
                    facts.kind = fly_loop::FrameKind::MotorDisable;
                    break;
                case MC_CMD_ENTER_BOOTLOADER:
                    facts.kind = fly_loop::FrameKind::Bootloader;
                    break;
                default:
                    return;
            }

            fly_node::AxisFacts axis_facts[MC_AXIS_COUNT] = {};
            if (facts.kind == fly_loop::FrameKind::Jog ||
                facts.kind == fly_loop::FrameKind::MoveTo) {
                const uint8_t homed = homing::homedMask();
                for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                    axis_facts[i].driver_ready = tmc2209::ready(i);
                    axis_facts[i].steps_per_mm_q16 = mc_axis_steps_per_mm_q16(i);
                    /* Jog plan-time read, outside any homing accept: the PIO is idle, so the read is safe. */
                    axis_facts[i].current_steps = stepper_axes::currentPosition(i);
                    axis_facts[i].up_sign = homing::upSign(i);
                    if (facts.kind == fly_loop::FrameKind::MoveTo) {
                        axis_facts[i].homed = (homed & (uint8_t)(1u << i)) != 0;
                    }
                }
                facts.axis_facts = axis_facts;
            }

            const fly_loop::FrameEffects fx = fly_loop::frame_effects(facts);
            apply_frame(fx);

            if (facts.kind == fly_loop::FrameKind::Jog) {
                handle_jog(fx, facts.jog_up, cmd.axis_mask, cmd.seq, logs);
            } else if (facts.kind == fly_loop::FrameKind::MoveTo) {
                handle_move_to(fx, cmd.distance_mm, axis_facts, logs);
            } else if (facts.kind == fly_loop::FrameKind::Bootloader) {
                /* The effects set s_bootloader_pending; nothing else here. */
            } else if (facts.kind == fly_loop::FrameKind::MotorDisable ||
                       facts.kind == fly_loop::FrameKind::MotorEnable) {
                if (logs) {
                    const uint8_t mask = cmd.axis_mask == 0
                                             ? MC_AXIS_MASK_ALL
                                             : cmd.axis_mask;
                    Serial.print("command: MOTORS ");
                    Serial.print(facts.kind == fly_loop::FrameKind::MotorEnable
                                     ? "ON"
                                     : "OFF");
                    Serial.print(" mask=0x");
                    Serial.println((unsigned)mask, HEX);
                }
            } else {
                /* Stop/Reidentify share the plan; STOP is applied inside
                 * apply_frame. */
                if (logs) {
                    Serial.println("command: STOP");
                }
            }
            return;
        }

        case fly_node::Incoming::Home: {
            mc_home_t home = {};
            if (mc_unpack_home_ex(frame.data, frame.dlc, &home) != 0) {
                return;
            }

            uint16_t microsteps[MC_AXIS_COUNT] = {};
            int32_t q16[MC_AXIS_COUNT] = {};
            for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                microsteps[i] = tmc2209::microsteps(i);
                q16[i] = mc_axis_steps_per_mm_q16(i);
            }

            fly_loop::FrameFacts facts = {};
            facts.kind = fly_loop::FrameKind::Home;
            facts.home = home;
            facts.microsteps = &microsteps;
            facts.steps_per_mm_q16 = &q16;

            const fly_loop::FrameEffects fx = fly_loop::frame_effects(facts);
            apply_frame(fx);
            handle_home(fx, home, logs);
            return;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("Fly boot: serial");
    /* Bring the console up before any blocking init so a stuck CAN/PIO
     * claim can be diagnosed over USB instead of looking like a dead board. */
    bench_console::begin();
    Serial.println("Fly boot: console");
    (void)mc_get_ticks_per_s();

    /* The fly_loop composition state: the supply-loss guard's
     * last-check timestamp and latch. */
    s_loop_state = fly_loop::State{};

    // can_node::begin() claims PIO1. Wait for that claim so the stepper
    // engine can only select PIO0. Do not hang the whole node on it.
    for (uint32_t start = millis(); !can_node::ready() &&
         (uint32_t)(millis() - start) < 2000u;) {
        delay(1);
    }
    if (!can_node::ready()) {
        Serial.println("Fly boot: CAN not ready after 2 s");
        s_node_state = MC_STATUS_FAULT;
    } else {
        Serial.println("Fly boot: CAN ready");
    }

    stepper_axes::begin();
    Serial.println("Fly boot: stepper");
    playback::begin();

    tmc2209::set_log_sink(tmc_log_line);
    const uint8_t tmc_all = kTmcAll;
    uint8_t tmc_ready = tmc2209::begin();
    // The UART occasionally loses a write-verification frame at power-on.
    // Re-run the (idempotent, write-only) bring-up before declaring a
    // non-fault wait state. An unpowered TMC UART is retried from loop().
    for (uint8_t attempt = 1;
         attempt <= fly_node::kTmcBootRetries && tmc_ready != tmc_all;
         ++attempt) {
        Serial.print("TMC init incomplete (ready=0x");
        Serial.print(tmc_ready, HEX);
        Serial.print("); retry ");
        Serial.println(attempt);
        delay(fly_node::kTmcBootRetryMs);
        tmc_ready = tmc2209::begin();
    }
    s_tmc_ready = tmc_ready;
    Serial.print("Fly boot: tmc ready=0x");
    Serial.println(tmc_ready, HEX);
    uint8_t axes_configured = 0;
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::axis(i) != nullptr) {
            axes_configured++;
        }
    }
    if (tmc_ready != tmc_all) {
        s_node_state = MC_STATUS_WAIT_DRIVER;
    }

    status_led::init();
    status_led::set(status_led::State::Boot);
    s_boot_start_ms = millis();

    Serial.print("Fly-Micro4: CAN core=1, stepper axes on PIO0=");
    Serial.print(axes_configured);
    Serial.print(", TMC ready=0x");
    Serial.print(tmc_ready, HEX);
    Serial.println("; axes stay disabled until enable <axis> 1");
}

void setup1() {
    can_node::begin();
}

void loop() {
    if (can_node::ready()) {
        can_node::tick();
        can_node::Frame frame;
        while (can_node::poll(&frame)) {
            handle_frame(frame);
        }
    }

    if (!s_bootloader_pending && can_node::take_reidentify_request()) {
        /* Re-identify drops the RAM board ID: stop the axes but never drive
         * them disabled. */
        fly_loop::FrameFacts rfacts = {};
        rfacts.kind = fly_loop::FrameKind::Reidentify;
        rfacts.axis_mask = MC_AXIS_MASK_ALL;
        const fly_loop::FrameEffects rex = fly_loop::frame_effects(rfacts);
        apply_frame(rex);
        if (bench_console::logs_enabled()) {
            Serial.println("command: re-identify; axes stopped");
        }
    }

    /* Drain the bench console before gathering facts so a `reinit` command
     * is seen this iteration. */
    bench_console::poll();

    const uint32_t now = millis();
    const int id = can_node::assigned_board_id();

    fly_loop::Facts facts = {};
    facts.tmc_ready = s_tmc_ready;
    facts.homing_busy = homing::busy();
    facts.span_busy = span_measure::busy();
    facts.playback_active = playback::active();
    facts.sine_active = sine_active();
    facts.axis_running_mask = 0;
    for (uint8_t i = 0; i < board::kDriveCount; ++i) {
        if (stepper_axes::isRunning(i)) {
            facts.axis_running_mask |= (uint8_t)(1u << i);
        }
    }
    facts.supply_lost_mask = tmc2209::supplyLostMask();
    facts.diag_latch_mask = tmc2209::takeDiagEvents();
    facts.board_id = id;
    facts.current_state = s_node_state;
    facts.homing_faulted = homing::faulted();
    facts.playback_fault_flags = playback::fault_flags();
    facts.reinit_requested = bench_console::take_reinit_request();
    facts.bootloader_pending = s_bootloader_pending;

    const fly_loop::Effects effects = fly_loop::poll(
        now, facts, s_loop_state, &s_status_beat, &s_health_beat,
        &s_position_beat);

    s_node_state = effects.node_state;

    int32_t diag_position = 0;
    uint8_t diag_abort_mask = 0;
    bool diag_aborted = false;

    for (uint8_t i = 0; i < effects.count; ++i) {
        const fly_loop::Effect& e = effects.effects[i];
        switch (e.kind) {
            case fly_loop::EffectKind::BootloaderStep:
                if (fly_safety::bootloader_step(fly_hw_bsp())) {
                    return;   /* the hardware reset follows in the same poll */
                }
                break;
            case fly_loop::EffectKind::DiagAbortAxes: {
                diag_abort_mask = e.mask;
                diag_aborted = true;
                const fly_bsp::Ops& bsp = fly_hw_bsp();
                for (uint8_t a = 0; a < board::kDriveCount; ++a) {
                    if (e.mask & (uint8_t)(1u << a)) {
                        /* The one extra line the adapter owns: the position
                         * read for the log. The guard is outside any homing
                         * accept (the axis is being stopped), so the read does
                         * not suspend. */
                        if (diag_position == 0) {
                            diag_position = bsp.stepper_position(bsp.ctx, a);
                        }
                        bsp.stepper_abort(bsp.ctx, a);
                    }
                }
                break;
            }
            case fly_loop::EffectKind::DiagStopGenerators:
                playback::stop();
                stop_sine();
                span_measure::cancel();
                break;
            case fly_loop::EffectKind::DiagInvalidateHomes:
                homing::invalidate(e.mask);
                break;
            case fly_loop::EffectKind::DiagFault:
                s_node_state = MC_STATUS_FAULT;
                break;
            case fly_loop::EffectKind::PlaybackPoll:
                playback::poll();
                break;
            case fly_loop::EffectKind::SinePoll:
                poll_sine();
                break;
            case fly_loop::EffectKind::SupplyLoss:
                if (effects.wait_driver) {
                    /* VM-loss edge: the disable and tmc_ready reset happen
                     * in the flag application below. */
                    if (bench_console::logs_enabled()) {
                        Serial.print("tmc: motor supply lost (mask=0x");
                        Serial.print(facts.supply_lost_mask, HEX);
                        Serial.println("); axes disabled");
                    }
                } else {
                    if (bench_console::logs_enabled()) {
                        Serial.println("tmc: motor supply present; re-init");
                    }
                }
                break;
            case fly_loop::EffectKind::TmcPoll:
                tmc2209::poll(now);
                break;
            case fly_loop::EffectKind::HomingPoll:
                homing::poll(millis());
                break;
            case fly_loop::EffectKind::SpanPoll:
                span_measure::poll();
                break;
            case fly_loop::EffectKind::ReinitAbortHoming:
                homing::abort();
                break;
            case fly_loop::EffectKind::ReinitStopAllAxes:
                stepper_axes::stopAll();
                break;
            case fly_loop::EffectKind::ReinitDisableAllAxes:
                stepper_axes::setEnabled(false);
                break;
            case fly_loop::EffectKind::ReinitTmcBegin: {
                const uint8_t ready = tmc2209::begin();
                s_tmc_ready = ready;
                s_node_state = fly_loop::reinit_state(ready);
                if (ready == kTmcAll) {
                    status_led::clear_fault();
                }
                Serial.print("reinit: TMC ready=0x");
                Serial.print(ready, HEX);
                Serial.println("; axes stay disabled");
                break;
            }
            case fly_loop::EffectKind::HeartbeatReset:
                /* The reset already happened inside fly_loop::poll. */
                break;
            case fly_loop::EffectKind::HeartbeatStatusSend:
                if (id >= 0) {
                    send_status(id);
                }
                break;
            case fly_loop::EffectKind::HeartbeatHealthSend:
                if (id >= 0) {
                    send_health(id);
                }
                break;
            case fly_loop::EffectKind::HeartbeatPositionSend:
                if (id >= 0) {
                    send_position(id);
                }
                break;
        }
    }

    /* VM-loss side effects: the loss edge disables every axis, forces
     * tmc_ready to 0 and requests WAIT_DRIVER; recovery re-runs bring-up
     * through the idle retry. */
    if (effects.disable_axes) {
        stepper_axes::setEnabled(false);
    }
    if (effects.tmc_ready_changed) {
        s_tmc_ready = effects.tmc_ready;
    }
    if (diag_aborted && bench_console::logs_enabled()) {
        Serial.print("endstop: emergency stop mask=0x");
        Serial.print(diag_abort_mask, HEX);
        Serial.print("; home invalidated; position=");
        Serial.println(diag_position);
    }

    // A TMC UART that is unpowered at boot is not a fault: retry the
    // idempotent bring-up while nothing is moving. The panel sees
    // MC_STATUS_WAIT_DRIVER until every driver answers.
    const bool tmc_idle = !homing::busy() && !span_measure::busy() &&
                          !playback::active() && !sine_active() &&
                          !any_axis_running();
    if (s_tmc_ready != kTmcAll &&
        fly_node::tmc_idle_retry_due(&s_tmc_retry, now, tmc_idle)) {
        const uint8_t ready = tmc2209::begin();
        s_tmc_ready = ready;
        if (ready == kTmcAll) {
            status_led::clear_fault();
            s_node_state = MC_STATUS_IDLE;
            Serial.println("tmc: driver power ready");
        } else if (bench_console::logs_enabled()) {
            Serial.print("tmc: still not ready (0x");
            Serial.print(ready, HEX);
            Serial.println("); retrying");
        }
    }

    if (!s_boot_done && (int32_t)(now - s_boot_start_ms) >= 500) {
        s_boot_done = true;
    }
    if (s_boot_done) {
        if (id < 0) {
            status_led::set(status_led::State::Unidentified);
        } else {
            status_led::set_mc_state(s_node_state);
        }
    }
    status_led::tick(now);

    static uint32_t next_report_ms = 0;
    if (bench_console::logs_enabled() && (int32_t)(now - next_report_ms) >= 0) {
        next_report_ms = now + 1000;
        can_node::Stats s = can_node::stats();
        Serial.print("can rx=");
        Serial.print(s.rx);
        Serial.print(" tx=");
        Serial.print(s.tx);
        Serial.print(" err=");
        Serial.print(s.error);
        Serial.print(" drop=");
        Serial.println(s.dropped);
    }

    if (playback::active() || sine_active()) {
        delayMicroseconds(250);
    } else {
        delay(1);
    }
}

void loop1() {
    tight_loop_contents();
}
