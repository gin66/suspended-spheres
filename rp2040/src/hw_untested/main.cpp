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
#include <stdio.h>
#include <pico/stdlib.h>

#include "bench_console.h"
#include "fly_log.h"
#include "board_pins.h"
#include "can_node.h"
#include "fly_bsp_hw.h"
#include "fly_iterate.h"
#include "fly_loop.h"
#include "fly_node.h"
#include "fly_safety.h"
#include "homing.h"
#include "homing_ctrl.h"
#include "motion_core.h"
#include "playback.h"
#include "sine.h"
#include "span_measure.h"
#include "status_led.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "tmc_log.h"

/* The one homing policy instance of the node. Every consumer names it through
 * homing_ctrl.h; the policy itself names no file-scope static. */
homing::Controller homing_ctrl;

namespace {

void tmc_log_line(const char* text) { fly_log("%s", text); }

/* The trace storage of the one homing policy instance (homing_ctrl). The
 * policy state itself is owned by the loop; nothing here is policy. */
homing_trace::Entry s_sg_log_storage[homing::kSgLogSize];

// The homing log sink. Debug output must never stall the control loop: a
// blocking write holds the host for up to a second per call, so a line is
// dropped when the TX FIFO has no room.
bool homing_log_room(void*) {
    return Serial.availableForWrite() >= 256;
}

void homing_log_line(const char* text, void*) { Serial.print(text); }

// The driver's normal settings for one axis, saved for the restore.
bool homing_driver_config(void*, uint8_t axis,
                          homing_core::RestoreState* out) {
    const tmc2209::Config& cfg = tmc2209::config(axis);
    out->run_ma = cfg.run_ma;
    out->hold_ma = cfg.hold_ma;
    out->sgthrs = cfg.sgthrs;
    out->tcoolthrs = cfg.tcoolthrs;
    return true;
}

int32_t homing_steps_per_mm(void*, uint8_t axis) {
    const int32_t q = mc_axis_steps_per_mm_q16(axis);
    return q > 0 ? q : mc_steps_per_mm_q16();
}

inline void stop_sine() { sine::stop(); }

constexpr uint8_t kTmcAll = (1u << board::kDriveCount) - 1u;

/* The loop policy state. It used to be file-scope statics in this file; the
 * iteration that owns it is lib/fly_loop `iterate` (doc/todo/hostgate-07). */
fly_loop::AppState s_app;

/* The non-lib adapters of one iteration. Everything else the loop touches is
 * a lib module or the passed fly_bsp::Ops. */
void handle_frame(const can_node::Frame& frame);
void apply_frame(const fly_loop::FrameEffects& fx);

void rt_service_can(void*) {
    if (can_node::ready()) {
        can_node::tick();
        can_node::Frame frame;
        while (can_node::poll(&frame)) {
            handle_frame(frame);
        }
    }
    if (!s_app.bootloader_pending && can_node::take_reidentify_request()) {
        /* Re-identify drops the RAM board ID: stop the axes but never drive
         * them disabled. */
        fly_loop::FrameFacts rfacts = {};
        rfacts.kind = fly_loop::FrameKind::Reidentify;
        rfacts.axis_mask = MC_AXIS_MASK_ALL;
        const fly_loop::FrameEffects rex = fly_loop::frame_effects(rfacts);
        apply_frame(rex);
        fly_log("command: re-identify; axes stopped\n");
    }
}

int rt_board_id(void*) { return can_node::assigned_board_id(); }

bool rt_send_can(void*, int id, const uint8_t* data, uint8_t dlc) {
    if (id < 0) return false;
    can_node::send((uint16_t)id, data, dlc);
    return true;
}

const mc_geometry_t* rt_geometry(void*) { return &can_node::geometry(); }

void rt_poll_console(void*) { bench_console::poll(); }

bool rt_take_reinit(void*) { return bench_console::take_reinit_request(); }

uint8_t rt_take_diag_events(void*) { return tmc2209::takeDiagEvents(); }

uint8_t rt_supply_lost(void*) { return tmc2209::supplyLostMask(); }

void rt_tmc_poll(void*, uint32_t now_ms) { tmc2209::poll(now_ms); }

uint8_t rt_tmc_begin(void*) { return tmc2209::begin(); }

int rt_mcu_temp(void*) {
    float t = analogReadTemp();
    if (t < -128.0f) t = -128.0f;
    if (t > 127.0f) t = 127.0f;
    return (int)lroundf(t);
}

void rt_log_line(void*, const char* text) { fly_log("%s", text); }

bool rt_console_stats(void*) {
    if (!bench_console::logs_enabled()) return false;
    can_node::Stats s = can_node::stats();
    fly_log("can rx=%u tx=%u err=%u drop=%u\n", (unsigned)s.rx, (unsigned)s.tx,
            (unsigned)s.error, (unsigned)s.dropped);
    return true;
}

const fly_loop::Runtime s_runtime = {
    nullptr,          rt_service_can,    rt_board_id,
    rt_send_can,      rt_geometry,       rt_poll_console,
    rt_take_reinit,   rt_take_diag_events, rt_supply_lost,
    rt_tmc_poll,      rt_tmc_begin,      rt_mcu_temp,
    rt_log_line,      rt_console_stats,
};

/* Apply one frame effect in order. StartSpan/StartHoming are the home path's
 * own business (the start result is the state decision); they are skipped
 * here so the home case can run the start after the generic stops. */
void apply_frame_effect(const fly_loop::FrameEffect& fx) {
    switch (fx.kind) {
        case fly_loop::FrameEffectKind::CancelSpan:
            span_measure::cancel();
            break;
        case fly_loop::FrameEffectKind::CancelHoming:
            homing::cancel(homing_ctrl, fly_hw_bsp());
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
        s_app.node_state = fx.node_state;
    }
    if (fx.bootloader_pending) {
        s_app.bootloader_pending = true;
    }
}

void handle_jog(const fly_loop::FrameEffects& fx, bool up, uint8_t mask,
                uint8_t seq) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        stepper_axes::setSpeed(fx.plans[k].axis, fx.plans[k].speed_hz);
        stepper_axes::setAcceleration(fx.plans[k].axis, fx.plans[k].accel_hz2);
        stepper_axes::move(fx.plans[k].axis, fx.plans[k].steps);
    }

    const uint8_t shown_mask = mask == 0 ? MC_AXIS_MASK_ALL : mask;
    fly_log("command: %s mask=0x%02X steps=%ld hz=%u seq=%u\n",
            up ? "UP" : "DOWN", (unsigned)shown_mask,
            (long)(fx.plan_count > 0 ? fx.plans[0].steps : 0),
            (unsigned)(fx.plan_count > 0 ? fx.plans[0].speed_hz : 0),
            (unsigned)seq);
}

void handle_move_to(const fly_loop::FrameEffects& fx, uint16_t target_mm,
                    const fly_node::AxisFacts* axis_facts) {
    for (uint8_t k = 0; k < fx.plan_count; ++k) {
        stepper_axes::setSpeed(fx.plans[k].axis, fx.plans[k].speed_hz);
        stepper_axes::setAcceleration(fx.plans[k].axis, fx.plans[k].accel_hz2);
        stepper_axes::move(fx.plans[k].axis, fx.plans[k].steps);
        char currentbuf[24] = "";
        if (axis_facts != nullptr) {
            snprintf(currentbuf, sizeof(currentbuf), " current=%ld",
                     (long)axis_facts[fx.plans[k].axis].current_steps);
        }
        fly_log("move_to: axis %u target_mm=%u%s delta=%ld speed=%u accel=%u\n",
                (unsigned)fx.plans[k].axis, (unsigned)target_mm, currentbuf,
                (long)fx.plans[k].steps, (unsigned)fx.plans[k].speed_hz,
                (unsigned)fx.plans[k].accel_hz2);
    }
}

void handle_home(const fly_loop::FrameEffects& fx, const mc_home_t& home) {
    if (fx.home.kind == fly_node::HomeKind::Reject) {
        fly_log("span: rejected\n");
        return;
    }

    if (fx.start_pending) {
        if (fx.home.kind == fly_node::HomeKind::Span) {
            if (!span_measure::start(fx.home.span_axis, fx.home.span_turns)) {
                fly_log("span: rejected\n");
                return;
            }
            s_app.node_state = fly_loop::home_frame_state(true, s_app.node_state);
            fly_log("span: start axis %u\n", (unsigned)fx.home.span_axis);
            return;
        }

        homing::Config cfg = homing::defaults(homing_ctrl);
        fly_node::apply_home_plan(fx.home, &cfg);
        if (!homing::start(homing_ctrl, fly_hw_bsp(), home.axis_mask, &cfg)) {
            fly_log("home: rejected (mask=0x%02X)\n",
                    (unsigned)home.axis_mask);
            s_app.node_state = fly_loop::home_frame_state(false, s_app.node_state);
            return;
        }
        s_app.node_state = fly_loop::home_frame_state(true, s_app.node_state);
        fly_log("home: start (mask=0x%02X turns=%u)\n",
                (unsigned)home.axis_mask, (unsigned)home.max_turns);
    }
}

void handle_frame(const can_node::Frame& frame) {
    const int id = frame.id;
    const int board = can_node::assigned_board_id();
    const int field = mc_id_field(id);

    fly_node::FrameInput in = {};
    in.id = id;
    in.board = board;
    in.homing_busy = homing::busy(homing_ctrl);
    in.node_state = s_app.node_state;
    in.owns_motion_field = can_node::owns_motion_field(field);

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
                const uint8_t homed = homing::homedMask(homing_ctrl);
                for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                    axis_facts[i].driver_ready = tmc2209::ready(i);
                    axis_facts[i].steps_per_mm_q16 = mc_axis_steps_per_mm_q16(i);
                    /* Jog plan-time read, outside any homing accept: the PIO is idle, so the read is safe. */
                    axis_facts[i].current_steps = stepper_axes::currentPosition(i);
                    axis_facts[i].up_sign = homing::upSign(homing_ctrl, i);
                    if (facts.kind == fly_loop::FrameKind::MoveTo) {
                        axis_facts[i].homed = (homed & (uint8_t)(1u << i)) != 0;
                    }
                }
                facts.axis_facts = axis_facts;
            }

            const fly_loop::FrameEffects fx = fly_loop::frame_effects(facts);
            apply_frame(fx);

            if (facts.kind == fly_loop::FrameKind::Jog) {
                handle_jog(fx, facts.jog_up, cmd.axis_mask, cmd.seq);
            } else if (facts.kind == fly_loop::FrameKind::MoveTo) {
                handle_move_to(fx, cmd.distance_mm, axis_facts);
            } else if (facts.kind == fly_loop::FrameKind::Bootloader) {
                /* The effects set s_app.bootloader_pending; nothing else here. */
            } else if (facts.kind == fly_loop::FrameKind::MotorDisable ||
                       facts.kind == fly_loop::FrameKind::MotorEnable) {
                const uint8_t mask = cmd.axis_mask == 0
                                         ? MC_AXIS_MASK_ALL
                                         : cmd.axis_mask;
                fly_log("command: MOTORS %s mask=0x%02X\n",
                        facts.kind == fly_loop::FrameKind::MotorEnable
                            ? "ON"
                            : "OFF",
                        (unsigned)mask);
            } else {
                /* Stop/Reidentify share the plan; STOP is applied inside
                 * apply_frame. */
                fly_log("command: STOP\n");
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
            handle_home(fx, home);
            return;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(100);
    fly_log("Fly boot: serial\n");
    homing::init(homing_ctrl, homing::Config{}, s_sg_log_storage);
    homing_ctrl.log_line = homing_log_line;
    homing_ctrl.log_ctx = nullptr;
    homing_ctrl.log_room = homing_log_room;
    homing_ctrl.driver_config = homing_driver_config;
    homing_ctrl.steps_per_mm_q16 = homing_steps_per_mm;
    /* Bring the console up before any blocking init so a stuck CAN/PIO
     * claim can be diagnosed over USB instead of looking like a dead board. */
    bench_console::begin();
    fly_log("Fly boot: console\n");
    (void)mc_get_ticks_per_s();

    /* The fly_loop composition state: the supply-loss guard's
     * last-check timestamp and latch. */
    s_app.loop_state = fly_loop::State{};

    // can_node::begin() claims PIO1. Wait for that claim so the stepper
    // engine can only select PIO0. Do not hang the whole node on it.
    for (uint32_t start = millis(); !can_node::ready() &&
         (uint32_t)(millis() - start) < 2000u;) {
        delay(1);
    }
    if (!can_node::ready()) {
        fly_log("Fly boot: CAN not ready after 2 s\n");
        s_app.node_state = MC_STATUS_FAULT;
    } else {
        fly_log("Fly boot: CAN ready\n");
    }

    stepper_axes::begin();
    fly_log("Fly boot: stepper\n");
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
        fly_log("TMC init incomplete (ready=0x%02X); retry %u\n",
                (unsigned)tmc_ready, (unsigned)attempt);
        delay(fly_node::kTmcBootRetryMs);
        tmc_ready = tmc2209::begin();
    }
    s_app.tmc_ready = tmc_ready;
    fly_log("Fly boot: tmc ready=0x%02X\n", (unsigned)tmc_ready);
    uint8_t axes_configured = 0;
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::axis(i) != nullptr) {
            axes_configured++;
        }
    }
    if (tmc_ready != tmc_all) {
        s_app.node_state = MC_STATUS_WAIT_DRIVER;
    }

    status_led::init();
    status_led::set(status_led::State::Boot);
    s_app.boot_start_ms = millis();

    fly_log("Fly-Micro4: CAN core=1, stepper axes on PIO0=%u, TMC ready=0x%02X; "
            "axes stay disabled until enable <axis> 1\n",
            (unsigned)axes_configured, (unsigned)tmc_ready);
}

void setup1() {
    can_node::begin();
}


void loop() {
    /* One iteration above the BSP; the pace is hardware pacing. */
    delayMicroseconds(fly_loop::iterate(fly_hw_bsp(), s_runtime, homing_ctrl,
                                        s_app));
}

void loop1() {
    tight_loop_contents();
}
