/* main.cpp - Fly-Micro4 node firmware entry point.
 *
 * Core split (RP2040):
 *   core 1  vanilla can2040 on PIO1: init, IRQ handler and all receive work
 *   core 0  FastAccelStepper on PIO0: one state machine per drive
 *
 * PIO1 and its interrupt stay on core 1 so the CAN parser is not delayed by
 * the stepper task, the USB stack or the status printing on core 0.
 *
 * Core 0 decodes COMMAND (type 4) and HOME (type 5) frames. Commands drive
 * the four axes through stepper_axes; HOME runs the StallGuard state machine
 * in homing.cpp one axis at a time. A broadcast REIDENTIFY drops the RAM board
 * ID so a rebooted master can find the board again. The TMC2209s are
 * configured over UART at boot.
 */

#include <Arduino.h>
#include <math.h>
#include <pico/stdlib.h>

#include "bench_console.h"
#include "board_pins.h"
#include "can_node.h"
#include "fly_bsp_hw.h"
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
 * so the CAN/stop paths stay identical. */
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
uint32_t s_supply_check_ms = 0;
bool s_supply_lost = false;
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

void apply_stop(const fly_node::StopPlan& plan) {
    for (uint8_t k = 0; k < plan.count; ++k) {
        switch (plan.actions[k]) {
            case fly_node::StopAction::CancelSpan:
                span_measure::cancel();
                break;
            case fly_node::StopAction::CancelHoming:
                homing::cancel();
                break;
            case fly_node::StopAction::StopPlayback:
                playback::stop();
                break;
            case fly_node::StopAction::StopSine:
                stop_sine();
                break;
            case fly_node::StopAction::StopAxes:
                for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                    if (plan.axis_mask & (uint8_t)(1u << i)) {
                        stepper_axes::stop(i);
                    }
                }
                break;
        }
    }
    s_node_state = plan.node_state;
}

bool any_axis_running() {
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::isRunning(i)) {
            return true;
        }
    }
    return false;
}

/* Runtime endstop guard. A DIAG rising edge on an axis that is still stepping
 * during normal motion is an error: with all axes moving, the assertion is not
 * proof that this axis reached the upper stop (StallGuard can pulse in free
 * travel). Stop every generator and force the axes to a standstill (no
 * deceleration ramp), keep the commanded position, and drop the home reference
 * so the axis must be homed again. Homing is excluded: it owns the DIAG edges,
 * treats the hit as expected, and re-references the axis itself. */
void guard_endstop(uint8_t latch_mask) {
    uint8_t running = 0;
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::isRunning(i)) {
            running |= (uint8_t)(1u << i);
        }
    }
    const fly_safety::GuardAction action =
        fly_safety::guard_on_diag(latch_mask, running);
    if (action.abort_mask == 0) {
        return;
    }

    int32_t position = 0;
    const fly_bsp::Ops& bsp = fly_hw_bsp();
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (action.abort_mask & (uint8_t)(1u << i)) {
            if (position == 0) {
                position = bsp.stepper_position(bsp.ctx, i);
            }
            bsp.stepper_abort(bsp.ctx, i);
        }
    }
    if (action.stop_generators) {
        playback::stop();
        stop_sine();
        span_measure::cancel();
    }
    homing::invalidate(action.invalidate_mask);
    if (action.fault) {
        s_node_state = MC_STATUS_FAULT;
    }

    if (bench_console::logs_enabled()) {
        Serial.print("endstop: emergency stop mask=0x");
        Serial.print((unsigned)action.abort_mask, HEX);
        Serial.print("; home invalidated; position=");
        Serial.println(position);
    }
}

void jog(bool up, uint8_t mask, uint16_t distance_mm, uint16_t speed_mm_s,
         uint8_t seq) {
    playback::stop();
    stop_sine();

    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        facts[i].driver_ready = tmc2209::ready(i);
        facts[i].steps_per_mm_q16 = mc_axis_steps_per_mm_q16(i);
        facts[i].current_steps = stepper_axes::currentPosition(i);
        facts[i].up_sign = homing::upSign(i);
    }
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n = fly_node::plan_jog(up, mask, distance_mm, speed_mm_s,
                                         facts, plans);
    for (uint8_t k = 0; k < n; ++k) {
        stepper_axes::setSpeed(plans[k].axis, plans[k].speed_hz);
        stepper_axes::setAcceleration(plans[k].axis, plans[k].accel_hz2);
        stepper_axes::move(plans[k].axis, plans[k].steps);
    }

    if (bench_console::logs_enabled()) {
        const uint8_t shown_mask = mask == 0 ? MC_AXIS_MASK_ALL : mask;
        Serial.print("command: ");
        Serial.print(up ? "UP" : "DOWN");
        Serial.print(" mask=0x");
        Serial.print((unsigned)shown_mask, HEX);
        Serial.print(" steps=");
        Serial.print(n > 0 ? plans[0].steps : 0);
        Serial.print(" hz=");
        Serial.print(n > 0 ? plans[0].speed_hz : 0);
        Serial.print(" seq=");
        Serial.println((unsigned)seq);
    }
}

void move_to(uint8_t mask, uint16_t target_mm, uint8_t seq) {
    (void)seq;
    playback::stop();
    stop_sine();

    const uint8_t homed = homing::homedMask();
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (uint8_t i = 0; i < board::kDriveCount; ++i) {
        facts[i].homed = (homed & (uint8_t)(1u << i)) != 0;
        facts[i].steps_per_mm_q16 = mc_axis_steps_per_mm_q16(i);
        facts[i].current_steps = stepper_axes::currentPosition(i);
        facts[i].up_sign = homing::upSign(i);
    }
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    const uint8_t n = fly_node::plan_move_to(mask, target_mm, facts, plans);
    for (uint8_t k = 0; k < n; ++k) {
        stepper_axes::setSpeed(plans[k].axis, plans[k].speed_hz);
        stepper_axes::setAcceleration(plans[k].axis, plans[k].accel_hz2);
        stepper_axes::move(plans[k].axis, plans[k].steps);
        if (bench_console::logs_enabled()) {
            Serial.print("move_to: axis ");
            Serial.print(plans[k].axis);
            Serial.print(" target_mm=");
            Serial.print(target_mm);
            Serial.print(" current=");
            Serial.print(facts[plans[k].axis].current_steps);
            Serial.print(" delta=");
            Serial.print(plans[k].steps);
            Serial.print(" speed=");
            Serial.print(plans[k].speed_hz);
            Serial.print(" accel=");
            Serial.println(plans[k].accel_hz2);
        }
    }
    s_node_state = MC_STATUS_HOLDING;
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
            if (cmd.action == MC_CMD_STOP) {
                apply_stop(fly_node::plan_stop(cmd.axis_mask));
                if (bench_console::logs_enabled()) {
                    Serial.println("command: STOP");
                }
            } else if (cmd.action == MC_CMD_UP) {
                jog(true, cmd.axis_mask, cmd.distance_mm, cmd.speed_mm_s,
                     cmd.seq);
            } else if (cmd.action == MC_CMD_DOWN) {
                jog(false, cmd.axis_mask, cmd.distance_mm, cmd.speed_mm_s,
                     cmd.seq);
            } else if (cmd.action == MC_CMD_MOVE_TO) {
                move_to(cmd.axis_mask, cmd.distance_mm, cmd.seq);
            } else if (cmd.action == MC_CMD_MOTOR_ENABLE ||
                       cmd.action == MC_CMD_MOTOR_DISABLE) {
                const uint8_t mask = cmd.axis_mask == 0
                                         ? MC_AXIS_MASK_ALL
                                         : cmd.axis_mask;
                const bool enable = cmd.action == MC_CMD_MOTOR_ENABLE;
                if (!enable) {
                    homing::cancel();
                    span_measure::cancel();
                    playback::stop();
                    stop_sine();
                }
                for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                    if (mask & (uint8_t)(1u << i)) {
                        stepper_axes::setAxisEnabled(i, enable);
                    }
                }
                if (bench_console::logs_enabled()) {
                    Serial.print("command: MOTORS ");
                    Serial.print(enable ? "ON" : "OFF");
                    Serial.print(" mask=0x");
                    Serial.println((unsigned)mask, HEX);
                }
            } else if (cmd.action == MC_CMD_ENTER_BOOTLOADER) {
                homing::cancel();
                playback::stop();
                stop_sine();
                /* The loop drives the stop/wait/disable/reset order through
                 * fly_safety::bootloader_step. */
                s_bootloader_pending = true;
            }
            return;
        }

        case fly_node::Incoming::Home: {
            mc_home_t home = {};
            if (mc_unpack_home_ex(frame.data, frame.dlc, &home) != 0) {
                return;
            }
            playback::stop();
            stop_sine();

            uint16_t microsteps[MC_AXIS_COUNT] = {};
            int32_t q16[MC_AXIS_COUNT] = {};
            for (uint8_t i = 0; i < board::kDriveCount; ++i) {
                microsteps[i] = tmc2209::microsteps(i);
                q16[i] = mc_axis_steps_per_mm_q16(i);
            }
            const fly_node::HomePlan plan =
                fly_node::plan_home(home, microsteps, q16);

            if (plan.kind == fly_node::HomeKind::Reject) {
                if (bench_console::logs_enabled()) {
                    Serial.println("span: rejected");
                }
                return;
            }
            if (plan.kind == fly_node::HomeKind::Span) {
                if (!span_measure::start(plan.span_axis, plan.span_turns)) {
                    if (bench_console::logs_enabled()) {
                        Serial.println("span: rejected");
                    }
                    return;
                }
                s_node_state = MC_STATUS_HOMING;
                if (bench_console::logs_enabled()) {
                    Serial.print("span: start axis ");
                    Serial.println(plan.span_axis);
                }
                return;
            }

            homing::Config cfg = homing::defaults();
            fly_node::apply_home_plan(plan, &cfg);
            if (!homing::start(home.axis_mask, &cfg)) {
                if (bench_console::logs_enabled()) {
                    Serial.print("home: rejected (mask=0x");
                    Serial.print((unsigned)home.axis_mask, HEX);
                    Serial.println(")");
                }
                return;
            }
            s_node_state = MC_STATUS_HOMING;
            if (bench_console::logs_enabled()) {
                Serial.print("home: start (mask=0x");
                Serial.print((unsigned)home.axis_mask, HEX);
                Serial.print(" turns=");
                Serial.print(home.max_turns);
                Serial.println(")");
            }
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

    if (s_bootloader_pending) {
        if (fly_safety::bootloader_step(fly_hw_bsp())) {
            return;   /* the hardware reset follows in the same poll */
        }
    }

    if (can_node::take_reidentify_request()) {
        /* can_node dropped the RAM ID in the receive path. Leave the
         * outputs enabled so a partly wound ball is held, not dropped. */
        apply_stop(fly_node::plan_stop(MC_AXIS_MASK_ALL));
        if (bench_console::logs_enabled()) {
            Serial.println("command: re-identify; axes stopped");
        }
    }

    // Take the DIAG edges before generating any motion, so an endstop hit
    // stops the generators in this iteration. This is GPIO-only: the UART
    // bit-bang masks interrupts and is never run implicitly on the motion
    // loop (only an explicit `mon`/`read`/`stats` request reads it).
    if (!homing::busy()) {
        guard_endstop(tmc2209::takeDiagEvents());
    }

    playback::poll();
    poll_sine();

    uint32_t now = millis();
    /* VM-loss guard: policy is lib/fly_loop (see lib/fly_loop). The loop
     * still owns the live loop for now; this block is inlined until the
     * fly_loop adapter step.
     * With USB still powering the MCU, a 24 V brownout leaves
     * the drivers enabled. Disable them and force a fresh TMC bring-up once
     * the motor supply returns; the axes stay disabled until HOME/ENABLE. */: with USB still powering the MCU, a 24 V brownout leaves
     * the drivers enabled. Disable them and force a fresh TMC bring-up once
     * the motor supply returns; the axes stay disabled until HOME/ENABLE. */
    if (s_tmc_ready == kTmcAll && !homing::busy() && !span_measure::busy() &&
        !playback::active() && !sine_active() && !any_axis_running() &&
        (uint32_t)(now - s_supply_check_ms) >= 1000u) {
        s_supply_check_ms = now;
        const uint8_t lost = tmc2209::supplyLostMask();
        if (lost != 0 && !s_supply_lost) {
            s_supply_lost = true;
            stepper_axes::setEnabled(false);
            s_tmc_ready = 0;
            s_node_state = MC_STATUS_WAIT_DRIVER;
            if (bench_console::logs_enabled()) {
                Serial.print("tmc: motor supply lost (mask=0x");
                Serial.print(lost, HEX);
                Serial.println("); axes disabled");
            }
        } else if (lost == 0 && s_supply_lost) {
            s_supply_lost = false;
            if (bench_console::logs_enabled()) {
                Serial.println("tmc: motor supply present; re-init");
            }
            s_tmc_ready = 0;  /* tmc_idle_retry re-runs begin() */
        }
    }
    // Keep tmc2209::poll() out of the homing search: it only drives the
    // explicit bench monitor, and homing owns the axis.
    if (!homing::busy()) {
        tmc2209::poll(now);
    }
    bench_console::poll();
    // Fresh timestamp: a command in bench_console::poll() may have started a
    // search and set its start time after `now` was captured.
    homing::poll(millis());
    span_measure::poll();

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

    s_node_state = fly_node::derive_node_state(
        span_measure::busy(), homing::busy(), homing::faulted(),
        playback::fault_flags(), s_tmc_ready == kTmcAll, playback::active(),
        s_node_state);

    if (bench_console::take_reinit_request()) {
        /* reinit is the recovery path: it must work even when the homing
         * restore is stuck.  Abandon the state machine, stop and disable the
         * axes, then re-run the TMC bring-up. */
        homing::abort();
        stepper_axes::stopAll();
        stepper_axes::setEnabled(false);
        const uint8_t ready = tmc2209::begin();
        s_tmc_ready = ready;
        if (ready == kTmcAll) {
            s_node_state = MC_STATUS_IDLE;
            status_led::clear_fault();
        } else {
            s_node_state = MC_STATUS_WAIT_DRIVER;
        }
        Serial.print("reinit: TMC ready=0x");
        Serial.print(ready, HEX);
        Serial.println("; axes stay disabled");
    }

    const int board_id = can_node::assigned_board_id();
    if (board_id >= 0) {
        if (fly_node::heartbeat_status(&s_status_beat, board_id, s_node_state,
                                       now)) {
            send_status(board_id);
        }
        if (fly_node::heartbeat_health(&s_health_beat, board_id, now)) {
            send_health(board_id);
        }
        if (fly_node::heartbeat_position(&s_position_beat, board_id, now)) {
            send_position(board_id);
        }
    } else {
        fly_node::heartbeat_reset(&s_status_beat);
        fly_node::heartbeat_reset(&s_health_beat);
        fly_node::heartbeat_reset(&s_position_beat);
    }

    if (!s_boot_done && (int32_t)(now - s_boot_start_ms) >= 500) {
        s_boot_done = true;
    }
    if (s_boot_done) {
        if (board_id < 0) {
            status_led::set(status_led::State::Unidentified);
        } else {
            status_led::set_mc_state(s_node_state);
        }
    }
    status_led::tick(millis());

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
