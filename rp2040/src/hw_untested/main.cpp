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

uint8_t s_node_state = MC_STATUS_IDLE;
uint8_t s_tmc_ready = 0;
constexpr uint8_t kTmcAll = (1u << board::kDriveCount) - 1u;
uint32_t s_next_tmc_retry_ms = 0;
bool s_boot_done = false;
bool s_bootloader_pending = false;
uint32_t s_boot_start_ms = 0;
uint32_t s_next_status_ms = 0;
int s_status_board_id = -1;
uint32_t s_next_health_ms = 0;
int s_health_board_id = -1;
uint8_t s_health_seq = 0;
uint8_t s_last_status_state = 0xFF;

void send_status(int board_id) {
    mc_status_t st = {};
    st.state = s_node_state;
    st.fault_flags = playback::fault_flags();
    st.buffer_depth = playback::buffer_depth();
    st.last_seq = playback::last_seq();

    uint8_t payload[8];
    if (mc_pack_status(&st, payload) != 0) {
        return;
    }
    int id = mc_id_make(board_id, can_node::kStatus);
    if (id >= 0) {
        can_node::send((uint16_t)id, payload, 8);
    }
}

void send_health(int board_id) {
    mc_health_t h = {};
    float t = analogReadTemp();
    if (t < -128.0f) t = -128.0f;
    if (t > 127.0f) t = 127.0f;
    h.mcu_temp_c = (int8_t)lroundf(t);
    h.valid_mask = MC_HEALTH_VALID_MCU;
    h.otpw_mask = tmc2209::otpwMask();
    h.ot_mask = tmc2209::otMask();
    if (tmc2209::statusValid()) {
        h.valid_mask |= MC_HEALTH_VALID_DRV_STATUS;
    }

    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (tmc2209::diagSticky(i)) {
            h.diag_mask |= (uint8_t)(1u << i);
        }
    }
    h.seq = s_health_seq++;
    h.homed_mask = homing::homedMask();

    uint8_t payload[8];
    if (mc_pack_health(&h, payload) != 0) {
        return;
    }
    int id = mc_id_make(board_id, MC_TYPE_HEALTH);
    if (id >= 0) {
        can_node::send((uint16_t)id, payload, 8);
    }
}

void stop_axes(uint8_t mask) {
    if (mask == 0) {
        mask = MC_AXIS_MASK_ALL;
    }
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (mask & (uint8_t)(1u << i)) {
            stepper_axes::stop(i);
        }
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
        sine::stop();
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

    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        facts[i].driver_ready = tmc2209::ready(i);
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
    if (target_mm == 0 || target_mm > 4000) return;
    playback::stop();
    sine::stop();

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
            playback::on_motion(field, can_node::window((uint16_t)id), seg);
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
            if (!fly_node::accept_command_action(cmd.action, field, board)) {
                return;
            }
            if (cmd.action == MC_CMD_STOP) {
                span_measure::cancel();
                homing::cancel();
                playback::stop();
                sine::stop();
                stop_axes(cmd.axis_mask);
                s_node_state = MC_STATUS_IDLE;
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
            } else if (cmd.action == MC_CMD_ENTER_BOOTLOADER) {
                homing::cancel();
                playback::stop();
                sine::stop();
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
            sine::stop();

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
            if (plan.set_max_travel) {
                cfg.use_span_cap = false;
                cfg.max_travel_steps = plan.max_travel_steps;
            }
            if (plan.set_backoff) {
                cfg.backoff_steps = plan.backoff_steps;
            }
            if (plan.up_sign != 0) {
                cfg.up_sign = plan.up_sign;
            }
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
    (void)mc_get_ticks_per_s();

    // can_node::begin() claims PIO1. Wait for that claim so the stepper
    // engine can only select PIO0.
    while (!can_node::ready()) {
        delay(1);
    }

    stepper_axes::begin();
    playback::begin();

    tmc2209::set_log_sink(tmc_log_line);
    const uint8_t tmc_all = kTmcAll;
    uint8_t tmc_ready = tmc2209::begin();
    // The UART occasionally loses a write-verification frame at power-on.
    // Re-run the (idempotent, write-only) bring-up before declaring a
    // non-fault wait state. An unpowered TMC UART is retried from loop().
    for (uint8_t attempt = 1; attempt <= 3 && tmc_ready != tmc_all; ++attempt) {
        Serial.print("TMC init incomplete (ready=0x");
        Serial.print(tmc_ready, HEX);
        Serial.print("); retry ");
        Serial.println(attempt);
        delay(50);
        tmc_ready = tmc2209::begin();
    }
    s_tmc_ready = tmc_ready;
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
    bench_console::begin();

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
    can_node::tick();

    can_node::Frame frame;
    while (can_node::poll(&frame)) {
        handle_frame(frame);
    }

    if (s_bootloader_pending) {
        if (fly_safety::bootloader_step(fly_hw_bsp())) {
            return;   /* the hardware reset follows in the same poll */
        }
    }

    if (can_node::take_reidentify_request()) {
        /* can_node dropped the RAM ID in the receive path. Leave the
         * outputs enabled so a partly wound ball is held, not dropped. */
        span_measure::cancel();
        homing::cancel();
        playback::stop();
        sine::stop();
        stepper_axes::stopAll();
        s_node_state = MC_STATUS_IDLE;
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
    sine::poll();

    uint32_t now = millis();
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
    if (s_tmc_ready != kTmcAll && !homing::busy() && !span_measure::busy() &&
        !playback::active() && !sine::active() && !any_axis_running() &&
        (int32_t)(now - s_next_tmc_retry_ms) >= 0) {
        s_next_tmc_retry_ms = now + 1000u;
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
        if (board_id != s_status_board_id) {
            s_status_board_id = board_id;
            s_last_status_state = 0xFF;
            // 1 Hz heartbeat, phase-offset so 30 nodes do not burst.
            s_next_status_ms = now + (uint32_t)(board_id * 33) % 1000u;
        }
        if (s_node_state != s_last_status_state ||
            (int32_t)(now - s_next_status_ms) >= 0) {
            send_status(board_id);
            s_last_status_state = s_node_state;
            s_next_status_ms += 1000u;
            if ((int32_t)(now - s_next_status_ms) >= 0) {
                s_next_status_ms = now + 1000u;
            }
        }

        if (board_id != s_health_board_id) {
            s_health_board_id = board_id;
            // Offset 500 ms from the status phase so the two 1 Hz frames do
            // not collide on the bus.
            s_next_health_ms = now + 500u + (uint32_t)board_id * 33u;
        }
        if ((int32_t)(now - s_next_health_ms) >= 0) {
            send_health(board_id);
            s_next_health_ms += 1000u;
            if ((int32_t)(now - s_next_health_ms) >= 0) {
                s_next_health_ms = now + 1000u;
            }
        }
    } else {
        s_status_board_id = -1;
        s_health_board_id = -1;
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

    if (playback::active() || sine::active()) {
        delayMicroseconds(250);
    } else {
        delay(1);
    }
}

void loop1() {
    tight_loop_contents();
}
