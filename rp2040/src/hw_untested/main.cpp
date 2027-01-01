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
#include "fly_precaution.h"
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

// The one homing policy instance of the node. Every consumer below the policy
// commands this same machine; nothing keeps a second state.
homing::Controller homing_ctrl;

namespace {

void tmc_log_line(const char* text) { fly_log("%s", text); }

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
    homing_core::fill_restore_state(cfg.run_ma, cfg.hold_ma, cfg.sgthrs,
                                    cfg.tcoolthrs, out);
    return out->saved;
}

int32_t homing_steps_per_mm(void*, uint8_t axis) {
    return mc_steps_per_mm_or_default_q16(mc_axis_steps_per_mm_q16(axis));
}

/* The loop policy state. It used to be file-scope statics in this file; the
 * iteration that owns it is lib/fly_loop `iterate` (doc/todo/hostgate-07). */
fly_loop::AppState s_app;

/* The non-lib adapters of one iteration. Everything else the loop touches is
 * a lib module or the passed fly_bsp::Ops. */
void rt_service_can(void*) {
    if (can_node::ready()) can_node::tick();
}

bool rt_next_frame(void*, fly_loop::RawFrame* out) {
    can_node::Frame frame;
    if (out == nullptr || !can_node::poll(&frame)) return false;
    out->id = (uint16_t)frame.id;
    out->dlc = frame.dlc;
    for (uint8_t i = 0; i < sizeof(out->data); ++i) {
        out->data[i] = frame.data[i];
    }
    return true;
}

bool rt_take_reidentify(void*) { return can_core::take_reidentify_request(can_node::state()); }

bool rt_owns_motion_field(void*, int field) {
    return can_core::owns_motion_field(can_node::state(), field);
}

void rt_axis_input(void*, uint8_t axis, fly_loop::AxisInput* out) {
    out->driver_ready = tmc2209::ready(axis);
    out->steps_per_mm_q16 = mc_axis_steps_per_mm_q16(axis);
    out->current_steps = stepper_axes::currentPosition(axis);
}

int rt_board_id(void*) { return can_core::assigned_board_id(can_node::state()); }

bool rt_send_can(void*, int id, const uint8_t* data, uint8_t dlc) {
    if (id < 0) return false;
    can_node::send((uint16_t)id, data, dlc);
    return true;
}

const mc_geometry_t* rt_geometry(void*) { return &can_core::geometry(can_node::state()); }

void rt_poll_console(void*) { bench_console::poll(); }

bool rt_take_reinit(void*) { return bench_console::take_reinit_request(); }

uint8_t rt_take_diag_events(void*) { return tmc2209::takeDiagEvents(); }

uint8_t rt_diag_level(void*) {
    const fly_bsp::Ops& o = fly_hw_bsp();
    uint8_t mask = 0;
    if (o.diag_level == nullptr) return 0;
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        if (o.diag_level(o.ctx, i)) mask |= (uint8_t)(1u << i);
    }
    return mask;
}

// Called once when the held-DIAG policy asks for a classification sample.
// DRV_STATUS only (~650 us per axis); an axis whose read failed this time is
// not trusted, so its diagnosis is retried rather than read from stale data.
// `fault_mask` carries the non-thermal power-stage short bits (todo/15): a
// held DIAG with clean registers is a wiring/jumper fault, not a driver one.
uint8_t rt_thermal_sample(void*, uint8_t mask, uint8_t* ot_mask,
                          uint8_t* otpw_mask, uint8_t* fault_mask) {
    uint8_t fresh = 0;
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        const uint8_t bit = (uint8_t)(1u << i);
        if ((mask & bit) != 0 && tmc2209::refreshDrvStatus(i)) {
            fresh |= bit;
        }
    }
    *ot_mask = tmc2209::otMask();
    *otpw_mask = tmc2209::otpwMask();
    *fault_mask = tmc2209::driverFaultMask();
    return fresh;
}

void rt_tmc_status_poll(void*, uint8_t axis) {
    tmc2209::refreshDrvStatus(axis);
}

void rt_set_motion_lock(void*, bool locked) {
    bench_console::set_motion_locked(locked);
}

uint8_t rt_supply_lost(void*) { return tmc2209::supplyLostMask(); }

void rt_tmc_poll(void*, uint32_t now_ms) { tmc2209::poll(now_ms); }

// The DIAG path report runs once per boot, right after the first bring-up
// that leaves every driver ready (todo/15). It is a descriptive snapshot
// (IOIN, live level, sticky per axis); the mask lists axes whose IOIN could
// not be read. The bench can re-run it on demand with `diag path`. The
// jumper case is reported continuously by the held-DIAG suspect
// classification, not by this boot snapshot.
bool s_diag_path_reported = false;

uint8_t rt_tmc_begin(void*) {
    const uint8_t ready = tmc2209::begin();
    if (ready == (uint8_t)((1u << tmc2209::kDriverCount) - 1u) &&
        !s_diag_path_reported) {
        s_diag_path_reported = true;
        uint8_t mask = 0;
        for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
            if (!tmc2209::diagPathReport(i)) mask |= (uint8_t)(1u << i);
        }
        fly_log("diag: path report, IOIN comm-fault mask=0x%02X\n",
                (unsigned)mask);
    }
    return ready;
}

int rt_mcu_temp(void*) {
    return fly_node::round_temp_c(analogReadTemp());
}

void rt_log_line(void*, const char* text) { fly_log("%s", text); }

bool rt_console_stats(void*) {
    // quiet mutes only this periodic CAN-statistics flood; command-initiated
    // output keeps printing (see bench_core::can_stats_visible).
    if (!bench_console::logs_enabled() || bench_console::quiet()) return false;
    can_node::Stats s = can_node::stats();
    fly_log("can rx=%u tx=%u err=%u drop=%u\n", (unsigned)s.rx, (unsigned)s.tx,
            (unsigned)s.error, (unsigned)s.dropped);
    return true;
}

const fly_loop::Runtime s_runtime = {
    nullptr,          rt_service_can,      rt_next_frame,
    rt_board_id,      rt_send_can,         rt_geometry,
    rt_take_reidentify, rt_owns_motion_field, rt_axis_input,
    rt_poll_console,  rt_take_reinit,      rt_take_diag_events,
    rt_supply_lost,   rt_tmc_poll,         rt_tmc_begin,
    rt_mcu_temp,      rt_log_line,         rt_console_stats,
    rt_diag_level,    rt_thermal_sample,  rt_tmc_status_poll,
    rt_set_motion_lock,
};

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(100);
    fly_log("Fly boot: serial\n");
    fly_loop::HomingHooks homing_hooks;
    homing_hooks.log_line = homing_log_line;
    homing_hooks.log_ctx = nullptr;
    homing_hooks.log_room = homing_log_room;
    homing_hooks.driver_config = homing_driver_config;
    homing_hooks.steps_per_mm_q16 = homing_steps_per_mm;
    fly_loop::init_homing(homing_ctrl, homing_hooks);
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
    const uint32_t boot_start = millis();
    while (!can_node::ready() &&
           !fly_node::can_boot_timed_out(boot_start, millis())) {
        delay(1);
    }
    s_app.node_state = fly_node::boot_can_state(can_node::ready());
    if (!can_node::ready()) {
        fly_log("Fly boot: CAN not ready after %u ms\n",
                (unsigned)fly_node::kCanBootWaitMs);
    } else {
        fly_log("Fly boot: CAN ready\n");
    }

    stepper_axes::begin();
    fly_log("Fly boot: stepper\n");
    playback::begin();

    tmc2209::set_log_sink(tmc_log_line);
    uint8_t tmc_ready = tmc2209::begin();
    // The UART occasionally loses a write-verification frame at power-on.
    // Re-run the (idempotent, write-only) bring-up before declaring a
    // non-fault wait state. An unpowered TMC UART is retried from loop().
    for (uint8_t attempt = 1; fly_node::tmc_boot_retry(attempt, tmc_ready);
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
    if (tmc_ready != fly_node::kTmcAllAxes) {
        s_app.node_state = fly_node::boot_tmc_state(tmc_ready);
    }

    status_led::init();
    status_led::set(status_led::State::Boot);
    s_app.boot_start_ms = millis();

#ifdef SS_BENCH_OUTPUTS_OFF
    fly_log("Fly-Micro4: CAN core=1, stepper axes on PIO0=%u, TMC ready=0x%02X; "
            "outputs held off\n",
            (unsigned)axes_configured, (unsigned)tmc_ready);
#else
    fly_log("Fly-Micro4: CAN core=1, stepper axes on PIO0=%u, TMC ready=0x%02X; "
            "axes stay disabled until enable <axis> 1\n",
            (unsigned)axes_configured, (unsigned)tmc_ready);
#endif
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
