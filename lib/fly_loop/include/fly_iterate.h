#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "fly_loop.h"
#include "fly_node.h"
#include "homing.h"
#include "motion_core.h"

// One iteration of the Fly node program, above the BSP. `main.cpp` supplies a
// `Runtime` of adapter calls (CAN, USB console, log sink, MCU temperature) and
// this function gathers the facts, runs fly_loop::poll, applies the effect
// list in order, runs the frame path already pulled by the adapter, and
// returns the pace the caller must delay. It names no Arduino, Pico SDK,
// FastAccelStepper or Serial.
//
// The state that used to be `main.cpp` file-scope statics is `AppState`,
// owned by the caller. The homing policy is the caller's `homing::Controller`.
// The CAN frame handling itself stays in the adapter until
// doc/todo/hostgate-09; `Runtime::service_can` drains the controller and runs
// it, so the loop body here still owns the order and the effect application.
//
// Pacing: returns 250 µs while playback or sine is active, otherwise 1000 µs.
// The caller delays by that value; sleeping is a hardware concern.

namespace fly_loop {

// One raw CAN frame, handed up by the adapter. The decode is policy and lives
// in this library (doc/todo/hostgate-09).
struct RawFrame {
    uint16_t id = 0;
    uint8_t dlc = 0;
    uint8_t data[8] = {};
};

// The per-axis input a jog/move-to plan needs. The caller fills it (driver
// ready, steps/mm, commanded position); iterate does not read the stepper
// position to invent it. The home sign and the home bit come from the homing
// controller the iteration owns.
struct AxisInput {
    bool driver_ready = false;
    int32_t steps_per_mm_q16 = 0;
    int32_t current_steps = 0;
};

struct Runtime {
    void* ctx = nullptr;

    // Tick the CAN controller, then hand one decoded-at-the-boundary raw frame
    // per call until false. Called first, as the loop always did.
    void (*service_can)(void* ctx);
    bool (*next_frame)(void* ctx, RawFrame* out);
    int (*board_id)(void* ctx);
    bool (*send_can)(void* ctx, int id, const uint8_t* data, uint8_t dlc);
    const mc_geometry_t* (*geometry)(void* ctx);
    bool (*take_reidentify)(void* ctx);
    bool (*owns_motion_field)(void* ctx, int field);
    void (*axis_input)(void* ctx, uint8_t axis, AxisInput* out);

    // USB bench console: drain a line and take the re-init request it may set.
    void (*poll_console)(void* ctx);
    bool (*take_reinit)(void* ctx);

    // Driver facts and actions. These are the TMC2209 module's boundary: main
    // fills them with tmc2209::, the host test fills deterministic fakes.
    uint8_t (*take_diag_events)(void* ctx);
    uint8_t (*supply_lost_mask)(void* ctx);
    void (*tmc_poll)(void* ctx, uint32_t now_ms);
    uint8_t (*tmc_begin)(void* ctx);

    // Health facts.
    int (*mcu_temp_c)(void* ctx);

    // One line to the log sink (no formatting required of the sink).
    void (*log_line)(void* ctx, const char* text);

    // Periodic CAN counter line. Returns true when the period should advance
    // (logs enabled); false leaves the due slot for when logging is on.
    bool (*console_stats)(void* ctx);

    // Held-DIAG thermal emergency. `diag_level_mask` is the live per-axis
    // DIAG pin level, not the consumed edge (a held level has no new edge).
    // `thermal_sample` reads DRV_STATUS for the masked axes, writes the
    // OT/OTPW masks and the non-thermal driver fault bits (shorts that
    // disable the power stage), and returns the axes whose read succeeded
    // this call. Both may be null on the host.
    uint8_t (*diag_level_mask)(void* ctx) = nullptr;
    uint8_t (*thermal_sample)(void* ctx, uint8_t mask, uint8_t* ot_mask,
                              uint8_t* otpw_mask, uint8_t* fault_mask) =
        nullptr;

    // One cheap DRV_STATUS read for the round-robin health/supply poll.
    void (*tmc_status_poll)(void* ctx, uint8_t axis) = nullptr;

    // Told the thermal latch state so the bench console can refuse motion
    // commands that would otherwise re-energise the board. May be null.
    void (*set_motion_lock)(void* ctx, bool locked) = nullptr;
};

// The node state `main.cpp` used to keep as file-scope statics.
struct AppState {
    uint8_t node_state = MC_STATUS_IDLE;
    uint8_t tmc_ready = 0;
    fly_node::TmcRetry tmc_retry;
    State loop_state;
    bool boot_done = false;
    bool bootloader_pending = false;
    uint32_t boot_start_ms = 0;
    fly_node::Heartbeat status_beat;
    fly_node::Heartbeat health_beat;
    fly_node::Heartbeat position_beat;
    uint8_t health_seq = 0;
    uint32_t next_report_ms = 0;
};

uint32_t iterate(const fly_bsp::Ops& bsp, const Runtime& rt,
                 homing::Controller& homing_ctrl, AppState& state);

// The caller-owned trace storage of the one homing controller.
constexpr uint32_t kHomingLogSize = homing::kSgLogSize;

// The hardware adapters the homing policy needs. `main.cpp` fills them; the
// trace storage and the controller live outside the adapter.
struct HomingHooks {
    void (*log_line)(const char* text, void* ctx) = nullptr;
    void* log_ctx = nullptr;
    bool (*log_room)(void* ctx) = nullptr;
    bool (*driver_config)(void* ctx, uint8_t axis,
                          homing_core::RestoreState* out) = nullptr;
    int32_t (*steps_per_mm_q16)(void* ctx, uint8_t axis) = nullptr;
};

// Reset the controller and bind the hooks and the library-owned trace. setup()
// calls this once; the host test calls homing::init directly.
void init_homing(homing::Controller& c, const HomingHooks& hooks);

}  // namespace fly_loop
