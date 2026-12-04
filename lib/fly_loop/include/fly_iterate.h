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

struct Runtime {
    void* ctx = nullptr;

    // Tick the CAN controller, drain and handle every pending frame, and take
    // a re-identify request. Called first, as the loop always did.
    void (*service_can)(void* ctx);
    int (*board_id)(void* ctx);
    bool (*send_can)(void* ctx, int id, const uint8_t* data, uint8_t dlc);
    const mc_geometry_t* (*geometry)(void* ctx);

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

}  // namespace fly_loop
