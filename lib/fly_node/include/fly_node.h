#pragma once

#include <stdint.h>

#include "motion_core.h"

// Fly-node command policy: frame routing, the node-state ladder, and the
// per-axis plans for jog, absolute move and home. Pure integers over the
// decoded frames. No Arduino, no Pico SDK, no FastAccelStepper; the wiring in
// rp2040/src/hw_untested/main.cpp applies the plans to the hardware.

namespace fly_node {

// What a received control/motion frame means to this node.
enum class Incoming : uint8_t {
    Ignore,
    Motion,
    Sync,
    Command,
    Home,
};

struct FrameInput {
    int id;                    // 11-bit CAN identifier
    int board;                 // assigned board id, -1 when unidentified
    bool homing_busy;
    uint8_t node_state;
    bool owns_motion_field;    // can_node position map owns the motion field
};

// Type-level routing and the common accept guards. Command actions still go
// through accept_command_action; the home payload is decoded by the caller.
Incoming classify(const FrameInput& in);

// Per-action field rule for a COMMAND that classify already accepted.
bool accept_command_action(uint8_t action, int field, int board);

// Per-axis facts the movement planners read. The wiring fills them from the
// driver state and the DRUM calibration.
struct AxisFacts {
    bool driver_ready;
    bool homed;
    int32_t steps_per_mm_q16;
    int32_t current_steps;
    int8_t up_sign;
};

struct AxisPlan {
    uint8_t axis;
    int32_t steps;          // signed step delta for this axis
    uint32_t speed_hz;
    uint32_t accel_hz2;
};

constexpr uint16_t kDefaultJogMm = 10;
constexpr uint16_t kDefaultSpeedMmS = 20;
constexpr int32_t kJogAccelStepsS2 = 2000;
constexpr uint32_t kMoveToDurationMs = 2000;

// Jog (UP/DOWN) plan. mask 0 means every axis; distance 0 and speed 0 take the
// defaults above. Axes whose driver is not ready are skipped. Returns the
// number of plans written to `out`.
uint8_t plan_jog(bool up, uint8_t mask, uint16_t distance_mm,
                 uint16_t speed_mm_s, const AxisFacts facts[MC_AXIS_COUNT],
                 AxisPlan out[MC_AXIS_COUNT]);

// Absolute move to target_mm (top = 0). target 0 or above 4000 mm is rejected.
// Axes that are not homed are skipped. Returns the number of plans.
uint8_t plan_move_to(uint8_t mask, uint16_t target_mm,
                     const AxisFacts facts[MC_AXIS_COUNT],
                     AxisPlan out[MC_AXIS_COUNT]);

// Home frame -> search parameters. Span mode asks the caller to reject the
// frame unless exactly one axis is selected.
enum class HomeKind : uint8_t {
    Reject,
    Span,
    Normal,
};

struct HomePlan {
    HomeKind kind;
    uint8_t span_axis;          // Span: the one selected axis
    uint16_t span_turns;        // Span: 0 in the frame means 200
    bool set_max_travel;
    int32_t max_travel_steps;
    bool set_backoff;
    int32_t backoff_steps;
    int8_t up_sign;             // 0 keep the default, else +1 or -1
};

HomePlan plan_home(const mc_home_t& home,
                   const uint16_t microsteps[MC_AXIS_COUNT],
                   const int32_t steps_per_mm_q16[MC_AXIS_COUNT]);

// Node-state ladder, in priority order. `current` is the previous state.
uint8_t derive_node_state(bool span_busy, bool homing_busy, bool homing_faulted,
                          uint32_t playback_faults, bool tmc_ready_all,
                          bool playback_active, uint8_t current);

}  // namespace fly_node
