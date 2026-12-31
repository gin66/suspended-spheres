#pragma once

#include <stdint.h>

#include "homing_core.h"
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

// Per-action rule for a COMMAND that classify already accepted. Motion
// actions (UP/DOWN/MOVE_TO) are refused while another owner holds the axis:
// homing/span busy, or the node is faulted/waiting for its drivers. STOP is
// always allowed, and ENTER_BOOTLOADER is allowed from a fault so the node can
// still be recovered.
bool accept_command_action(uint8_t action, int field, int board,
                           bool homing_busy = false,
                           uint8_t node_state = MC_STATUS_IDLE);

// Per-axis facts the movement planners read. The wiring fills them from the
// driver state and the DRUM calibration.
struct AxisFacts {
    bool driver_ready;
    bool homed;
    int32_t steps_per_mm_q16;
    int32_t current_steps;  // raw stepper position, rebased at the top stop
    int32_t span_steps = 0; // the stored ONE-WAY range in steps: the
                            // double-home measurement the node holds (the
                            // stored round trip halved), or the range the
                            // panel persisted and pushed as geometry.
                            // 0 = no range: multi-motor runs are refused and
                            // a single-motor manual command runs unbounded.
};

struct AxisPlan {
    uint8_t axis;
    int32_t steps;          // signed step delta for this axis
    uint32_t speed_hz;
    uint32_t accel_hz2;
};

// Homed jogs stop this far short of an endstop (0.5 cm).
constexpr uint16_t kJogSafetyMarginMm = 5;

constexpr uint16_t kDefaultJogMm = 10;
constexpr uint16_t kDefaultSpeedMmS = 20;
constexpr int32_t kJogAccelStepsS2 = 2000;
constexpr uint32_t kMoveToDurationMs = 2000;

/* Panel-supplied jog/move defaults (PARAM/JOG).  The constants above are
 * the explicit fallback until a frame arrives. */
struct PanelMotionConfig {
    uint16_t jog_margin_mm = kJogSafetyMarginMm;
    uint16_t jog_distance_mm = kDefaultJogMm;
    uint16_t jog_speed_mm_s = kDefaultSpeedMmS;
    uint16_t move_to_duration_ms = kMoveToDurationMs;
};
void set_panel_motion_config(const PanelMotionConfig& cfg);
const PanelMotionConfig& panel_motion_config(void);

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
};

HomePlan plan_home(const mc_home_t& home,
                   const uint16_t microsteps[MC_AXIS_COUNT],
                   const int32_t steps_per_mm_q16[MC_AXIS_COUNT]);

// Apply the HOME frame's optional overrides to the search configuration. The
// plan's span/reject kind is handled by the caller; only max-travel and
// backoff are applied here.
void apply_home_plan(const HomePlan& plan, homing_core::Config* config);

// TMC bring-up retry policy. Boot: up to kTmcBootRetries immediate retries,
// kTmcBootRetryMs apart. Idle: at most one attempt per kTmcIdleRetryMs.
constexpr uint8_t kTmcBootRetries = 3;
constexpr uint32_t kTmcBootRetryMs = 50;
constexpr uint32_t kTmcIdleRetryMs = 1000;

// CAN bring-up wait before the node declares FAULT. The adapter performs the
// wait; this constant and the decision are policy.
constexpr uint32_t kCanBootWaitMs = 2000;

// All four drivers answered bring-up.
constexpr uint8_t kTmcAllAxes = (uint8_t)((1u << MC_AXES_PER_NODE) - 1u);

// True when the boot retry loop should run another attempt. `attempt` is the
// 1-based retry number that just failed, so attempt == kTmcBootRetries is the
// last allowed retry.
bool tmc_boot_retry(uint8_t attempt, uint8_t ready);

// Wrap-safe CAN boot timeout: elapsed >= kCanBootWaitMs.
bool can_boot_timed_out(uint32_t start_ms, uint32_t now_ms);

// Node state after CAN bring-up and after TMC bring-up. IDLE on success;
// FAULT when CAN never became ready; WAIT_DRIVER when any driver is missing.
uint8_t boot_can_state(bool can_ready);
uint8_t boot_tmc_state(uint8_t tmc_ready);

// Round a measured MCU temperature to the int8 range the health frame carries.
int8_t round_temp_c(float celsius);

struct TmcRetry {
    uint32_t next_ms = 0;
};

// True when the idle retry slot has elapsed. `idle` is the full "nothing is
// moving" condition; the schedule advances only when this returns true.
bool tmc_idle_retry_due(TmcRetry* retry, uint32_t now_ms, bool idle);

// Node-state ladder, in priority order. `current` is the previous state.
uint8_t derive_node_state(bool span_busy, bool homing_busy, bool homing_faulted,
                          uint32_t playback_faults, bool tmc_ready_all,
                          bool playback_active, uint8_t current);

// Periodic telemetry assembly. The wiring reads the hardware facts and sends;
// the field selection and masking are here so they can be tested.
struct StatusFacts {
    uint8_t state;
    uint8_t fault_flags;
    uint8_t buffer_depth;
    uint8_t last_seq;
};

struct HealthFacts {
    int8_t mcu_temp_c;
    uint8_t otpw_mask;          // per-driver over-temperature pre-warning
    uint8_t ot_mask;            // per-driver over-temperature shutdown
    bool driver_status_valid;   // every driver answered its status read
    uint8_t diag_mask;          // latched DIAG per axis
    uint8_t diag_suspect_mask;  // DIAG held high, registers clean (todo/15)
    uint8_t homed_mask;         // valid home reference per axis
    uint8_t seq;
};

// Fill a status/health frame body. following_error and the NTC temperatures
// are set to 0; the panel does not use them yet. Returns 0, or -1 on a null
// output.
int build_status(const StatusFacts& facts, mc_status_t* out);
int build_health(const HealthFacts& facts, mc_health_t* out);

// 1 Hz periodic telemetry cadence. Each board is phase-offset so 30 nodes do
// not burst on the bus. The wiring calls these with millis() and sends when
// true. There is one instance per frame kind (status, health).
constexpr uint32_t kTelemetryPeriodMs = 1000;
constexpr uint32_t kBoardPhaseMs = 33;      // spread 30 boards over ~1 s
constexpr uint32_t kHealthPhaseMs = 500;    // halfway between status frames
constexpr uint32_t kPositionPhaseMs = 250;  // position frame, quarter period

struct Heartbeat {
    int board_id = -1;
    uint32_t next_ms = 0;
    uint8_t last_state = 0xFF;
};

void heartbeat_reset(Heartbeat* beat);

// True when a status frame is due: on assignment, on every node-state change,
// and once per period. Advances the schedule when it returns true.
bool heartbeat_status(Heartbeat* beat, int board_id, uint8_t state,
                      uint32_t now_ms);

// True once per period, half a period after the status phase, or on the first
// poll after assignment. Advances the schedule when it returns true.
bool heartbeat_health(Heartbeat* beat, int board_id, uint32_t now_ms);

// True once per period, a quarter period after the status phase, for the
// position frame. Advances the schedule when it returns true.
bool heartbeat_position(Heartbeat* beat, int board_id, uint32_t now_ms);

// Ordered side effects of a STOP / REIDENTIFY. Polarity-free: the wiring
// performs the actions in array order and then sets the node state. The mask
// is resolved (0 means every axis).
enum class StopAction : uint8_t {
    CancelSpan,
    CancelHoming,
    StopPlayback,
    StopSine,
    StopAxes,
};

struct StopPlan {
    StopAction actions[5];
    uint8_t count;
    uint8_t axis_mask;
    uint8_t node_state;
};

StopPlan plan_stop(uint8_t axis_mask);

}  // namespace fly_node
