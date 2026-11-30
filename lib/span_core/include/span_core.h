#pragma once

#include <stdint.h>

// Endstop-to-endstop span measurement sequencer (bench `span` / the panel's
// double-home). Pure state machine: it drives homing and the stepper through
// Ops callbacks; no Arduino, no Pico SDK, no FastAccelStepper.
//
// One measurement is: home one way (HomeA), home the other way (HomeB), read
// the second accept as the excursion, store the span, then move half the
// excursion down to the bottom (MoveBottom).

namespace span_core {

enum class State : uint8_t {
    Idle,
    HomeA,
    HomeB,
    MoveBottom,
};

struct HomingDefaults {
    int32_t backoff_steps;
    int32_t pre_down_steps;
    uint32_t speed_hz;
    uint32_t accel_hz2;
};

struct Ops {
    void* ctx;

    uint32_t (*now_ms)(void* ctx);
    uint16_t (*microsteps)(void* ctx, uint8_t axis);
    bool (*driver_ready)(void* ctx, uint8_t axis);
    bool (*stepper_axis_valid)(void* ctx, uint8_t axis);
    bool (*stepper_running)(void* ctx, uint8_t axis);
    void (*stepper_stop)(void* ctx, uint8_t axis);
    bool (*stepper_move)(void* ctx, uint8_t axis, int32_t steps);
    void (*stepper_set_speed)(void* ctx, uint8_t axis, uint32_t hz);
    void (*stepper_set_accel)(void* ctx, uint8_t axis, uint32_t hz2);

    bool (*homing_faulted)(void* ctx);
    bool (*homing_busy)(void* ctx);
    void (*homing_cancel)(void* ctx);
    // Start one home on `axis` with `max_travel_steps` as the search cap.
    bool (*homing_start)(void* ctx, uint8_t axis, int8_t up_sign,
                         int32_t max_travel_steps);
    int32_t (*homing_last_accept_position)(void* ctx);
    HomingDefaults (*homing_defaults)(void* ctx, uint8_t axis);
    bool (*homing_set_span_turns)(void* ctx, uint8_t axis, uint16_t turns);

    // Report the final status (0 = ok, 1 = failed, 2 = cancelled).
    void (*send_report)(void* ctx, uint8_t axis, uint8_t status,
                        uint16_t turns_x100, int32_t accept_steps);
};

struct Machine {
    State state = State::Idle;
    uint8_t axis = 0xFF;
    uint16_t max_turns = 0;
    int8_t up_a = -1;
    int8_t up_b = 1;
    uint32_t started_ms = 0;
    uint32_t timeout_ms = 0;
    uint32_t turns_x100 = 0;
    int32_t accept_steps = 0;
};

// Start one measurement. Returns false when rejected (not idle, bad axis or
// turns, homing busy, driver not ready, axis running, or backoff <= pre-down).
bool start(Machine* m, const Ops& ops, uint8_t axis, uint16_t max_turns);

// Advance one poll. Call from the main loop even while homing is busy.
void poll(Machine* m, const Ops& ops);

void cancel(Machine* m, const Ops& ops);

bool busy(const Machine& m);

}  // namespace span_core
