#pragma once

#include <stdint.h>

// Status-LED pattern engine (doc/motion_streaming_whitepaper.md §5.8.1).
//
// Pure state machine: the firmware drives one GPIO with the returned level.
// No Arduino, no GPIO call, no clock read; the caller supplies `now_ms`.
// Patterns are segment lists; a non-repeating pattern stops on its last
// segment, a repeating one wraps to segment 0.

namespace status_led_core {

enum class State : uint8_t {
    Boot,
    Unidentified,
    Idle,
    Primed,
    Homing,
    Playing,
    Holding,
    Fault,
    Waiting,   // TMC UART/driver power not ready; retrying
};

struct Machine {
    State state = State::Boot;
    bool fault_latched = false;
    bool started = false;
    bool level = false;
    uint8_t index = 0;
    uint32_t segment_start_ms = 0;
};

// Clear the fault latch and stop advancing. `state` is left as it was.
void init(Machine* m);

// Select a pattern. A latched fault ignores every state but Fault. Returns the
// LED level to apply (unchanged when the request is ignored).
bool set(Machine* m, State state, uint32_t now_ms);

void clear_fault(Machine* m);

// Map an MC_STATUS_* value to a pattern and select it.
bool set_mc_state(Machine* m, uint8_t mc_state, uint32_t now_ms);

// Advance the pattern to `now_ms` and return the LED level to apply.
bool tick(Machine* m, uint32_t now_ms);

}  // namespace status_led_core
