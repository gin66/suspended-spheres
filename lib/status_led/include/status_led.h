#pragma once

#include <stdint.h>

// Status-LED module (doc/motion_streaming_whitepaper.md §5.8.1).
//
// The module owns the pattern table and the segment state; it drives one GPIO
// through `status_led_bsp`. No Arduino, no GPIO call, no clock read here.

namespace status_led {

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

void init();
void set(State state);
void set_mc_state(uint8_t mc_state);
void clear_fault();
void tick(uint32_t now_ms);

}  // namespace status_led
