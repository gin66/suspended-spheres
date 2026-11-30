#pragma once

#include <stdint.h>

namespace status_led_fake {

extern int init_calls;
extern bool pin;
extern int set_calls;
extern uint32_t now_ms;

void reset();

}  // namespace status_led_fake
