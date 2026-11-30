#include "status_led.h"

#include <Arduino.h>

#include "board_pins.h"
#include "status_led_core.h"

// GPIO binding only. The pattern decisions live in lib/status_led_core.

namespace status_led {
namespace {

status_led_core::Machine s_machine;

void apply(bool on) {
    digitalWrite(board::kStatusLedPin, on ? HIGH : LOW);
}

}  // namespace

void init() {
    pinMode(board::kStatusLedPin, OUTPUT);
    digitalWrite(board::kStatusLedPin, LOW);
    status_led_core::init(&s_machine);
    apply(false);
}

void set(State state) {
    apply(status_led_core::set(&s_machine, state, millis()));
}

void clear_fault() {
    status_led_core::clear_fault(&s_machine);
}

void set_mc_state(uint8_t mc_state) {
    apply(status_led_core::set_mc_state(&s_machine, mc_state, millis()));
}

void tick(uint32_t now_ms) {
    apply(status_led_core::tick(&s_machine, now_ms));
}

}  // namespace status_led
