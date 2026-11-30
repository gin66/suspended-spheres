#include "status_led_bsp.h"

#include <Arduino.h>

#include "board_pins.h"

// Platform implementation of the status-LED BSP. The pattern engine lives in
// lib/status_led.

namespace status_led_bsp {
namespace {

void op_init_pin() {
    pinMode(board::kStatusLedPin, OUTPUT);
    digitalWrite(board::kStatusLedPin, LOW);
}
void op_set_pin(bool on) {
    digitalWrite(board::kStatusLedPin, on ? HIGH : LOW);
}
uint32_t op_now_ms() { return millis(); }

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {op_init_pin, op_set_pin, op_now_ms};
    return s_ops;
}

}  // namespace status_led_bsp
