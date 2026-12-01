#include <Arduino.h>
#include <hardware/clocks.h>
#include <hardware/gpio.h>

#include "board_pins.h"
#include "bsp.h"
#include "bsp_rp2040.h"

// RP2040 implementation of the shared BSP. The timing primitives live in
// bsp_rp2040.h so the rest of hw_untested uses the same code. Everything here
// is the GPIO/systick/IRQ side; the wire engine in lib/tmc_wire is shared.

namespace {

// The wire engine calls these from its RAM bit-bang loop through bsp::Ops
// function pointers. The callee must also be in RAM: if it stays in XIP flash,
// core1 (can2040) and core0 flash fetches stall the per-bit wait and the reply
// is sampled off-centre. BSP_RAM keeps the inlined spin loop in SRAM.
uint16_t BSP_RAM(rp_now16)(void*) {
    return cycles_now16();
}

bool BSP_RAM(rp_wait16)(void*, uint16_t target) {
    if ((int16_t)(cycles_now16() - target) < 0) {
        wait_until_cycles16(target);
        return true;
    }
    return false;
}

void BSP_RAM(rp_drive)(void*, uint8_t pin, bool out, bool level) {
    gpio_put(pin, level ? 1 : 0);
    gpio_set_dir(pin, out ? GPIO_OUT : GPIO_IN);
}

bool BSP_RAM(rp_read)(void*, uint8_t pin) {
    return gpio_get(pin) != 0;
}

uint32_t BSP_RAM(rp_irq_save)(void*) {
    return save_and_disable_interrupts();
}

void BSP_RAM(rp_irq_restore)(void*, uint32_t state) {
    restore_interrupts(state);
}

int8_t s_diag_watch = -1;
bool s_diag_trip = false;

void BSP_RAM(rp_diag_watch)(void*, int8_t axis) {
    s_diag_watch = axis;
    if (axis >= 0) s_diag_trip = false;
}

bool BSP_RAM(rp_diag)(void*, uint8_t) {
    if (s_diag_watch < 0 || s_diag_watch >= (int8_t)board::kDriveCount) {
        return false;
    }
    const uint gpio = board::kDrives[s_diag_watch].diag;
    const uint32_t events = gpio_get_irq_event_mask(gpio);
    if ((events & GPIO_IRQ_EDGE_RISE) == 0) {
        return false;
    }
    gpio_acknowledge_irq(gpio, events);
    s_diag_trip = true;
    return true;
}

bool BSP_RAM(rp_diag_trip_taken)(void*) {
    const bool tripped = s_diag_trip;
    s_diag_trip = false;
    return tripped;
}

void rp_gpio_init(void*, uint8_t pin) { gpio_init(pin); }
void rp_gpio_set_sio(void*, uint8_t pin) {
    gpio_set_function(pin, GPIO_FUNC_SIO);
}
void rp_gpio_set_input_enabled(void*, uint8_t pin, bool en) {
    gpio_set_input_enabled(pin, en);
}
void rp_gpio_pull_up(void*, uint8_t pin) { gpio_pull_up(pin); }
void rp_gpio_pull_none(void*, uint8_t pin) { gpio_set_pulls(pin, false, false); }
bool rp_gpio_is_pulled_up(void*, uint8_t pin) { return gpio_is_pulled_up(pin); }
bool rp_gpio_is_pulled_down(void*, uint8_t pin) {
    return gpio_is_pulled_down(pin);
}
bool rp_gpio_dir_out(void*, uint8_t pin) {
    return gpio_get_dir(pin) == GPIO_OUT;
}
int rp_gpio_function(void*, uint8_t pin) {
    return (int)gpio_get_function(pin);
}
uint32_t rp_gpio_irq_events(void*, uint8_t pin) {
    return gpio_get_irq_event_mask(pin);
}
void rp_gpio_irq_ack(void*, uint8_t pin, uint32_t events) {
    gpio_acknowledge_irq(pin, events);
}
void rp_gpio_irq_enable_rise(void*, uint8_t pin, bool enable) {
    gpio_set_irq_enabled(pin, GPIO_IRQ_EDGE_RISE, enable);
}
uint32_t rp_clock_hz(void*) { return clock_get_hz(clk_sys); }
uint16_t BSP_RAM(rp_us_now16)(void*) { return us_raw16(); }
uint32_t rp_us_now32(void*) { return time_us_32(); }
uint32_t rp_now_ms(void*) { return millis(); }
uint8_t BSP_RAM(rp_diag_pin)(void*, uint8_t axis) {
    return axis < board::kDriveCount ? board::kDrives[axis].diag : 0xFF;
}
uint8_t rp_uart_address(void*, uint8_t axis) {
    return axis < board::kDriveCount ? board::kDrives[axis].uart_address : 0;
}

}  // namespace

const bsp::Ops& bsp::ops() {
    static const bsp::Ops ops = {
        nullptr,
        rp_now16,
        rp_wait16,
        rp_drive,
        rp_read,
        rp_irq_save,
        rp_irq_restore,
        rp_diag,
        rp_diag_watch,
        rp_diag_trip_taken,
        board::kTmcUartPin,
        rp_gpio_init,
        rp_gpio_set_sio,
        rp_gpio_set_input_enabled,
        rp_gpio_pull_up,
        rp_gpio_pull_none,
        rp_gpio_is_pulled_up,
        rp_gpio_is_pulled_down,
        rp_gpio_dir_out,
        rp_gpio_function,
        rp_gpio_irq_events,
        rp_gpio_irq_ack,
        rp_gpio_irq_enable_rise,
        rp_clock_hz,
        rp_us_now16,
        rp_us_now32,
        rp_now_ms,
        rp_diag_pin,
        rp_uart_address,
    };
    return ops;
}
