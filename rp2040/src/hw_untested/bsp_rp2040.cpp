#include <Arduino.h>
#include <hardware/gpio.h>

#include "board_pins.h"
#include "bsp.h"
#include "bsp_rp2040.h"

// RP2040 implementation of the shared BSP. The timing primitives live in
// bsp_rp2040.h so the rest of hw_untested uses the same code. Everything here
// is the GPIO/systick/IRQ side; the wire engine in lib/tmc_wire is shared.

namespace {

uint16_t rp_now16(void*) {
    return cycles_now16();
}

bool rp_wait16(void*, uint16_t target) {
    if ((int16_t)(cycles_now16() - target) < 0) {
        wait_until_cycles16(target);
        return true;
    }
    return false;
}

void rp_drive(void*, uint8_t pin, bool out, bool level) {
    gpio_put(pin, level ? 1 : 0);
    gpio_set_dir(pin, out ? GPIO_OUT : GPIO_IN);
}

bool rp_read(void*, uint8_t pin) {
    return gpio_get(pin) != 0;
}

uint32_t rp_irq_save(void*) {
    return save_and_disable_interrupts();
}

void rp_irq_restore(void*, uint32_t state) {
    restore_interrupts(state);
}

int8_t s_diag_watch = -1;
bool s_diag_trip = false;

void rp_diag_watch(void*, int8_t axis) {
    s_diag_watch = axis;
    if (axis >= 0) s_diag_trip = false;
}

bool rp_diag(void*, uint8_t) {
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

bool rp_diag_trip_taken(void*) {
    const bool tripped = s_diag_trip;
    s_diag_trip = false;
    return tripped;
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
    };
    return ops;
}
