#include <Arduino.h>
#include <hardware/gpio.h>

#include "board_pins.h"
#include "bsp.h"
#include "bsp_rp2040.h"
#include "tmc2209.h"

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

bool rp_diag(void*, uint8_t) {
    return tmc2209::diagTripPoll();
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
        board::kTmcUartPin,
    };
    return ops;
}
