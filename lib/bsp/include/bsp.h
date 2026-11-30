#pragma once

#include <stdint.h>

// The single board-support interface shared by the RP2040 firmware and the
// PC host tests. One header, two implementations:
//   rp2040/src/hw_untested/bsp_rp2040.cpp   GPIO/systick/IRQ/DIAG
//   tests/bsp_pc.cpp                        virtual time + simulated line
//
// Timing is the only primitive the wire engine uses to wait: `wait_until16`
// on the RP2040 spins to a 16-bit cycle deadline; on the PC it advances the
// virtual clock to that deadline and runs the line/DIAG events in between.
// CAN and FastAccelStepper operations join this struct as they move onto the
// BSP.

#if defined(ARDUINO_ARCH_RP2040)
#include <pico.h>
#define BSP_RAM(name) __not_in_flash_func(name)
#else
#define BSP_RAM(name) name
#endif

namespace bsp {

struct Ops {
    void* ctx;

    // 16-bit up-count on clk_sys (SysTick low half, inverted), wrapping every
    // 65,536 cycles (~0.52 ms at 125 MHz).
    uint16_t (*cycles_now16)(void* ctx);
    // Advance to the deadline. Returns false when it was already passed.
    bool (*wait_until16)(void* ctx, uint16_t target);

    // Level/direction of one pin. out=false releases it to input.
    void (*gpio_drive)(void* ctx, uint8_t pin, bool out, bool level);
    bool (*gpio_read)(void* ctx, uint8_t pin);

    uint32_t (*irq_save)(void* ctx);
    void (*irq_restore)(void* ctx, uint32_t state);

    // One DIAG rising-edge latch poll for the armed axis; false when no edge.
    bool (*diag_tripped)(void* ctx, uint8_t axis);
    // Arm the axis the wire engine watches (-1 disarms).
    void (*diag_watch)(void* ctx, int8_t axis);
    // Read/clear the abort flag set by diag_tripped.
    bool (*diag_trip_taken)(void* ctx);

    uint8_t tmc_uart_pin;    // GPIO9 on the Fly-Micro4

    // Pin configuration and readback (mode only, no policy).
    void (*gpio_init)(void* ctx, uint8_t pin);
    void (*gpio_set_sio)(void* ctx, uint8_t pin);
    void (*gpio_set_input_enabled)(void* ctx, uint8_t pin, bool enabled);
    void (*gpio_pull_up)(void* ctx, uint8_t pin);
    void (*gpio_pull_none)(void* ctx, uint8_t pin);
    bool (*gpio_is_pulled_up)(void* ctx, uint8_t pin);
    bool (*gpio_is_pulled_down)(void* ctx, uint8_t pin);
    bool (*gpio_dir_out)(void* ctx, uint8_t pin);
    int (*gpio_function)(void* ctx, uint8_t pin);
    uint32_t (*gpio_irq_events)(void* ctx, uint8_t pin);
    void (*gpio_irq_ack)(void* ctx, uint8_t pin, uint32_t events);
    void (*gpio_irq_enable_rise)(void* ctx, uint8_t pin, bool enable);

    // Clock and the 1 MHz microsecond counter.
    uint32_t (*clock_hz)(void* ctx);
    uint16_t (*us_now16)(void* ctx);
    uint32_t (*us_now32)(void* ctx);
    uint32_t (*now_ms)(void* ctx);

    // Board map used by the TMC driver.
    uint8_t (*diag_pin)(void* ctx, uint8_t axis);
    uint8_t (*uart_address)(void* ctx, uint8_t axis);

    // CAN and stepper ops are added here when they move onto the BSP.
};

// The platform's one instance. Implemented in bsp_rp2040.cpp (firmware) or
// bsp_pc.cpp (host), never both.
const Ops& ops();

}  // namespace bsp
