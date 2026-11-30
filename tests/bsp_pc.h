#pragma once

#include <stdint.h>

#include "bsp.h"
#include "uart_sim.h"

// PC implementation of the shared BSP: virtual time over the UART line
// simulation. `wait_until16` advances the virtual clock to the deadline and
// runs the TMC line/DIAG events in between; the code under test is frozen
// between deadlines.

namespace bsp_pc {

void bind(uart_sim::Sim* sim);
// Arm one DIAG edge at virtual time `at`; the next diag poll at or after it
// returns true once.
void arm_diag(uint32_t at);
void clear();
void set_irq_events(uint8_t pin, uint32_t mask);
void set_diag_trip(bool tripped);
// Force gpio_read's value (loopback proof in selftest).
void set_gpio_read_override(bool enabled, bool level);
// Alternate gpio_read on every call, so sampleLine sees high bits and edges.
void set_line_toggle(bool on);
// Report alternate pad properties for the selftest print branches.
void set_gpio_props(bool dir_out, bool pulled_up, bool pulled_down);

}  // namespace bsp_pc
