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

}  // namespace bsp_pc
