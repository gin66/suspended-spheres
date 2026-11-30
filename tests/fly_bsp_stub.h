#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Host register-file stub for the Fly BSP. It has no pin levels: DIAG exists
// only as a rising-edge latch. Tests observe it by counting reg_read /
// reg_write calls and by reading the stored registers.

namespace stub {

void reset();

// A copy of the stub BSP. The ops read and write this module's state, so the
// returned struct and the control functions share one register file.
fly_bsp::Ops ops();

void set_now_ms(uint32_t now_ms);
void advance_ms(uint32_t delta);
uint32_t now_ms();

// DIAG latch only. There is deliberately no setter for a pin level.
void diag_edge(uint8_t axis);
void arm_diag_during_sg_read(uint8_t axis);
bool diag_latch(uint8_t axis);

// SG_RESULT script: a constant, or a FIFO consumed by each successful read.
void set_sg(uint8_t axis, uint16_t value);
void push_sg(uint8_t axis, uint16_t value);

// Register file.
uint32_t reg(uint8_t axis, uint8_t address);
void set_reg(uint8_t axis, uint8_t address, uint32_t value);

// Read-fault injection. every == 0 disables; otherwise every Nth read fails.
void set_read_fault_every(uint32_t every);
void fail_next_read(uint8_t axis, uint8_t address);
void corrupt_next_read(uint8_t axis, uint8_t address, uint32_t value);

// Write-fault injection: a dropped write leaves IFCNT unchanged; a corrupt
// write advances IFCNT but stores different bits.
void set_write_fault_every(uint32_t every);
void drop_next_write();
void corrupt_next_write(uint32_t xor_mask);

// Observation counters.
uint32_t reg_read_calls(uint8_t axis);
uint32_t reg_write_calls(uint8_t axis);
uint32_t total_reg_writes();
uint32_t drivers_enable_calls();
bool last_drivers_enable_value();
uint32_t reset_calls();
bool reset_saw_disabled();

// Stepper script.
void set_stopped(uint8_t axis, bool stopped);
void set_position(uint8_t axis, int32_t position);
void set_driver_ready(uint8_t axis, bool ready);
int32_t position(uint8_t axis);
uint32_t stepper_start_calls(uint8_t axis);
uint32_t stepper_stop_calls(uint8_t axis);
uint32_t stepper_abort_calls(uint8_t axis);
int32_t last_start_steps(uint8_t axis);

}  // namespace stub
