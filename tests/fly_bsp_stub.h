#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Host register-file stub for the Fly BSP. It models one register file, the
// DIAG rising-edge latch and the live DIAG pin level, all of it in this
// module's private data. `ops()` returns the one instance and its `ctx` points
// at nothing a test can reach: a test sets a pin level or an edge with the
// control functions below and reads it back through `Ops`. It never assigns a
// field of `Ops`.

namespace stub {

void reset();

// The stub BSP. The ops read and write this module's state, so the returned
// struct and the control functions share one register file.
const fly_bsp::Ops& ops();

void set_now_ms(uint32_t now_ms);
void advance_ms(uint32_t delta);
uint32_t now_ms();

// DIAG latch and level.
void diag_edge(uint8_t axis);
void arm_diag_during_sg_read(uint8_t axis);
bool diag_latch(uint8_t axis);
// The live pin level. It sets no edge and clears no latch.
void set_diag_level(uint8_t axis, bool level);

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
// Every write to this axis/register fails until reset. Used to fail one step
// of the per-motor init while earlier steps succeed.
void set_write_fail_register(uint8_t axis, uint8_t reg);

// Observation counters.
uint32_t reg_read_calls(uint8_t axis);
uint32_t reg_write_calls(uint8_t axis);
uint32_t total_reg_writes();
uint32_t drivers_enable_calls();
bool last_drivers_enable_value();
uint32_t reset_calls();
bool reset_saw_disabled();

// Ordered stepper-call record. The accept path is a sequence, not a set of
// counters: a test checks stop-now, then set-position 0, then the backoff
// start, and that no position read happens during the search.
enum class StepCall : uint8_t {
    Stop,
    StopNow,
    Resume,
    SetPosition,
    Start,
    Position,
};

struct StepCallEntry {
    StepCall call;
    int32_t value;  // steps for Start, position for SetPosition/Position
};

void clear_step_calls();
uint32_t step_call_count();
StepCallEntry step_call_at(uint32_t index);
uint32_t step_call_count(StepCall what);

// Stepper script.
void set_stopped(uint8_t axis, bool stopped);
void set_position(uint8_t axis, int32_t position);
void set_driver_ready(uint8_t axis, bool ready);
int32_t position(uint8_t axis);
uint32_t stepper_start_calls(uint8_t axis);
uint32_t stepper_stop_calls(uint8_t axis);
uint32_t stepper_stop_now_calls(uint8_t axis);
uint32_t stepper_resume_calls(uint8_t axis);
uint32_t stepper_enable_calls(uint8_t axis);
bool stepper_last_enable(uint8_t axis);
int32_t last_start_steps(uint8_t axis);

// TMC op instrumentation.
uint32_t set_stall_guard_calls();
uint32_t set_tcoolthrs_calls();
uint32_t set_currents_calls();
uint32_t set_spread_cycle_calls();
uint32_t set_stall_guard_seq();
uint32_t set_tcoolthrs_seq();
uint32_t set_currents_seq();
uint32_t set_spread_cycle_seq();
void set_stall_guard_fail(bool f);
void set_tcoolthrs_fail(bool f);
void set_currents_fail(bool f);
void set_spread_cycle_fail(bool f);
void set_stall_guard_fail_first(uint32_t n);
void set_currents_fail_first(uint32_t n);
}  // namespace stub
