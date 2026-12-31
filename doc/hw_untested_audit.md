# `rp2040/src/hw_untested/` audit — per-function justification

- **Date:** 2026-12-04
- **Tree:** `a240443` (`hw_untested: move remaining policy into tested libs`)
- **Baseline:** `./tests/run.sh` → `all 572 tests passed`. No translation unit
  under `rp2040/` is in that executable.
- **Scope:** every function in `rp2040/src/hw_untested/` and the inline
  functions of the headers next to it. `rp2040/include/board_pins.h` is
  included here but not audited as a subject: it defines constants and no
  function.
- **Question:** the host suite links none of these files. For each function, is
  "not host tested" justified because the function is a hardware transaction,
  an ISR/RAM timing step, or the static binding of an `Ops` table — or is it
  untested policy that only happens to live in the adapter?
- **Standard:** `doc/host_test_coverage.md`. "Arduino" or "too hard to test" is
  not a reason. A decision, formula or sequence is not excused by the file's
  location.

This audit supersedes the `f630b16` pass. The six defects it found are closed;
§14 records the evidence and where each item went.

## Verdict key

| Mark | Meaning |
|------|---------|
| **H** | Hardware, ISR or real-time step. Executing it on the host would not exercise the code that runs on the board. |
| **B** | Binding. Points one lib `Ops` slot, or one library/protocol call, at the driver. The decision is in a host-tested lib. |
| **U-bench** | An untested decision in the bench console. It cannot affect the field path unless a completed USB line arms the console. Still not host tested. |

No function in the field path is marked **U**. The only remaining untested
decisions are bench-console sequencing and the two tiny board lookups listed in
§12; §12 states why each is accepted instead of moved.

## 1. File verdicts

| File | Functions | Verdict |
|------|----------:|---------|
| `bsp_rp2040.h` | 3 inline | H. Systick reads and the RAM spin loop. |
| `bsp_rp2040.cpp` | 25 | H/B. Register, GPIO, IRQ-save primitives and the `bsp::Ops` table. |
| `can_node.cpp` | 13 | H/B. can2040 IRQ, SPSC queue, cross-core handoff into `can_core`. |
| `fly_bsp_hw.cpp` | 26 | B. `fly_bsp::Ops` slots into `tmc2209` and `stepper_axes`; the enable interlock is in `fly_iterate`/`homing_core`. |
| `katapult_enter.cpp` | 1 | H. Vector-table read and watchdog reset; the signature test is `motion_core`. |
| `main.cpp` | 26 | H/B. `fly_loop::Runtime` adapters, Serial text and boot bring-up; boot decisions are `fly_node`. |
| `playback_bsp.cpp` | 9 | B. Show policy is `lib/playback`. |
| `sine_bsp.cpp` | 12 | B. Cosine state machine is `lib/sine`. |
| `span_measure_bsp.cpp` | 18 | B. Sequencer is `lib/span_measure`. |
| `status_led_bsp.cpp` | 4 | H/B. LED GPIO and `millis`; patterns are `lib/status_led`. |
| `stepper_axes.cpp` | 21 | H/B. FastAccelStepper/PIO calls; abort order, decel sign and result mapping are `stepper_core`. |
| `bench_console.cpp` | 39 | H (USB serial) plus U-bench (command sequencing). |
| `fly_log.h` | 1 inline | H. Serial gate and formatting. |

Total: 198 functions. The four libs behind the BSP fillers are on the coverage
gate; the device driver `tmc2209` is linked into `motion_core_tests` behind the
host register file, so a B row over `tmc2209` is a call into host-executed code.

## 2. `bsp_rp2040.h` and `bsp_rp2040.cpp`

Everything here is a register read/write, a systick read, or the one table that
`lib/bsp` and `lib/tmc_wire` call through. `BSP_RAM` / `__not_in_flash_func` is
part of the timing contract, not decoration: core 1 fetches flash for CAN while
core 0 bit-bangs a TMC reply.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `cycles_now16` | H | Reads the RP2040 systick counter with the wrap complement. Must be in RAM. |
| `wait_until_cycles16` | H | Spins until a 16-bit cycle target passes. This is the per-bit UART wait; RAM placement is required. |
| `us_raw16` | H | Low 16 bits of `time_us_32`. |
| `rp_now16` | H | `bsp::Ops` entry over `cycles_now16`. |
| `rp_wait16` | H | `bsp::Ops` entry over the cycle spin; returns whether it had to wait. |
| `rp_drive` | H | SIO level and direction for the half-duplex UART wire. |
| `rp_read` | H | SIO/GPIO level read. |
| `rp_irq_save` | H | `save_and_disable_interrupts` around a bit-banged transfer. |
| `rp_irq_restore` | H | Restores the saved mask. |
| `rp_gpio_init` | H | SDK `gpio_init`. |
| `rp_gpio_set_sio` | H | Selects the SIO function. |
| `rp_gpio_set_input_enabled` | H | Enables/disables the input buffer. |
| `rp_gpio_pull_up` | H | Enables the pull-up. |
| `rp_gpio_pull_none` | H | Clears both pulls. |
| `rp_gpio_is_pulled_up` | H | Reads the pull-up state. |
| `rp_gpio_is_pulled_down` | H | Reads the pull-down state. |
| `rp_gpio_dir_out` | H | Reads the direction register. |
| `rp_gpio_function` | H | Reads the selected function. |
| `rp_gpio_irq_events` | H | Reads the IO_BANK0 edge-latch bits; must be in RAM. |
| `rp_gpio_irq_ack` | H | Acknowledges the edge bits. |
| `rp_gpio_irq_enable_rise` | H | Enables the rising-edge interrupt. |
| `rp_clock_hz` | H | `clock_get_hz(clk_sys)`. |
| `rp_us_now16` | H | `bsp::Ops` entry over `us_raw16`. |
| `rp_us_now32` | H | 32-bit microsecond clock. |
| `rp_now_ms` | H | `millis`. |
| `rp_diag_pin` | B | Bounds check plus lookup in `board::kDrives`. Pure, but it is the board-table binding; see §12. |
| `rp_uart_address` | B | Same lookup for the TMC UART address. |
| `bsp::ops()` | B | Builds the one static `bsp::Ops`. |

## 3. `can_node.cpp`

The IRQ, the SPSC queue and the can2040 calls are the boundary. Every identity
and map decision is `can_core` and host tested (`CC*`); what remains here is
applying a returned `Decision` to the cross-core latches.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `parse_version` | B | Passes `SS_FW_VERSION`/`SS_BUILD_ID`/`SS_FW_DIRTY` to `mc_version_stamp` (`PV-S`). The macros are compile-time; there is no logic left. |
| `on_can` | H | Runs in the can2040 IRQ at 1 Mbit/s. `can_core::classify` is host tested; this function copies bytes, sets the pending latches, updates the queue and counts. The `Action` switch is the ISR application of the tested `Decision`; see §12. |
| `pio1_irq` | H | Routes PIO1 IRQ 0 to `can2040_pio_irq_handler`. |
| `begin` | H | Asserts core 1, claims PIO1's four state machines, reads the unique flash ID, installs the exclusive IRQ, starts can2040 at `clk_sys`/1 Mbit/s. |
| `ready` | H | Reads the boot flag set at the end of `begin`. |
| `poll` | H | Single-producer/single-consumer ring; `volatile` head/tail plus `__dmb` are the cross-core contract. |
| `state` | B | Returns the one `can_core::State` instance. |
| `send` | B | Builds `can2040_msg`, clamps DLC and pads, calls `can2040_transmit`. The shape is the can2040 API; callers always pass a valid DLC. |
| `apply_posmap` | H | Copies the IRQ latch, clears it with `__dmb`, calls tested `mc_unpack_param_posmap`/`can_core::set_posmap`, then mirrors the map into playback. The handoff is the reason it stays. |
| `apply_drum` | H | Same handoff for `mc_unpack_param_drum` and `mc_set_axis_steps_per_mm_q16`. |
| `apply_geometry` | H | Same handoff; `can_core::apply_geometry`/`apply_geometry_l` return the changed flag that drives `playback::set_geometry` (`CC2b`). |
| `tick` | H | Loop-side completion of the IRQ handoff: applies the three copies, then sends the due version/DISC response using tested `can_core::due`, `mc_pack_*` and `mc_id_make`. The pending flags are shared with the IRQ. See §12 for the one sequence note. |
| `stats` | H | Reads four volatile counters written on core 1. Each 32-bit read is atomic; the snapshot need not be. |

## 4. `fly_bsp_hw.cpp`

Every entry is a `fly_bsp::Ops` slot. The device decision lives in
`tmc2209` (linked into the host tests over the register-file stub), `tmc_regs`,
`tmc_init`, `tmc_wire`, `diag_latch`, `homing_core` or `stepper_core`.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `op_diag_pending` | B | `tmc2209::diagPending`. |
| `op_diag_take` | B | `tmc2209::takeDiag`. |
| `op_diag_sticky` | B | `tmc2209::diagSticky`. |
| `op_diag_clear` | B | `tmc2209::clearDiag`. |
| `op_diag_level` | B | Reads the live DIAG GPIO through `bsp::ops` without touching the latch. Two register calls, no decision. |
| `op_sg_read` | B | One `tmc2209::readRegister` of `SG_RESULT`, then maps the driver's abort/read state to `fly_bsp::SgRead`. It names device state; the caller is `homing_core`. |
| `op_reg_write` | B | `tmc2209::writeRaw`. |
| `op_reg_read` | B | `tmc2209::readRaw`. |
| `op_set_stall_guard` | B | `tmc2209::setStallGuard`. |
| `op_set_tcoolthrs` | B | `tmc2209::setTcoolthrs`. |
| `op_set_currents` | B | `tmc2209::setCurrents`. |
| `op_set_spread_cycle` | B | `tmc2209::setSpreadCycle`. |
| `op_stepper_start` | B | `stepper_axes::move`; the call order is `homing_core::applyEffects` (`OVR*`). |
| `op_stepper_stop` | B | `stepper_axes::stop`. |
| `op_stepper_stop_now` | B | `FastAccelStepper::forceStop` through `stepper_axes::axis`. |
| `op_stepper_resume_commands` | B | `resumeCommands` through the axis table. |
| `op_stepper_set_position` | B | `setCurrentPosition` through the axis table. |
| `op_stepper_stopped` | B | `!stepper_axes::isRunning`. |
| `op_stepper_enable` | B | Now one `stepper_axes::setAxisEnabled` call. The unready-driver interlock moved to `fly_iterate`/`homing_core` and is tested (`FT6`, `OVR10`). |
| `op_stepper_position` | B | `stepper_axes::currentPosition`. |
| `op_stepper_configure` | B | Null check plus `setSpeed`/`setAcceleration`; the null check names the axis table. |
| `op_driver_ready` | B | `tmc2209::ready`. |
| `op_drivers_enable` | B | `stepper_axes::setEnabled` (bank enable). |
| `op_request_bootloader_reset` | B | `katapult_enter::request`, which does not return. |
| `op_now_ms` | B | `millis`. |
| `fly_hw_bsp()` | B | Builds the one static `fly_bsp::Ops`. |

## 5. `katapult_enter.cpp`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `request` | H | Reads the Katapult vector table at `0x10000100`, derives the signature address, writes the 64-bit `MC_CANBOOT_REQUEST` to the stack slot, masks interrupts and calls `watchdog_reboot`. The signature/alignment decision is `mc_katapult_request_ok` in `motion_core`. |

## 6. `main.cpp`

The `rt_*` table is the `fly_loop::Runtime` binding; `setup` is board bring-up;
`loop` is one host-tested `fly_loop::iterate` plus the hardware pacing delay.
The boot decisions are `fly_node` (`FN25`), not this file.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `tmc_log_line` | H | `fly_log` formatting of a `tmc2209` line. |
| `homing_log_room` | H | `Serial.availableForWrite() >= 256`: the USB TX FIFO room that keeps the control loop from blocking. |
| `homing_log_line` | H | `Serial.print` of a homing trace line. |
| `homing_driver_config` | B | Reads `tmc2209::config(axis)` and calls tested `homing_core::fill_restore_state`; returns the saved flag. |
| `homing_steps_per_mm` | B | Reads the Q16.16 model and calls tested `mc_steps_per_mm_or_default_q16`. |
| `rt_service_can` | B | `can_node::ready` + `tick`. |
| `rt_next_frame` | B | Copies `can_node::Frame` into `fly_loop::RawFrame`; the loop dispatch is `fly_node`. |
| `rt_take_reidentify` | B | Tested `can_core::take_reidentify_request`. |
| `rt_owns_motion_field` | B | Tested `can_core::owns_motion_field`. |
| `rt_axis_input` | B | Reads `tmc2209::ready`, the Q16.16 model and `stepper_axes::currentPosition` into the loop input. |
| `rt_board_id` | B | Tested `can_core::assigned_board_id`. |
| `rt_send_can` | B | `id < 0` contract check, then `can_node::send`. |
| `rt_geometry` | B | Returns the `can_core` geometry instance. |
| `rt_poll_console` | B | `bench_console::poll`. |
| `rt_take_reinit` | B | `bench_console::take_reinit_request`. |
| `rt_take_diag_events` | B | `tmc2209::takeDiagEvents`. |
| `rt_supply_lost` | B | `tmc2209::supplyLostMask`. |
| `rt_tmc_poll` | B | `tmc2209::poll(now_ms)`. |
| `rt_tmc_begin` | B | `tmc2209::begin`. |
| `rt_mcu_temp` | B | `analogReadTemp` plus tested `fly_node::round_temp_c`. |
| `rt_log_line` | H | `fly_log` of a loop line. |
| `rt_console_stats` | H | Prints the CAN counters when the console is armed. |
| `setup` | H | Board bring-up sequence: Serial, console, CAN claim wait, stepper engine, TMC retry, status LED. The wait bound, retry bound and FAULT/WAIT_DRIVER choice are `fly_node` (`FN25`); this function performs the calls. |
| `setup1` | H | Core-1 entry; calls `can_node::begin`. |
| `loop` | H | One `fly_loop::iterate` plus `delayMicroseconds` pacing. |
| `loop1` | H | Idle core. |

## 7. BSP fillers

All four files are the same shape: a static `Ops` table of calls into a
host-tested lib and a hardware driver. The lib owns the sequence.

### `playback_bsp.cpp`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `op_axis_enabled` | B | `stepper_axes::isAxisEnabled`. |
| `op_set_axis_enabled` | B | `stepper_axes::setAxisEnabled`. |
| `op_timed_chunk` | B | `stepper_axes::timedChunk` (the retry loop is `stepper_core`). |
| `op_motor_for_field` | B | Tested `can_core::motor_for_field`. |
| `op_send_miss` | B | Builds the MISS id from the tested board id and sends. |
| `op_sine_stop` | B | `sine::stop`. |
| `op_now_us` | H | `time_us_64`. |
| `op_decelerate_all` | B | Four calls of `stepper_axes::decelerate` with the tested `mc_stop_decel_steps_s2`. |
| `ops()` | B | Static table. |

### `sine_bsp.cpp`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `op_microsteps` | B | `tmc2209::microsteps`. |
| `op_ready` | B | `tmc2209::ready`. |
| `op_running` | B | `stepper_axes::isRunning`. |
| `op_position` | B | `stepper_axes::currentPosition`. |
| `op_set_enabled` | B | `stepper_axes::setAxisEnabled`. |
| `op_abort_all` | B | `stepper_axes::abortAll`. |
| `op_timed_chunk` | B | `stepper_axes::timedChunk`. |
| `op_homing_busy` | B | `homing::busy`. |
| `op_span_turns` | B | `homing::spanTurns`. |
| `op_playback_active` | B | `playback::active`. |
| `op_log` | H | `fly_log` line. |
| `ops()` | B | Static table. |

### `span_measure_bsp.cpp`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `op_now_ms` | B | `millis`. |
| `op_microsteps` | B | `tmc2209::microsteps`. |
| `op_driver_ready` | B | `tmc2209::ready`. |
| `op_axis_valid` | B | `stepper_axes::axis != nullptr`. |
| `op_running` | B | `stepper_axes::isRunning`. |
| `op_stop` | B | `stepper_axes::stop`. |
| `op_move` | B | `stepper_axes::move`. |
| `op_set_speed` | B | `stepper_axes::setSpeed`. |
| `op_set_accel` | B | `stepper_axes::setAcceleration`. |
| `op_homing_faulted` | B | `homing::faulted`. |
| `op_homing_busy` | B | `homing::busy`. |
| `op_homing_cancel` | B | `homing::cancel`. |
| `op_homing_start` | B | `homing::start` with the span mask. |
| `op_last_accept` | B | `homing::lastAcceptPositionSteps`. |
| `op_homing_defaults` | B | Assembles `HomingDefaults` from `homing` getters and `tmc2209`. A struct fill; the values are the tested defaults. |
| `op_set_span` | B | `homing::setSpanTurns`. |
| `op_send_report` | B | Packs with tested `mc_pack_span_report` and sends from the tested board id. |
| `ops()` | B | Static table. |

### `status_led_bsp.cpp`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `op_init_pin` | H | `pinMode` + `digitalWrite` of the status LED. |
| `op_set_pin` | H | `digitalWrite` of the status LED. |
| `op_now_ms` | H | `millis`. |
| `ops()` | B | Static table. |

## 8. `stepper_axes.cpp`

This is the file closest to the bench regression: `homing::poll` →
`fly_bsp_hw` → `stepper_axes` → FastAccelStepper. The calls are library calls;
the ordering and sign decisions are `stepper_core` and host tested.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `force_stop_call` | B | Library callback thunk for `forceStop`. |
| `resume_call` | B | Library callback thunk for `resumeCommands`. |
| `move_by_acceleration_call` | B | Library callback thunk for `moveByAcceleration`. |
| `timed_attempt` | B | Library callback thunk for `moveTimed`, returning the result code. |
| `begin` | H | `engine.init`, PIO claim, pin modes, `setDirectionPin`/`setEnablePin`, auto-enable off, initial speed/acceleration, outputs off. The constants are board/precaution configuration with a named bench gate (§14). |
| `axis` | B | Bounds check and table lookup. |
| `setAxisEnabled` | H | `enableOutputs`/`disableOutputs` and the `s_enabled` mirror. The mirror is the one state kept here; it is what `isAxisEnabled` answers. |
| `isAxisEnabled` | B | Reads the mirror with a bounds check. |
| `isRunning` | B | `FastAccelStepper::isRunning`. |
| `setEnabled` | B | Four `setAxisEnabled` calls. |
| `setSpeed` | B | `setSpeedInHz`. |
| `setAcceleration` | B | `setAcceleration`. |
| `decelerate` | B | Uses tested `stepper_core::decelerate_axis` (negative `moveByAcceleration`, then `stopMove`). |
| `move` | B | `move()` and its `MOVE_OK` result. |
| `run` | B | `runForward`/`runBackward` and `MOVE_OK`. |
| `stop` | B | `stopMove`. |
| `stopAll` | B | Four `stop` calls. |
| `abortAll` | B | Uses tested `stepper_core::abort_axis` (`forceStop`, then `resumeCommands`). |
| `timedChunk` | B | Builds the context and calls tested `stepper_core::run`/`classify_timed`. The four static asserts pin the result-code numbers to FastAccelStepper 2.0.2. |
| `currentPosition` | B | `getCurrentPosition`, with 0 for a missing axis. |
| `moveTo` | B | `moveTo()` and `MOVE_OK`. |

## 9. `bench_console.cpp`

USB-serial text. It is compiled into the field image but inert until a completed
USB line arms it. I/O stays; the sequencing is **U-bench**.

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `print_result` | H | Serial print. |
| `print_axes` | H | Serial print. |
| `print_help` | H | Serial print of the command list. |
| `command_status` | H | `tmc2209::refresh`/`printDriver`, selected by the parsed axis. |
| `command_pos` | H | `stepper_axes::currentPosition` and print. |
| `command_read` | H | `tmc2209::printRegisters`. |
| `command_stats` | H | `tmc2209::printStats`/`checkIfcnt`. |
| `command_current` | H | `tmc2209::setCurrents`, refresh, print. |
| `command_sg` | H | `setTcoolthrs`/`setStallGuard` and print. |
| `command_mode` | U-bench | Tested `mode_guard` then `setSpreadCycle`; the print and guard result selection are console. |
| `command_tcool` | H | `setTcoolthrs` and print. |
| `command_micro` | U-bench | Tested `micro_guard` and `micro_rescale_steps_per_mm`; the read/apply/print sequence is console. |
| `command_hex` | H | `setPwmConf`/`setChopper` and print. |
| `command_senddelay` | H | `setSendDelay` and print. |
| `command_monitor` | H | `startMonitor`. |
| `command_timeuart` | H | `timeUart`. |
| `command_sample` | U-bench | Tested `sample_guard`; the query/set/print split is console. |
| `command_line` | H | `sampleLine`. |
| `command_idle` | H | `setIdleBits` and print. |
| `command_raw` | H | `writeRegister`/`readRegister` and print. |
| `command_span` | U-bench | Formats list/run/set from parsed args; the run is `bench_ops::spanRun`, the set is `homing::setSpanTurns`. |
| `command_home` | U-bench | Formats status/log and maps the `home` sub-command to `bench_ops::homeStart`/`homeCancel`; the sequencer is `homing`. |
| `command_accel` | U-bench | Stores the per-axis bench acceleration and applies it. |
| `command_cosine` | U-bench | Formats the sine snapshot and calls `sine::start`/`stop`. |
| `command_move` | U-bench | Tested `move_guard`; then playback/sine stop, speed/accel, `move`. |
| `command_run` | U-bench | Tested `move_guard`; then speed/accel, playback/sine stop, `run`. |
| `command_stop` | U-bench | The cancel order (homing, span, playback, sine, axis) is console policy. |
| `command_enable` | U-bench | Tested `enable_guard` then `setAxisEnabled`. |
| `command_diag` | H | Prints the sticky/live/IRQ view; the latch policy is `diag_latch`. |
| `command_quiet` | U-bench | Toggles the console log gate. |
| `command_bootsel` | H | `reset_usb_boot` into the RP2040 ROM. |
| `sweep_set_sd` | B | `bus_sweep` callback into `tmc2209::setSendDelay`. |
| `sweep_report` | H | Serial formatting of the sweep result. |
| `command_sweep` | U-bench | Tested `sweep_guard`; builds the `bus_sweep::Io` from `bsp::ops` and prints. |
| `execute` | U-bench | The `Cmd` dispatch table. Parsing and the block rules are `bench_core` (`BC*`). |
| `begin` | H | Resets the line reader and armer. |
| `take_reinit_request` | H | Consumes the reinit flag. |
| `logs_enabled` | H | Reads the armer and quiet flag. |
| `poll` | H | USB read with a 64-byte bound so a streaming host cannot starve `homing::poll`. The bound is a scheduling policy but is inseparable from `Serial.available/read`. |

## 10. `fly_log.h`

| Function | Verdict | Why it must stay |
|----------|---------|------------------|
| `fly_log` | H | The one Serial gate: formats with `vsnprintf` and prints only while the console is armed and not quiet. The arm/quiet decision is `bench_core::ConsoleArmer`; this is the Serial sink. |

## 11. State kept in `hw_untested`

The file-level state is a node wiring concern, not a hidden policy:

- `can_node`: the queue heads/counters and the pending latches shared with the
  IRQ; the identity state is `can_core::State`.
- `main`: `s_app` (`fly_loop::AppState`) and the one `homing::Controller`.
- `stepper_axes`: the axis table and the enable mirror.
- `bench_console`: the line buffer, armer, quiet flag and reinit flag.

No mutable policy object hides in a `static const` `Ops` table: those tables are
built once and never written.

## 12. Residual untested decisions

| Item | Kind | Disposition |
|------|------|-------------|
| `on_can` `Action`→latch switch | ISR application | Stays. The decision is `can_core::classify` (`CC*`); the switch copies latched bytes and sets volatile flags, which is the cross-core boundary. |
| `tick` response sequence | Loop-side handoff | Stays. `due`, `pack` and `id_make` are tested; the pending flags are shared with the IRQ. The retry delay is `can_core::kSendRetryMs`; the "one response per request" is the flag clear. |
| `rp_diag_pin`, `rp_uart_address` | Pure lookup | Accepted as board binding. The bounds check is exercised by every axis in the firmware; moving it to `board_pins.h` would not put it on the host gate (the host does not include `rp2040/include`). |
| `op_sg_read` result mapping | Device-state mapping | Accepted as driver binding. It names `tmc2209`'s abort state; the homing sequencer that consumes it is tested. |
| `stepper_axes::begin` constants | Board/precaution config | Named bench gate, §14. |
| Bench console sequencing | U-bench | Accepted bench risk: the console is inert until a completed USB line arms it, and an error is visible at the bench. This is not an exemption from the rule, but it is outside the field path. |

## 13. Why the field path has no U item

Every field-path branch is one of:

1. a hardware call (GPIO, PIO, systick, `millis`, `time_us_*`, Serial);
2. an ISR/queue/handoff step whose decision value comes from `can_core`,
   `homing_core`, `fly_node`, `fly_iterate`, `playback`, `sine`,
   `span_measure` or `stepper_core`;
3. a one-line `Ops`/`Runtime` binding.

The adapter does not choose a speed, an acceleration, a timeout, a retry count,
a board id, a motor mapping, a homing phase, an enable decision or a stop
order. Those are all in the gated libs, and the tests named in §14 assert them.

## 14. Changes since the `f630b16` audit

| `f630b16` finding | Resolution | Evidence |
|-------------------|------------|----------|
| `op_stepper_enable` interlock | Removed from `fly_bsp_hw.cpp`; the gate is in `homing_core::applyEffects` and `fly_iterate`'s `EnableAxes` path. The adapter is one call. | `OVR10`, `FT6` |
| `stepper_axes` stop boundary | Abort order (`forceStop` → `resumeCommands`), decel sign and `moveTimed` result mapping moved to `lib/stepper_core`; the result-code numbers are static-asserted against FastAccelStepper 2.0.2. Library queue semantics and the boot configuration have named bench gates. | `SC6`, `SC7`, `SC8`; `doc/todo/rp2040-e12-bench.md` |
| `setup` boot policy | CAN timeout, TMC retry loop and FAULT/WAIT_DRIVER are `fly_node` functions; `setup` only performs waits, calls `tmc2209::begin()` and logs. | `FN25` |
| `can_node::parse_version` | Parsing moved to `mc_version_stamp` in `lib/motion_core`; the build/dirty identity is tested, including a malformed tag. | `PV-S` |
| `homing_steps_per_mm`, `homing_driver_config`, `rt_mcu_temp` | `mc_steps_per_mm_or_default_q16`, `homing_core::fill_restore_state` and `fly_node::round_temp_c`; the adapters only read the hardware value. | `PV-S`, `OVR10`, `FN25` |
| `can_node::tick` retry constant | Named `can_core::kSendRetryMs`. | `can_core.h` |
| `apply_geometry` playback sync | `can_core::apply_geometry` returns the changed flag; the callback stays a one-line adapter. | `CC2b` |
| Bench console decisions | Guards and the steps/mm rescale moved to `bench_core` (`move_guard`, `enable_guard`, `mode_guard`, `micro_guard`, `sample_guard`, `sweep_guard`, `micro_rescale_steps_per_mm`). | `BC20` |
| `homing_ctrl.cpp` | Deleted; `homing::Controller homing_ctrl` is defined in `main.cpp`. | build |
| Stale coverage table | `doc/host_test_coverage.md` lists the current files, the missing required units and the `board_pins.h` location. | doc |

## 15. Re-running the audit

```sh
./tests/run.sh            # host suite; no rp2040/ TU is linked
tests/fly_coverage.sh     # per-unit line/branch; fails only on a missing unit
cd rp2040 && pio run      # the same sources for the board
```

The correct conclusion is not "coverage is high"; it is that the only logic
outside the host link is the hardware transaction, the ISR handoff, the `Ops`
table and the inert bench console. §12 lists the cases where that line is thin.
