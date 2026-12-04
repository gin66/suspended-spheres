# `rp2040/src/hw_untested/` audit — what may stay and what may not

- **Date:** 2026-12-04
- **Tree:** `f630b16`
- **Scope:** every function in `rp2040/src/hw_untested/` and the headers it
  includes. The host harness (`tests/`), the shared libraries (`lib/`) and the
  panel (`esp32gui/`) are context, not subjects.
- **Question:** the host suite links no translation unit under `rp2040/`. For
  each function there, is “not host tested” justified because the function is a
  hardware boundary, or is it untested policy that only happens to live in the
  adapter?
- **Baseline:** `./tests/run.sh` → `all 564 tests passed` at this tree. The
  binary contains none of the files audited here.

The standard is the one in `doc/host_test_coverage.md`: “A reason of ‘Arduino’
or ‘too hard to test’ is not acceptable.” A file may stay out of the host link
only because it performs a hardware transaction, an ISR/RAM timing step, or the
static binding of a `bsp::Ops` / `fly_bsp::Ops` table. A decision, a formula or
a sequence inside such a file is not automatically excused by the file's
location.

## Verdict key

| Mark | Meaning |
|------|---------|
| **H** | Hardware or real-time boundary. Cannot execute on the host without the device, the PIO block, the library, or the ISR. Stays. |
| **B** | Binding. One line that points a lib `Ops` slot at a driver call. Stays because it is the wiring, not because its correctness is proven. |
| **U** | Untested logic. No device is needed to decide it. This is a coverage gap: move it to `lib/` or test it through a host build of the real library. |
| **U-bench** | The same, but only in the bench console. It cannot affect the field path unless a USB line arms the console. Lower risk, still not host tested. |

An **H** function may still contain a **U** decision inside it; those are listed
separately under each table. “Must stay” describes the function body, not every
line in it.

## 1. File verdicts

| File | Functions | Verdict |
|------|----------:|---------|
| `bsp_rp2040.cpp` | 24 | All H/B. Register, GPIO, systick, IRQ-save and the ops table. |
| `can_node.cpp` | 11 | Mostly H. `parse_version` is U. `apply_*` and `tick` hold a small U handoff policy on top of the ISR. |
| `fly_bsp_hw.cpp` | 26 | B, except `op_stepper_enable` (U gate). |
| `katapult_enter.cpp` | 1 | H. The signature test is already in `lib/motion_core`. |
| `main.cpp` | 26 | Adapter H/B, `setup` boot policy U, two small conversions U. |
| `playback_bsp.cpp` | 9 | B/H. The show policy is in `lib/playback`. |
| `sine_bsp.cpp` | 12 | B. The cosine state machine is in `lib/sine`. |
| `span_measure_bsp.cpp` | 18 | B/H. The sequencer is in `lib/span_measure`. |
| `status_led_bsp.cpp` | 4 | H/B. The pattern state machine is in `lib/status_led`. |
| `stepper_axes.cpp` | 20 | H/B FastAccelStepper bindings. `abortAll`, `decelerate`, `begin` and `classify_timed` carry unverified semantics. |
| `bench_console.cpp` | 37 | USB-serial I/O (H) plus command policy that is U-bench. |
| `homing_ctrl.cpp` | 0 | One object definition, no function. Placement only. |
| `fly_log.h` | 1 inline | H. Serial gate. |
| `bsp_rp2040.h` | 3 inline | H. RAM timing primitives. |

## 2. `bsp_rp2040.cpp` / `.h`

Everything here is a register or a cycle counter. The table is the reason the
file exists: `lib/tmc_wire` and `lib/bsp` call these through `bsp::Ops`.

| Function | Why it stays |
|----------|--------------|
| `cycles_now16`, `wait_until_cycles16`, `us_raw16` (`bsp_rp2040.h`) | Read the systick counter and spin on it. RAM placement (`__not_in_flash_func`) is part of the timing contract. |
| `rp_now16`, `rp_wait16`, `rp_us_now16` | Same primitives as `bsp::Ops` entries; `rp_wait16` is the per-bit UART spin. |
| `rp_drive`, `rp_read` | SIO pin direction/level and GPIO read. |
| `rp_irq_save`, `rp_irq_restore` | Mask and restore interrupts around a bit-banged transfer. |
| `rp_gpio_init`, `rp_gpio_set_sio`, `rp_gpio_set_input_enabled`, `rp_gpio_pull_up`, `rp_gpio_pull_none`, `rp_gpio_is_pulled_up`, `rp_gpio_is_pulled_down`, `rp_gpio_dir_out`, `rp_gpio_function` | One SDK register call each; there is no decision. |
| `rp_gpio_irq_events`, `rp_gpio_irq_ack`, `rp_gpio_irq_enable_rise` | IO_BANK0 edge register, acknowledge and enable. The sticky/latch policy is in `lib/diag_latch`, not here. |
| `rp_clock_hz` | `clk_sys`. |
| `rp_us_now32`, `rp_now_ms` | 32-bit microsecond and millisecond clocks. |
| `rp_diag_pin`, `rp_uart_address` | Look up the board table. No arithmetic; could live in a board header, but it reads only constants. |
| `bsp::ops()` | Builds the one static table. Binding. |

No **U** item.

## 3. `can_node.cpp`

The IRQ path, the SPSC queue and the can2040 calls are the hardware boundary.
The identity and map decisions are already in `lib/can_core`; what remains here
is applying its result.

| Function | Why it stays |
|----------|--------------|
| `on_can` | Runs in the can2040 IRQ with `time_us_32`; must be in RAM and must arm the ACK inside the frame. `can_core::classify` is host tested; the switch that copies latched bytes and sets `*_pending` is the ISR application. |
| `pio1_irq` | Routes PIO1 to `can2040_pio_irq_handler`. |
| `begin` | Claims PIO1, reads the unique flash ID, installs the exclusive IRQ, starts can2040. |
| `ready` | Reads the boot flag set by `begin`. |
| `poll` | Single-producer/single-consumer ring. `__dmb` and the volatile head/tail are the contract. |
| `state` | Returns the `can_core::State` instance. Binding. |
| `send` | Builds `can2040_msg` and calls `can2040_transmit`. |
| `apply_posmap`, `apply_drum`, `apply_geometry` | Copy the IRQ-latched bytes, clear the flag with `__dmb`, then call the host-tested `can_core` apply function. The cross-core handoff is the reason they stay. |
| `tick` | Applies the pending copies and sends version/disc responses at the `can_core::due` time. |
| `stats` | Reads four volatile counters written by the other core. Each read is atomic; the snapshot need not be. |

**U inside this file**

| Item | Why it is not hardware |
|------|------------------------|
| `parse_version` (line 70) | Parses `SS_FW_VERSION`, sets flags and `SS_BUILD_ID`; `mc_version_parse` is already host tested. The assembly is pure. Move it to `lib/can_core` or `lib/motion_core` and assert the flag/build fields. |
| `apply_geometry` → `playback::set_geometry` | “Geometry changed, so tell playback” is a policy, not a register. It is untested; a host `can_core` test could ask for the same effect from the returned result. |
| `tick` retry delay `+1000u` and version/disc choice | `can_core::due` is tested; the retry constant and the “which response” selection are not. Small, but not a hardware fact. |

The per-frame copies themselves stay: they are the only safe way to hand bytes
from the core-1 IRQ to the core-0 loop without a lock.

## 4. `fly_bsp_hw.cpp`

Nearly every entry is a one-line binding from `fly_bsp::Ops` to `tmc2209` or
`stepper_axes`. The device decisions are in `tmc2209`, `tmc_regs`, `tmc_init`,
`tmc_wire`, `diag_latch` and the libs.

| Function group | Why it stays |
|----------------|--------------|
| `op_diag_pending`, `op_diag_take`, `op_diag_sticky`, `op_diag_clear` | Bind the `tmc2209` DIAG latch. |
| `op_diag_level` | Reads the live GPIO through `bsp::ops`; no latch side effect. |
| `op_sg_read` | One TMC SG read plus the `DiagAbort`/`ReadFail` mapping. The mapping names the device driver's abort state. |
| `op_reg_write`, `op_reg_read`, `op_set_stall_guard`, `op_set_tcoolthrs`, `op_set_currents`, `op_set_spread_cycle` | Device register transactions. |
| `op_stepper_start`, `op_stepper_stop`, `op_stepper_stop_now`, `op_stepper_resume_commands`, `op_stepper_set_position`, `op_stepper_stopped`, `op_stepper_position`, `op_stepper_configure` | FastAccelStepper bindings. The call order is in `homing_core::applyEffects`, which is host tested. |
| `op_driver_ready`, `op_drivers_enable` | Device state and the bank enable call. |
| `op_request_bootloader_reset` | Calls the Katapult path, which does not return. |
| `op_now_ms` | `millis`. |
| `fly_hw_bsp()` | Static `Ops`. Binding. |

**U inside this file**

| Item | Why it is not hardware |
|------|------------------------|
| `op_stepper_enable` (line 104) | `if (enable && !tmc2209::ready(axis)) return false;` is a safety interlock, not a driver call. The host stub returns `enable` unconditionally (`tests/fly_bsp_stub.cpp:283`), so no test sees the real gate. `TR18` sets `driver_ready(0) = false`, then asserts `stepper_enable(0, true) == true` against the stub, which the real adapter would reject. Move the ready check to `lib/homing` or `lib/fly_loop` where `driver_ready` is visible and testable. |

## 5. `katapult_enter.cpp`

| Function | Why it stays |
|----------|--------------|
| `request` | Reads the Katapult vector table at `0x10000100`, writes the 64-bit `MC_CANBOOT_REQUEST` to the stack slot, disables interrupts and calls `watchdog_reboot`. The signature/alignment decision is `mc_katapult_request_ok`, already in `lib/motion_core`. |

The memory access and reset are the hardware; the check is not.

## 6. `main.cpp`

The `rt_*` table is the `fly_loop::Runtime` binding. `setup` is board bring-up.
`loop` is one host-tested `fly_loop::iterate` plus the hardware pacing delay.

| Function group | Why it stays |
|----------------|--------------|
| `tmc_log_line`, `homing_log_line`, `rt_log_line`, `rt_console_stats` | Serial text. The `Serial.availableForWrite()` room check in `homing_log_room` is a hardware FIFO fact. |
| `rt_service_can`, `rt_next_frame`, `rt_take_reidentify`, `rt_owns_motion_field`, `rt_board_id`, `rt_send_can`, `rt_geometry`, `rt_axis_input`, `rt_poll_console`, `rt_take_reinit`, `rt_take_diag_events`, `rt_supply_lost`, `rt_tmc_poll`, `rt_tmc_begin` | One-line adapters from the lib runtime to `can_node`, `bench_console`, `tmc2209` and `stepper_axes`. |
| `setup` | Serial, PIO claim, stepper engine, TMC bring-up, status LED, `millis`. |
| `setup1` | Core-1 entry; calls `can_node::begin`. |
| `loop` | `delayMicroseconds(fly_loop::iterate(...))`; the delay is pacing, the decision is in `fly_loop`. |
| `loop1` | Idle core. |

**U inside this file**

| Item | Why it is not hardware |
|------|------------------------|
| `homing_steps_per_mm` (line 70) | `q > 0 ? q : mc_steps_per_mm_q16()` is a fallback rule. No register. Test both branches in `lib/homing` or `lib/motion_core`. |
| `homing_driver_config` (line 60) | Copies `tmc2209::Config` fields into `homing_core::RestoreState`. A type mapping, always `true`, no failure path. It can live in a lib helper and be asserted. |
| `rt_mcu_temp` (line 132) | `analogReadTemp` is hardware; the clamp and `lroundf` conversion are not. Move the conversion to a lib helper (including the `-128..127` clamp) and test its edges. |
| `setup` boot policy | The 2 s CAN-ready wait and `FAULT`, the `kTmcBootRetries` loop, and the `WAIT_DRIVER` choice are decisions, not calls. `fly_node` already owns the retry constants; the decision should sit beside them. Today only the resulting state is exercised on the board. |

## 7. BSP fillers: `playback_bsp`, `sine_bsp`, `span_measure_bsp`, `status_led_bsp`

All four files are the same pattern: a static `Ops` table of calls into a
host-tested lib and a hardware driver. The lib owns the policy.

| Function group | Why it stays |
|----------------|--------------|
| `playback_bsp::op_axis_enabled`, `op_set_axis_enabled`, `op_timed_chunk`, `op_motor_for_field`, `op_send_miss`, `op_sine_stop`, `op_decelerate_all` | Bind `lib/playback` to `stepper_axes`, `can_core`/`can_node`, `sine` and the stop-acceleration constants. `op_now_us` reads `time_us_64`. |
| `sine_bsp::op_microsteps`, `op_ready`, `op_running`, `op_position`, `op_set_enabled`, `op_abort_all`, `op_timed_chunk`, `op_homing_busy`, `op_span_turns`, `op_playback_active` | Bind `lib/sine`. `op_log` writes Serial. |
| `span_measure_bsp::op_now_ms`, `op_microsteps`, `op_driver_ready`, `op_axis_valid`, `op_running`, `op_stop`, `op_move`, `op_set_speed`, `op_set_accel`, `op_homing_faulted`, `op_homing_busy`, `op_homing_cancel`, `op_homing_start`, `op_last_accept`, `op_homing_defaults`, `op_set_span`, `op_send_report` | Bind `lib/span_measure` to `homing`, `stepper_axes`, `tmc2209`, `can_node` and `millis`. `op_send_report` packs `mc_span_report_t` with the already tested `mc_pack_span_report`. |
| `status_led_bsp::op_init_pin`, `op_set_pin`, `op_now_ms` | GPIO and `millis`; the pattern engine is `lib/status_led`. |

No **U** item rises above “one-line glue”. `op_decelerate_all` is a four-iteration
loop over a tested formula and is not worth a separate abstraction.

## 8. `stepper_axes.cpp`

This is the file closest to the bench regression: `homing::poll` →
`fly_bsp_hw` → `stepper_axes` → FastAccelStepper. The calls are library calls;
the semantics are the library's.

| Function | Why it stays |
|----------|--------------|
| `timed_attempt` | Calls `FastAccelStepper::moveTimed`; the callback shape is the library's. |
| `classify_timed` | Maps `MoveTimedResultCode` to `stepper_core::AttemptKind`. It names a third-party enum; the loop that consumes it is host tested. |
| `begin` | `engine.init`, PIO state-machine allocation, pin modes, direction/enable pins and the initial speed/acceleration. |
| `axis` | Table lookup and bounds check. |
| `setAxisEnabled`, `isAxisEnabled`, `setEnabled` | `enableOutputs`/`disableOutputs` and the `s_enabled` shadow. |
| `isRunning`, `setSpeed`, `setAcceleration`, `move`, `run`, `stop`, `stopAll`, `currentPosition`, `moveTo` | FastAccelStepper calls and their result codes. |
| `decelerate` | Negative `moveByAcceleration` is how this library performs a ramped stop with a new acceleration. |
| `abortAll` | `forceStop()` followed by `resumeCommands()`. The order is the show path's contract. |
| `timedChunk` | Builds the context and calls the host-tested `stepper_core::run` retry loop. |

**Unverified semantics inside H code**

These are not “move to lib” items, because the library's queue is the subject;
they need a host build of the real library behind a shim, or a recorded bench
trace (`doc/host_testing_lessons.md` §4.1).

- `abortAll` order: `forceStop()` lets queued steps drain; `resumeCommands()`
  re-arms the next command. The arguments for this order are in comments, not
  in a test that links FastAccelStepper.
- `decelerate`: whether `moveByAcceleration(-a, false)` is the intended ramp is
  a library property, not a register fact.
- `classify_timed`: the mapping from each result code to Done/Retry/Fail.
- `begin` constants: `setAutoEnable(false)`, `disableOutputs()`, 1000 Hz / 500
  accel, DIAG pull-up. These are safety and board configuration; they are not
  asserted anywhere.

## 9. `bench_console.cpp`

The console is USB-serial text. It is compiled into the field image but is
inert until a completed USB line arms it. Its I/O must stay; its decisions are
bench behavior, not hardware, and are the largest remaining **U-bench** block.

| Function group | Why it stays |
|----------------|--------------|
| `print_result`, `print_axes`, `print_help` | Serial formatting. |
| `command_status`, `command_pos`, `command_read`, `command_stats`, `command_current`, `command_sg`, `command_tcool`, `command_hex`, `command_senddelay`, `command_monitor`, `command_timeuart`, `command_line`, `command_idle`, `command_raw` | Read/print device state through `tmc2209` and `stepper_axes`. |
| `command_span`, `command_home` | Format status/log rows and call `homing` / `bench_ops`. |
| `command_cosine` | Format the sine snapshot and call `sine::start/stop`. |
| `command_stop` | Calls `bench_ops::stopAll`/`stopAxis` and the lib stop paths. |
| `command_diag` | Prints the three DIAG views; uses `bsp::ops` for the level and edge registers. |
| `command_quiet`, `command_bootsel` | Console state and `reset_usb_boot`. |
| `execute` | Dispatch table over `bench_core::Cmd`; the parser and the block rules are host tested. |
| `begin`, `take_reinit_request`, `logs_enabled`, `poll` | USB read, arming latch and the reinit flag. |
| `sweep_set_sd`, `sweep_report`, `command_sweep` | Bind `bus_sweep` to the UART and print its report. |

**U-bench decisions**

| Function | Why it is not hardware |
|----------|------------------------|
| `command_micro` (line 169) | The busy checks and the `old_q * new_micro / old_micro` rescale are arithmetic on `mc_axis_steps_per_mm_q16`. Put the rescale in `bench_ops` and test it; the console should print the result. |
| `command_mode` (line 157) | “Stop the axis before changing chopper mode” is a precondition. |
| `command_sample` (line 211) | “No axis running” is a precondition; the sample-rate bounds are in `tmc2209`. |
| `command_move`, `command_run` (lines 385, 413) | Ready/enabled checks, playback/sine stop, speed and acceleration selection, then move. That is a bench motion policy, not a Serial call. |
| `command_enable` (line 449) | The `ready` gate duplicates the `op_stepper_enable` issue above. |
| `command_sweep` (line 524) | “Baud known, homing not busy” and the `bus_sweep::Io` construction are bench policy. |

These are lower priority than the field path: an error here is visible on the
bench and cannot arm itself. They are still not host tested, and the doc rule
does not exempt the console.

## 10. `homing_ctrl.cpp`

It contains no function: `homing::Controller homing_ctrl;`. There is nothing to
test and no hardware reason for the file. `homing_ctrl.h` says the object is
“defined in main.cpp”, which is stale. Fold the definition into `main.cpp` or
fix the comment; do not count this file as a coverage gap.

## 11. Findings, in priority order

1. **`op_stepper_enable` is an untested safety interlock and the stub disagrees
   with it.** The real adapter refuses to enable an unready driver; the host
   stub returns the requested value. Move the ready check to a lib caller and
   assert both outcomes.
2. **The stop boundary in `stepper_axes` is still only defended by comments.**
   `abortAll` and `decelerate` are the calls the bench run-on crossed. The
   library semantics need a host build of FastAccelStepper behind a shim, or a
   recorded trace that includes the DIAG edge, the accept and the commanded
   steps.
3. **`setup` boot policy is untested.** The CAN wait/FAULT, TMC retry loop and
   `WAIT_DRIVER` decision should sit in `fly_node`/`fly_loop` next to
   `kTmcBootRetries`, with the adapter only performing the calls.
4. **`can_node::parse_version` is pure parsing.** Move and test it.
5. **Two tiny conversions are untested:** `homing_steps_per_mm` (the `q > 0`
   fallback) and `rt_mcu_temp` (clamp plus round). Both are lib-shaped.
6. **The bench console's command policy is untested.** `command_micro`'s rescale
   is the one with arithmetic worth moving; the rest are preconditions.

## 12. Corrections to `doc/host_test_coverage.md`

The prose rule is right; the table is stale:

- it names `homing.cpp`, which no longer exists (the policy is `lib/homing`,
  the object is `homing_ctrl.cpp`, the hooks are `main.cpp`);
- it names `status_led.cpp`; the file is `status_led_bsp.cpp`;
- it omits `bsp_rp2040.cpp`, `homing_ctrl.cpp` and `fly_log.h`;
- `board_pins.h` is `rp2040/include/board_pins.h`, not under `hw_untested/`.

This audit does not change the gate. It records that “the file is in
`hw_untested/`” is necessary but not sufficient: the six items in §11 are not
hardware, and no amount of coverage on `lib/` will exercise them.

## 13. Resolution

The audit above is the `f630b16` baseline. The following changes close it.

| §11 item | Resolution | Evidence |
|----------|------------|----------|
| `op_stepper_enable` interlock | Removed from `fly_bsp_hw.cpp`; the gate now lives in `homing_core::applyEffects` and in `fly_iterate`'s `EnableAxes` path. The adapter is one call. | `OVR10`, `FT6`; `TR18` no longer asserts the stub's opposite result |
| `stepper_axes` stop boundary | The order (`forceStop` → `resumeCommands`), the negative `moveByAcceleration` sign and the `moveTimed` result mapping moved to `lib/stepper_core` and are host tested. `stepper_axes.cpp` static_asserts the result-code numbers against FastAccelStepper 2.0.2. Library queue semantics and the `begin` configuration have named bench gates. | `SC6`, `SC7`, `SC8`; `doc/todo/rp2040-e12-bench.md` |
| `setup` boot policy | CAN timeout, TMC retry loop, and the FAULT/WAIT_DRIVER states are `fly_node` functions. `setup` only performs waits, calls `tmc2209::begin()` and logs. | `FN25` |
| `can_node::parse_version` | Moved to `mc_version_stamp` in `lib/motion_core`; the build/dirty identity is tested, including a malformed tag. | `PV-S` |
| `homing_steps_per_mm`, `homing_driver_config`, `rt_mcu_temp` | `mc_steps_per_mm_or_default_q16`, `homing_core::fill_restore_state` and `fly_node::round_temp_c`; the adapters only read the hardware value. | `PV-S`, `OVR10`, `FN25` |
| `can_node::tick` retry constant | Named `can_core::kSendRetryMs`. | `can_core.h` |
| `apply_geometry` playback sync | `can_core::apply_geometry` returns the changed result; the callback stays a one-line adapter. | `CC2b` |
| Bench console decisions | Guards and the steps/mm rescale moved to `bench_core` (`move_guard`, `enable_guard`, `mode_guard`, `micro_guard`, `sample_guard`, `sweep_guard`, `micro_rescale_steps_per_mm`). The console prints the result. | `BC20` |
| `homing_ctrl.cpp` | Deleted; `homing::Controller homing_ctrl` is defined in `main.cpp`, as the header already claimed. | build |
| Stale coverage table | `doc/host_test_coverage.md` now lists the current files, the missing required units, the `board_pins.h` location and the audit reference. | doc |

Baseline after the changes: `./tests/run.sh` → `all 572 tests passed`;
`cd rp2040 && pio run` → `SUCCESS`. Nothing was flashed.

