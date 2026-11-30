# Host test coverage — Fly image

`tests/fly_coverage.sh` builds the host harness with Clang source-based
coverage, runs `motion_core_tests`, and writes `build/fly_coverage.txt`. It
exits non-zero unless every required Fly policy translation unit reports
100.00 for lines and 100.00 for branches.

```sh
tests/fly_coverage.sh
```

## Required units

| File | Reason it is on the gate |
|------|--------------------------|
| `lib/motion_core/src/motion_core.cpp` | wire protocol, ids, steps and transition math |
| `lib/homing_core/src/homing_core.cpp` | homing decision, SG ring, SGTHRS deadband |
| `lib/tmc_uart_bits/src/tmc_uart_bits.cpp` | datagram CRC/encode, packed samples, per-byte 8N1 `ReplyReader` |
| `lib/tmc_regs/src/tmc_regs.cpp` | register formulas, `write_verified`, `write_gconf` |
| `lib/fly_safety/src/fly_safety.cpp` | endstop guard and bootloader order |
| `lib/fly_node/src/fly_node.cpp` | frame routing, jog/move/home plans, node-state ladder |
| `lib/status_led_core/src/status_led_core.cpp` | status-LED pattern state machine |
| `lib/span_core/src/span_core.cpp` | double-home span measurement sequencer |
| `lib/sine_core/src/sine_core.cpp` | bench cosine validation, chunk timing and waveform |
| `lib/playback_core/src/playback_core.cpp` | show motion/sync policy, chunk pump, miss report, fault latch |
| `lib/tmc_init/src/tmc_init.cpp` | per-motor bring-up: SENDDELAY, IDLE off, verified writes |
| `lib/bench_core/src/bench_core.cpp` | bench line parser and field checks |
| `lib/show_core/src/show_hbp.cpp` | HBP2 view |
| `lib/show_core/src/show_miss.cpp` | miss handling |
| `lib/show_core/src/show_node.cpp` | node playback chunks |
| `lib/fly_bsp/src/fly_bsp.cpp` | header-only BSP (no instrumented regions) |
| `tests/fly_bsp_stub.cpp` | the host register file and DIAG-latch stub |

There are no coverage exceptions for these units. Both lines and branches are
100.00.

## Files absent from the gate: `rp2040/src/hw_untested/`

Each file is absent for a hardware reason. A reason of “Arduino” or “too hard
to test” is not acceptable.

| File | Reason |
|------|--------|
| `fly_bsp_hw.cpp` | GPIO/SIO bit-bang, PIO stepper, systick, watchdog/Katapult reset |
| `tmc2209.cpp` | GPIO9 SIO datagram and oversampled reply, systick, IRQ mask |
| `stepper_axes.cpp` | PIO step generators through FastAccelStepper |
| `can_node.cpp` | CAN PIO block, interrupt handler and USB-side identity |
| `status_led.cpp` | status LED GPIO/PIO |
| `bench_console.cpp` | USB serial read/prints and the boot ROM reset |
| `katapult_enter.cpp` | flash vector read, watchdog reboot |
| `main.cpp` | constructs the hardware BSP, applies `fly_node` plans, wires the CAN/USB loop |
| `homing.cpp` | applies `homing_core::PhaseResult` through the BSP (start, stop, abort, set position, enable); hardware pins/PIO/UART, TMC register writes, restore, prints |
| `playback.cpp` | owns `show_node_t`, forwards to `show_core` and `playback_core`; stepper/CAN binding |
| `sine.cpp` | stepper and homing/playback binding for `sine_core`; only Ops and logs |
| `status_led.cpp` | drives one GPIO from `status_led_core`; no pattern decision here |
| `span_measure.cpp` | binds `span_core` to homing, the stepper and the CAN span report |

`board_pins.h` has no functions and therefore no coverage line. It is included
only from `hw_untested/`.

## Fail-closed gate

There is no advisory list. Every file from `doc/todo.md` §2 is required: a
required file missing from the profile, or either percentage under 100.0, is
non-zero. A line that cannot be covered needs one entry here (file, line,
condition, why); "pre-existing" is not a reason. `build/fly_coverage.txt`
carries the generated numbers; this doc never hand-writes percentages.
`sine.cpp` and `span_measure.cpp` stay listed above as deferred policy.
`hw_untested` stays off the gate.
