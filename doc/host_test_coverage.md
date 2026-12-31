# Host test coverage — Fly image

`tests/fly_coverage.sh` builds the host harness with Clang source-based
coverage, runs `motion_core_tests`, and writes `build/fly_coverage.txt`. It
prints the per-unit line and branch percentages and exits non-zero only when a
required Fly policy translation unit is absent from the linked profile. The
percentages are informational; coverage does not close a gate. A change is
accepted on the behaviour its tests assert, not on a line count.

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
| `lib/diag_latch/src/diag_latch.cpp` | DIAG rising-edge watch/latch/take over explicit state |
| `lib/fly_precaution/src/fly_precaution.cpp` | endstop guard and bootloader order |
| `lib/fly_loop/src/fly_loop.cpp` | one-second VM-loss guard and recovery latch |
| `lib/fly_node/src/fly_node.cpp` | frame routing, jog/move/home plans, node-state ladder |
| `lib/status_led/src/status_led.cpp` | status-LED pattern state machine |
| `lib/span_measure/src/span_measure.cpp` | double-home span measurement sequencer |
| `lib/sine/src/sine.cpp` | bench cosine validation, chunk timing and waveform |
| `lib/playback/src/playback.cpp` | show motion/sync policy, chunk pump, miss report, fault latch |
| `lib/can_core/src/can_core.cpp` | identity, POSMAP, geometry, due-time and drum policy |
| `lib/homing_trace/src/homing_trace.cpp` | SG trace ring storage and formatting |
| `lib/stepper_core/src/stepper_core.cpp` | timed-chunk retry loop, abort order, decel sign, result mapping |
| `lib/tmc_wire/src/tmc_wire.cpp` | bit-banged 8N1 request/reply over `bsp::Ops` |
| `lib/tmc_init/src/tmc_init.cpp` | per-motor bring-up: SENDDELAY, IDLE off, verified writes |
| `lib/bench_core/src/bench_core.cpp` | bench line parser and field checks |
| `lib/bench_core/src/bench_ops.cpp` | bench command effects over the BSP |
| `lib/homing/src/homing.cpp` | homing policy over `fly_bsp::Ops` |
| `lib/fly_loop/src/fly_iterate.cpp` | one node iteration above the BSP |
| `lib/show_core/src/show_hbp.cpp` | HBP2 view |
| `lib/show_core/src/show_miss.cpp` | miss handling |
| `lib/show_core/src/show_node.cpp` | node playback chunks |
| `lib/fly_bsp/src/fly_bsp.cpp` | header-only BSP (no instrumented regions) |
| `tests/fly_bsp_stub.cpp` | the host register file and DIAG-latch stub |

`lib/tmc2209/src/tmc2209.cpp` is the TMC2209 device driver: SIO transactions
over `lib/bsp`, the register shadow, DIAG routing and the bench surface. Its
decisions stay in the tested `tmc_regs`, `tmc_init`, `tmc_wire` and
`diag_latch`. `rp2040/src/hw_untested/` no longer contains a TMC file.

Defensive branches that an earlier invariant makes unreachable are removed, not
listed as exceptions: `mc_posmap_valid` no longer tests `field < 0` after the
`p > 119` guard, the steps/mm conversion drops a clamp that cannot trigger for
its accepted circumference range, and the HBP2 parser/plan no longer re-check
values that a previous check already proved. New behavior is still driven by
the tests above.

## Files absent from the gate: `rp2040/src/hw_untested/`

Each file is absent for a hardware reason. A reason of “Arduino” or “too hard
to test” is not acceptable.

| File | Reason |
|------|--------|
| `fly_bsp_hw.cpp` | GPIO/SIO bit-bang, PIO stepper, systick, watchdog/Katapult reset |
| `stepper_axes.cpp` | PIO step generators through FastAccelStepper; the abort order, decel sign and result mapping are now pure `stepper_core` calls |
| `can_node.cpp` | CAN PIO block, interrupt handler, SPSC queue and can2040 transmit; version stamping is `mc_version_stamp` and the identity/maps are `can_core` |
| `bsp_rp2040.cpp` | GPIO/SIO/system-tick/IRQ-save primitives behind `bsp::Ops` |
| `bsp_rp2040.h` | Inline systick reads and the RAM cycle-spin used by the UART bit-bang |
| `bench_console.cpp` | USB serial read/prints and the boot ROM reset; the guards are `bench_core` and the effects are `bench_ops` |
| `katapult_enter.cpp` | flash vector read, watchdog reboot |
| `main.cpp` | CAN poll, `millis`, GPIO DIAG take, stepper and UART calls, USB prints; boot decisions are `fly_node` and the adapters are `fly_loop::Runtime` |
| `playback_bsp.cpp` | FastAccelStepper, CAN send, `time_us_64()` only |
| `sine_bsp.cpp` | FastAccelStepper, tmc2209, homing/playback state and the log only |
| `status_led_bsp.cpp` | LED GPIO and `millis()` only |
| `span_measure_bsp.cpp` | homing, FastAccelStepper and the CAN span report only |
| `fly_log.h` | Serial gate and formatting; no decision |

`rp2040/include/board_pins.h` has no functions and therefore no coverage line.
It is included only from `hw_untested/`; it is not under `hw_untested/`.
`homing_ctrl.cpp` no longer exists: the one controller object is defined in
`main.cpp` next to its hooks.

The per-function justification for this table, and the items that are covered
by a named bench gate instead, is `doc/hw_untested_audit.md`.

## Fail condition

There is no advisory list. Every file in the table above is required: a
required file missing from the linked profile is non-zero. The printed line
and branch percentages are informational and never decide the exit code.
`build/fly_coverage.txt` carries the generated numbers; this doc never
hand-writes percentages.
The placement rule and the behaviour under test are
`doc/motion_streaming_whitepaper.md` §5.10, §5.6.2, §5.7 and §5.8.2.
`hw_untested` stays off the gate.
