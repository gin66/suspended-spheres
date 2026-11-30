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
| `lib/homing_core/src/homing_core.cpp` | homing decision, SG ring, SGTHRS deadband |
| `lib/tmc_regs/src/tmc_regs.cpp` | register formulas, `write_verified`, `write_gconf` |
| `lib/fly_safety/src/fly_safety.cpp` | endstop guard and bootloader order |
| `lib/bench_core/src/bench_core.cpp` | bench line parser and field checks |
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
| `main.cpp` | constructs the hardware BSP and wires the CAN/USB loop |
| `homing.cpp` | homing phase sequencing over the BSP; decisions live in `homing_core`, `tmc_regs`, `fly_safety` |
| `playback.cpp` | stepper and CAN binding; show decisions live in `show_core` |
| `sine.cpp` | deferred policy (todo.md §1): float waveform math, no new decision in this change |
| `span_measure.cpp` | deferred policy (todo.md §1): span sequencer, no new decision in this change |

`board_pins.h` has no functions and therefore no coverage line. It is included
only from `hw_untested/`.

## Pre-existing libraries measured for information

`build/fly_coverage.txt` also contains the rest of the host binary. The three
pre-existing libraries below are listed in `doc/todo.md` §2 but are not owned
by this change; their current branch coverage is well below 100 % because
their own suites do not exercise every error path. Closing them is a separate
test effort and would not add evidence about the Fly node.

| File | Lines | Branches |
|------|------:|---------:|
| `lib/motion_core/src/motion_core.cpp` | 91.77 % | 78.46 % |
| `lib/tmc_uart_bits/src/tmc_uart_bits.cpp` | 95.65 % | 91.67 % |
| `lib/show_core/src/show_hbp.cpp` | 82.39 % | 56.56 % |
| `lib/show_core/src/show_miss.cpp` | 100.00 % | 71.15 % |
| `lib/show_core/src/show_node.cpp` | 92.13 % | 73.28 % |
