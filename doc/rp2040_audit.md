# RP2040 host-test audit

- **Audit date:** 2026-12-04
- **Tree:** `b91b62f`
- **Scope:** the Fly-Micro4 image (`rp2040/`) and the host harness that is supposed to protect it (`tests/`, `lib/`). The panel (`esp32gui/`) stays out of the code changes. It appears only where a host test greps a panel file and treats that as proof about the Fly.
- **Method:** git history of the homing, span, DIAG, stepper, and TMC-UART fixes from `120ec36` through `b91b62f`, read against the tests those commits touched and against `tests/CMakeLists.txt`. `./tests/run.sh` was not re-run for the audit. `add_test(` was counted in the tree.
- **Relation to older docs:** `doc/audit.md` (2026-12-01) is the BSP-purity audit. The contracts this report tests against are `doc/motion_streaming_whitepaper.md` §5.6.2, §5.7, §5.8.2 and §5.10, `doc/katapult_whitepaper.md` §3, and `doc/motion_streaming_tdd.md` §15. The retired work order's R9 item checked “`fly_node` / `lib/fly_loop`” while leaving frame decode, generator fan-out, and the TMC bring-up loop in `main.cpp`. That remainder is what `doc/todo/rp2040-e01-supply-loss.md` through `doc/todo/rp2040-e04-main-adapter.md` close. `doc/host_test_coverage.md` records `hw_untested/` as absent from the gate; update it when a `doc/todo/rp2040-e*.md` file moves a decision into `lib/`.

---

## 1. Finding

503 tests are registered (`add_test(` occurs 505 times under `tests/`; two are the declaration and the definition in `test_list.h` / `test_list.cpp`). They certify `lib/` against host doubles. They never compile the program that runs on the Fly.

`motion_core_tests` links the shared libraries and the doubles in `tests/`. Every file under `rp2040/src/hw_untested/` is absent from that executable. The node program is `loop()` in `main.cpp`: frame dispatch, the DIAG guard, the VM-loss guard, which subsystem may poll, and the order of cancel versus start. `FN1`–`FN24` and `PR1`–`PR5` test the pure planners `loop()` calls. They never run one iteration, so they cannot see two planners disagree, or a step that exists only in `main.cpp`.

The freezes and the dropped backoff lived one layer down, in `homing.cpp`, `fly_bsp_hw.cpp`, and FastAccelStepper, which the same binary also omits. A green `./tests/run.sh` means the libraries match the oracles in the tests, including oracles edited in the same commit as the formula.

## 2. What the harness links

`tests/CMakeLists.txt` builds `motion_core_tests` from `tests/test_*.cpp` and the doubles `fly_bsp_stub.cpp`, `uart_sim.cpp`, `bsp_pc.cpp`, `span_measure_bsp_pc.cpp`, `sine_bsp_pc.cpp`, `playback_bsp_pc.cpp`, `status_led_bsp_pc.cpp`. The link is `homing_core`, `span_measure`, `tmc_wire`, `tmc2209`, `diag_latch`, `stepper_core`, `fly_node`, `fly_precaution`, and the show and release libraries. No path under `rp2040/` appears. `stepper_core` classifies `moveTimed` codes. It is not FastAccelStepper. `lib/fly_bsp/src/fly_bsp.cpp` is empty. The firmware BSP is `fly_hw_bsp()` in `fly_bsp_hw.cpp`.

Shipped on the Fly and absent from that link:

| File | What still executes only on the board |
|------|----------------------------------------|
| `main.cpp` | `setup`, `loop`, `handle_frame`, `guard_endstop`, `apply_stop`, jog and move-to fan-out |
| `homing.cpp` | `poll`, `applyResult`, `serviceSearchSg`, `beginAxis`, the one-shot DIAG window clear |
| `fly_bsp_hw.cpp` | `op_stepper_abort`, `op_stepper_set_position`, `op_stepper_position` (the call order that follows them is `homing_core::applyEffects`, which the host links) |
| `stepper_axes.cpp` | `currentPosition`, `abortAll`, `begin`, `timedChunk` over FastAccelStepper |
| `span_measure_bsp.cpp` | fast-move mm/s→Hz, `op_homing_start`, `op_move` |
| `bsp_rp2040.cpp` | `rp_wait16`, GPIO IRQ |
| `bench_console.cpp` | USB line drain, command effects, `SS_RELEASE` compile-out |
| `playback_bsp.cpp` | sine stop stubbed out of the release image |

`tests/fly_coverage.sh` runs `motion_core_tests` under LLVM coverage and gates the `lib/` files that binary contains. A 100% line on that gate cannot see the table above.

## 3. Inventory

Counted from the registrations at `b91b62f`:

| Class | Count | What a pass means |
|-------|------:|-------------------|
| (a) Production logic with an outcome oracle | 393 | The library matches that oracle. About 25 of these are named `cov …` and exist to paint the coverage gate. |
| (b) Captured SG/travel traces | 6 | A recording from the rig matches a formula written beside it. |
| (c) Substring of a source or workflow file | 7 | The text contains a macro. The `#if` is not compiled. |
| (d) The subject is a host double | 7 | The double matches itself. |
| (e) Pure numeric boundary | 90 | A codec or an arithmetic function hits its edges. |

(b) is the two tests in `tests/test_homing_replay.cpp`, `TRACE` and `TRACE-PRE` in `tests/test_homing_trace.cpp`, `TRACE-10X` in `tests/test_homing_repeatability.cpp`, and `HC5` in `tests/test_homing_calibrate.cpp`. (c) is the six tests in `tests/test_workflow.cpp` plus `R7-S5` in `tests/test_ota_core.cpp`. (d) is `US1`–`US6` and `BSP1` (`bsp_pc`, not `rp_wait16`).

## 4. Case studies

### 4.1 The main loop

`eeba024` added the VM-loss guard and the MOTOR ENABLE/DISABLE side effects in `loop()` and `handle_frame`. The only test change is three `fly_node::accept_command_action` asserts. `supplyLostMask`, `stepper_axes::setEnabled(false)`, and `s_tmc_ready = 0` are called by no test.

These policies exist only in `handle_frame`, `guard_endstop`, `apply_stop`, and `loop()`:

- A DIAG edge is taken only while homing is idle, and it is taken before `playback::poll()`. On a hit the loop reads position, aborts the stepper, stops playback, sine, and span, invalidates the home, and forces `FAULT`. `fly_precaution::guard_on_diag` returns the mask. The rest is untested.
- `tmc2209::poll()` is skipped for the whole homing search.
- A HOME frame stops playback and sine, then starts either span or homing, and sets `HOMING` only when `start` returns true. A rejected home leaves the previous state.
- `MOTOR_DISABLE` cancels homing, span, playback, and sine, then disables the mask. `MOTOR_ENABLE` does not cancel anything.
- `STOP` and re-identify go through `apply_stop`, the only switch from a `StopPlan` onto `span_measure::cancel`, `homing::cancel`, `playback::stop`, `stop_sine`, and `stepper_axes::stop`. A new stop action in the plan is dropped here with no test failure.
- `ENTER_BOOTLOADER` sets a flag. Later iterations call `bootloader_step` and return, so DIAG, playback, homing, and the heartbeats do not run.
- VM loss is sampled once a second, and only when the TMC was fully ready and nothing is homing, spanning, playing, running sine, or stepping. It disables every axis, clears ready, and sets `WAIT_DRIVER`. Recovery clears the lost flag and sets ready to 0 so the idle retry re-inits. Axes stay disabled.
- `reinit` aborts homing even if the restore is stuck, stops and disables the axes, and re-runs TMC bring-up.
- At the bottom of the same iteration, `derive_node_state` overwrites `s_node_state`. A `HOMING`, `FAULT`, or `HOLDING` stored by the frame handler survives only if `derive` agrees.
- With no board id, the three heartbeats are reset instead of sent.
- While playback or sine is active the loop delays 250 µs; otherwise it delays 1 ms. That pacing stays in `main.cpp`. The decision of which subsystems poll does not.
- `SS_RELEASE` replaces `stop_sine`, `sine_active`, and `poll_sine` with empty stubs (`main.cpp` 41–50, `playback_bsp.cpp` 33–37), so the release loop is a second program. `R7-S5` and `R8-W4` find the macro in the panel ini and the workflow. They do not compile either Fly branch.
- `setup()` prints `Fly boot:` on every image, including release (`main.cpp` 470–531). Those lines ignore `logs_enabled()`.

### 4.2 Stepper position freeze and the dropped backoff

The bench froze on accept, then the axis failed to retract. `b0beb9e` called `getCurrentPosition()` inside `op_stepper_abort`. `89cb74f` skipped the stop. `f0ef000` dropped the position read and used `forceStopAndNewPosition(0)`. `703bf78` switched the rebase to `setCurrentPosition`, because `forceStopAndNewPosition` suspends the next command and the backoff is dropped. `89d62e5` and `ad396b3` only pin the library. No test file changes.

`OVR2` asserts that `stepPhase` sets an abort and `position == 0`, and `OVR9` asserts that `applyEffects` issues that abort through `Ops`. The stub (`tests/fly_bsp_stub.cpp`) increments `abort_calls` and sets `stopped`. It cannot block, keep a PIO queue, or drop the next move. The parent of `b0beb9e` would still have passed `OVR2`.

At HEAD, `homing::poll` uses `travelAt` on the search and abort uses `forceStopAndNewPosition(0)`. `guard_endstop`, `send_position`, and `jog` still call `currentPosition`.

### 4.3 DIAG latch lifetime

`66e3c84` stopped `write_sgthrs` from clearing DIAG and added `OVR1` in that commit. `5c9f32b` changed `homing.cpp` from `diag_take` to `diag_pending` and added `OVR8`, which feeds `diag_pending` from the test. `c5dc342` added the one-shot window clear in `homing::poll` only. `3a07c01` rewrote `OVR8` so the test itself calls `ops.diag_clear` at `t >= 1020` (`tests/test_homing_overrun.cpp` 207–208). The production clear is `homing.cpp` 541–544. Deleting those lines leaves `OVR8` green. The stub latch is a bool the test sets and clears. It has no clear-on-read GPIO timing.

### 4.4 StallGuard formula churn

`1e9e8a5` added the Measure/Adjust loop and `tests/test_homing_calibrate.cpp` together. `75799b4` changed `adjust_sgthrs` to `min(sg_thr, sg_min) - band/8` and changed `HC10` from `sgthrs_cur == 50` to `== 49` in the same commit. `78c446e`, `3c26b5b`, and `80e9c10` added `tests/fixtures/homing/current/*.csv`. The replay asserts `next <= reg`, `next >= 1`, and termination, and skips a missing file. `HC5` recomputes a 10% band in the test. `TRACE` and `TRACE-PRE` divide the last CSV travel by 3200 and do not call `homing_core`. `TRACE-10X` matches the abandoned free-mean threshold to the November recordings, then injects the recorded accept. The fixtures record the rig that was just tuned. No pre-existing oracle failed on the parent of `75799b4`.

### 4.5 Span sequence

`21a9800` through `b91b62f` change `span_measure.cpp` and `tests/test_span_measure.cpp` together: direction, reverse pre-down, a calibrated final home, a 100 mm margin, then exactly `s_half_steps`. `span sequence height` asserts `height == n_steps / 2`. The parent of each commit would not have failed the assertion that commit rewrote. `a56188c` and `7f31361` added `span home config` and `span final full home` with the fix. The latter fills `PhaseInput` itself and starts neither a span nor a CAN home.

`e073d69` changed the fast-move speed only in `span_measure_bsp.cpp`, which converts `fast_speed_mm_s` with the axis Q16 steps/mm and floors at 1000 Hz. The PC double stores `fast_speed_hz = 10000`, and `tests/test_span_measure.cpp` asserts that constant.

### 4.6 UART reply-start window

`120ec36` replaced the 64-bit falling-edge search. `0c2c65c` restored it after the bench failed. `79cff29` and `6a5a8a3` moved the window again. `6f46bab` added `drain_reply`. `690f47f` reverted it the same day. None of those commits touch a test. `uart_sim` starts the reply at `request_end + send_delay * bit_cycles` (`tests/uart_sim.cpp` 343–352), a clean falling edge inside both a two-bit window and a 64-bit window, so `TW1`–`TW7` accept either `wait_start`. `sim_wait_start` in `tests/test_uart_sim.cpp` is a private copy of the 64-bit loop, not `tmc_wire::wait_start`.

At HEAD both bytes use `64u * 4u` sample steps (`lib/tmc_wire/src/tmc_wire.cpp` 160–162). The comment above that line says a later byte needs a two-bit window. The bench rejected the narrow window (`0c2c65c`). This list does not narrow it again. It makes the measured 64-bit window the named contract and makes the comment tell the truth. `854a013` added `TW8` (a reply 0–5% slow) in the fixing commit. The default sim reply is 3% fast, so the older tests never saw the slow stop bit.

## 5. False confidence

| Test | File | What it actually checks |
|------|------|-------------------------|
| `OVR1` | `test_homing_overrun.cpp` | `write_sgthrs` leaves the stub latch set. `homing::poll` is not run. |
| `OVR2` | `test_homing_overrun.cpp` | The core requests abort and position 0. The stub cannot freeze or drop the following move. |
| `OVR3` | `test_homing_overrun.cpp` | The test arms the stub mid-read. It does not ack the GPIO IRQ the way `diag_latch::poll` does. |
| `OVR8` | `test_homing_overrun.cpp` | The test calls `diag_clear` at 1020 ms. The comment in the test calls that the glue. |
| `R2` | `test_homing_phase.cpp` | `diagForEval(false, false)` returns `Continue`. No write runs. |
| `TRACE`, `TRACE-PRE` | `test_homing_trace.cpp` | Last CSV travel divided by 3200 in the test. `homing_core` is not called. |
| `TRACE-10X` | `test_homing_repeatability.cpp` | The free-mean threshold matches a recorded `thr`, then that travel is injected as DIAG. |
| captured SG replay | `test_homing_replay.cpp` | `next <= reg` and termination. A missing fixture is skipped. `HC10` expects `49`, the constant `75799b4` wrote. |
| `span sequence height` | `test_span_measure.cpp` | The drop ends at `n_steps / 2`. |
| `span final full home` | `test_homing_overrun.cpp` | A DIAG the test plants is accepted. Span start and CAN home are not run. |
| `TIMING` | `test_homing_timing.cpp` | A spreadsheet (`kRefreshUs = 3700`) exceeds 70% busy. `homing.cpp` is not the subject. |
| `R7-S5`, `R8-W4` | `test_ota_core.cpp`, `test_workflow.cpp` | `SS_RELEASE` occurs in the panel ini, `esp32gui/include/release_gate.h`, and `release.yml`. |
| `TW1` | `test_tmc_wire.cpp` | An on-time reply inside 64 bit-times decodes. The reverted windows decoded it too. |

## 6. Closed decisions for the work below

**One loop, host-tested.** The orchestration in §4.1 moves into a new `lib/fly_loop`. `fly_node` stays the pure planners. `main.cpp` adapts CAN, `millis`, the DIAG latch, the stepper, the UART, and `Serial`. A test double that reimplements `loop()` is forbidden. The host calls the same `poll`.

**Pacing stays in `main.cpp`.** The 250 µs / 1 ms `delay` is hardware pacing. `fly_loop` returns which subsystems are due. It does not sleep.

**Do not snapshot today's SGTHRS byte or today's span margins.** `HC10` and `span sequence height` were updated in the commit that changed the formula. New tests assert invariants that survive the next calibration edit: a pre-window edge is discarded by production code, accept does not read a suspending position, a span final home and a CAN home enter the same phase machine, a supply loss disables the axes.

**Do not narrow the UART window.** Both bytes stay at 64 bit-times until a bench capture shows a two-bit later-byte search succeeds. The defect to fix on the host is the comment that describes a window the code does not use, and the sim that cannot tell the two windows apart.

**The panel compile-out stays.** `esp32gui/include/release_gate.h` and `R7-S5` keep rejecting `SS_BENCH_CONSOLE` together with `SS_RELEASE` on the panel. The panel bench console embeds a loader and a Fly image. That is a different hazard. The Fly image is the one that changes: production contains the bench code, silent until a USB line arms it.

**Do not flash** except from `doc/todo/rp2040-e12-bench.md`, and only when a person asks.

---

## 7. Where the steps went

The steps are the files `doc/todo/rp2040-e*.md`. The number in the filename is the order. This report does not repeat them.


## 8. Residual risk until the gate file is checked

Until `doc/todo/rp2040-e11-gate.md` is done, the following still run only on the bench: `main.cpp` `setup`, `loop`, `handle_frame`, `guard_endstop`, `apply_stop`; `homing.cpp` `poll`, `applyResult`, `serviceSearchSg`, `beginAxis`; `fly_bsp_hw.cpp` `op_stepper_abort`, `op_stepper_set_position`, `op_stepper_position`; `stepper_axes.cpp` `currentPosition`, `abortAll`, `begin`, `timedChunk`; `span_measure_bsp.cpp` `op_homing_defaults`, `op_homing_start`, `op_move`; `bsp_rp2040.cpp` `rp_wait16` and the GPIO IRQ ops. `tmc_wire::read_reply` does run on the host, against a reply the sim starts on time, inside the 64-bit window both bytes still use.

Parents of the commits that changed no test were not rebuilt for this audit. "Those trees stayed green" is inferred from the diffs.
