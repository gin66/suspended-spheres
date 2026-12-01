# Fly node — implementation spec

This file is the order of work for the Fly-Micro4 image (`rp2040/`). A wrong
image can drive a sphere into the stop. The work stops when the host coverage
gate is green. Do not flash, upload, or reset a board as part of this work.

The panel (`esp32gui/`), the web viewer, `lib/panel_core`, `lib/net_core`,
`lib/fleet_core`, `lib/pattern_core`, `lib/release_core`, `tools/`, and `wasm/`
are other programs. Leave them untouched.

## Remaining work

Do R1–R7 in order. R8 does not wait on them and can land first. Each item
ends with `./build/motion_core_tests` exiting 0. After item 5,
`tests/fly_coverage.sh` must exit 0 as well. Do not flash.

A heading is a section. A `- [ ]` line is an item. A section is not an item.

### R1. Homing phase moves into `homing_core`

`rp2040/src/hw_untested/homing.cpp` still owns `Phase` and `poll` (PreDown,
Search, RaiseWait, StopWait, Backoff, FaultWait, CancelWait). `startSearch`
still derives the travel cap. `params` still computes `accel_blank_ms`,
`settle_steps`, and `decel_zone_steps`. RaiseWait still adds `step_ma`,
rewrites current, resets the ring, and starts another move. Accept still
aborts the axis and zeroes the position.

Move that sequencer into `lib/homing_core` as pure results the host tests
drive. `hw_untested/homing.cpp` only applies those results through the BSP:
start, stop, abort, set position, enable. `doc/host_test_coverage.md` must
stop saying the phase decisions already live in `homing_core`.

- [x] Pre-down, then search.
- [x] Accept aborts the axis and zeroes the position once.
- [x] RaiseCurrent stops, raises current, resets the ring, and starts one more search.
- [x] Travel, timeout, and no-progress faults do not start a backoff.
- [x] Backoff runs only after restore succeeds.

### R2. A stale DIAG edge must not accept after an `SGTHRS` write

`pollSearch` calls `diag_take` before the roll. On a successful
`SGTHRS` write it then `diag_clear`. The clear does not undo the bool already
stored, and that bool is what `evaluate` sees. A home can accept an edge
latched under the old threshold.

Sample the latch after the roll, the decision, and the write. On a successful
write, clear the latch and do not pass the pre-write edge to `evaluate`. An
edge that arrives during the following `sg_read` is still `DiagAbort`.

- [x] Host test: the latch is set, a bucket roll writes a new `SGTHRS`, and `evaluate` does not Accept on that poll.

### R3. TMC2209 stub on the BSP, and the retry helpers become tested

`setStallGuardRetry`, `setTcoolthrsRetry`, `setCurrentsRetry`,
`setSpreadCycleRetry`, and `restoreNormal` live in
`hw_untested/homing.cpp`. Stall-guard, tcoolthrs, and spread-cycle each try
the matching `tmc2209::` call three times. Current tries ten times. Keep
those counts. `restoreNormal` calls currents, stall guard, tcoolthrs, then
spread-cycle on, and clears `s_saved` only when every one succeeded. A
failed `GCONF` readback must leave `s_saved` set so the next poll can retry.
`startSearch` calls them in a different order: spread-cycle off, currents,
stall guard, then `TCOOLTHRS = 0xFFFFF`. Any of those four failing faults
the search (`mode`, `current`, `sgthrs`, `tcoolthrs`). No host test calls
them, because `tmc2209::` is the wire engine.

The BSP grows one TMC2209 device stub, not a second register file. It is the
same `tests/fly_bsp_stub.cpp` chip, with these operations on `fly_bsp::Ops`
next to `reg_read` / `reg_write`:

| Operation | Contract |
|-----------|----------|
| `set_stall_guard(axis, sgthrs)` | One verified `SGTHRS` write. Updates the shadow only on success. |
| `set_tcoolthrs(axis, value)` | One verified write of `value & 0xFFFFF`. Updates the shadow only on success. |
| `set_currents(axis, run_ma, hold_ma)` | Uses the `tmc_regs` current formula. Verified write. |
| `set_spread_cycle(axis, enable)` | `tmc_regs::write_gconf`. Failure leaves the previous mode. |

Hardware `fly_bsp_hw.cpp` performs each one. The stub uses the existing fault
injection: a dropped write fails that call and does not change the shadow; a
read fault fails `set_spread_cycle` through `write_gconf`. There is still no
pin-level setter and no call into `tmc_uart_bits`.

Move the four retry loops and `restoreNormal` into `lib/homing_core`. They
call the BSP operations above, not `tmc2209::`. Tests:

- [x] First two `set_stall_guard` calls fail, the third stores `sgthrs`. The retry returns true. Call count is 3.
- [x] All three `set_tcoolthrs` calls fail. The retry returns false. The shadow is unchanged. `0xFFFFF` is the value the search writes; a test uses that value.
- [x] The first nine `set_currents` calls fail, the tenth stores the scale. The retry returns true. Call count is 10. An eleventh is not issued.
- [x] `restoreNormal` with all four succeeding calls them in order: currents, stall guard, tcoolthrs, spread-cycle on. It returns true and clears the saved flag.
- [x] Spread-cycle fails on every attempt. The first three succeed. `restoreNormal` returns false, the saved flag stays set, and a second call tries all four again.
- [x] Calling restore when nothing was saved returns false and issues no BSP call.
- [x] `startSearch` order is spread-cycle off, currents, stall guard, `TCOOLTHRS = 0xFFFFF`. A failure at each step faults with `mode`, `current`, `sgthrs`, or `tcoolthrs` and does not call the later operations.

`startSearch` and the stop, fault, and cancel paths call these lib functions.
A failed restore still waits until `kRestoreGiveUpMs` (5000 ms) and then
faults without spinning. Outputs stay enabled during that wait.

### R4. One copy of the register formulas

- [x] Delete the local formulas. The chip is programmed with `tmc_regs`.

`rp2040/src/hw_untested/tmc2209.cpp` still has its own `csFor`,
`currentScale`, `iholdFor`, `chopconfValue`, `mresFor`, `initGconfValue`,
and `stallArmed`. `setCurrents` and `setMicrosteps` call the local copies.
`configureDriver` builds `GCONF` with the local helper. The gated
`tmc_regs` functions are not what the chip receives.

Delete the local formulas. `setCurrents`, `setMicrosteps`, `configureDriver`,
`printRegisters`, and `stallArmed` call `tmc_regs`. The BSP operations in R3
call `tmc_regs` as well. After this, a change to the tested formula is the
value that is written.

### R5. The coverage gate fails closed

- [x] The script exits non-zero when a required file is missing or under 100.0. There is no advisory list.

`tests/fly_coverage.sh` treats `motion_core.cpp`, `tmc_uart_bits.cpp`, and
the three `show_core` units as advisory, and a required file with no
instrumented regions as success. `doc/host_test_coverage.md` records those
libraries below 100% branches and excuses the whole file.

Put every file from §2 on the required list, including the three libraries
above. The script exits non-zero when a required file is missing from the
profile or when either percentage is under 100.0. Do not keep an advisory
list. A line that cannot be covered gets one entry in
`doc/host_test_coverage.md`: file, line, condition, and why. "Pre-existing"
is not a reason. `hw_untested` stays off the gate. `sine.cpp` and
`span_measure.cpp` stay listed as deferred policy.

Run the script. Commit nothing. Leave `build/fly_coverage.txt` as the
evidence of the run; do not hand-write the percentages into the doc.

### R6. DIAG abort checks the rising edge only

- [x] `diagWatchTripped` masks `GPIO_IRQ_EDGE_RISE` only, and the level sentence is deleted.

`diagWatchTripped` treats any bit in `gpio_get_irq_event_mask` as a stall.
`pollDiagLatched` accepts only `GPIO_IRQ_EDGE_RISE`. The comment above the
watch still says a pin level aborts the datagram. Only the rise event is
enabled today, so a steady high pin does not abort. The one call is after
the stop bit, not on every UART sample. That call site is an R8 item.

### R7. Comments that still describe the calibration window

- [x] Rewrite the calibration-window comments in `homing.h` and `homing_core.h`.

`homing.h` still says the 50 mm pre-down and the 40 mm DIAG-free distance
exist so the 30–40 mm calibration window stays clear of the stop.
`homing_core.h` still says `adaptive_sgthrs_free_mean` is the mean measured
over that window. The window is gone. SG is sampled for the whole search.
Rewrite those comments. Keep the c30/c80 note next to `kBucketMs`. Do not
put 78 mm/s into a new comment.

### R8. Wire engine on the shared BSP (done), and what is left

The wire engine no longer lives in `tmc2209.cpp` and the 128-bit capture,
`CaptureTracker` and `decode_reply` are gone.

- `lib/bsp/include/bsp.h` is the one BSP: 16-bit cycle clock, `wait_until16`,
  GPIO drive/read, IRQ save/restore, raw DIAG register access, TMC pin. It is
  header-only: the DIAG watch/latch policy and its state live in the gated
  `lib/diag_latch`, polled by the wire engine through `tmc_wire::Config`.
- `rp2040/src/hw_untested/bsp_rp2040.{h,cpp}` implements it on the RP2040.
- `tests/bsp_pc.cpp` implements it on the PC with virtual time: `wait_until16`
  advances to the deadline and runs the TMC line/DIAG events in between.
- `lib/tmc_wire` is the shared wire engine: request build, one sample per bit
  at `(k + 1.5)` and stop at `9 + 1/8` bit, DIAG once after the stop, and the
  abort turn-around. `tmc2209.cpp` is a thin wrapper.
- `tests/uart_sim.*` models the line with two drivers, the pull-down and a
  fatal collision detector; `tests/test_tmc_wire.cpp` runs the production
  engine on the PC BSP. TW7 issues DIAG at every bit offset and drains virtual
  time to the TMC release before checking the bus.

Done in this change:

- [x] Abort while the TMC is clocking never drives the line. An incomplete
  request may be abandoned (TMC will not answer); a complete request/reply is
  waited out, then the idle-high line is restored.
- [x] Collision is fatal by default in `uart_sim` and names the failing test.
- [x] `read_byte_8n1` is shifts/adds only: no multiply, no `/10`.
- [x] No 64-bit timing in the wire/BSP path.

Remaining:

- [x] Put `lib/tmc_wire/src/tmc_wire.cpp` on the coverage gate and reach
  100 % lines/branches: low stop framing error added (`uart_sim` can drive one
  stop bit low); `wait_start`/abort paths already covered.
- [x] `tests/bsp_pc.cpp::pc_wait16` mirrors the RP2040 `rp_wait16`: a deadline
  at or behind now returns false and does not advance virtual time. BSP1 pins
  the contract.
- [x] Build check `rp2040/check_bsp_ram.py`: the emitted tmc_wire RAM entry
  points must not land in `.text`. The other four names are inline helpers that
  may not be emitted; they are checked when present.
- [ ] Re-measure on the bench with the per-bit reader: turnaround for
  `SENDDELAY` 2 with idle 4, abort/retry, and the slow reply ratio (0.95).
  Hardware task; no board in this session.
- [ ] Close the remaining coverage misses: `show_hbp.cpp` (85/59),
  `motion_core.cpp` (99.5/95.7), `tmc2209.cpp` (100/98.2). `show_node.cpp` and
  `tmc_wire.cpp` are now 100 %.

The baud stays 250 kBaud. Do not flash.

### R9. Extract the remaining testable `hw_untested` code

Rule: `rp2040/src/hw_untested/` holds only the hardware binding (GPIO, PIO,
SIO, systick, USB, watchdog, FastAccelStepper, can2040). Every decision lives
in a gated lib and is 100 % lines/branches. A file whose reason is "Arduino"
or "too hard to test" is a review failure — move the branch.

Inventory of `rp2040/src/hw_untested/`:

| File | What is testable | State |
|------|------------------|-------|
| `status_led.cpp` | pattern table and segment state machine | module in `lib/status_led`; `status_led_bsp.cpp` in hw |
| `span_measure.cpp` | double-home sequencer, turn derivation, timeout | module in `lib/span_measure`; `span_measure_bsp.cpp` in hw |
| `sine.cpp` | argument checks, chunk timing, start/travel validation, waveform | module in `lib/sine`; `sine_bsp.cpp` in hw |
| `playback.cpp` | group/miss bookkeeping, depth, fault mapping | module in `lib/playback`; `playback_bsp.cpp` in hw |
| `can_node.cpp` | frame filter/queue, version/disc stagger, posmap/drum apply | **to move** the decisions to `lib/can_core`; keep the IRQ/PIO binding |
| `main.cpp` | status/health cadence, TMC retry, guard application, boot LED | **to move** to `fly_node`/`lib/fly_loop`; keep `setup`/`loop` wiring |
| `bench_console.cpp` | busy/sine command gating, per-command preconditions | **to move** to `bench_core`; keep `Serial` and the command effects |
| `tmc2209` | device driver: SIO transactions, state shadow, bench tools | moved to `lib/tmc2209`; `rp2040` has no TMC file; policy stays in `tmc_wire`/`tmc_regs`/`tmc_init` |
| `stepper_axes.cpp` | `timedChunk` retry loop | **to move** over a BSP op; keep the FastAccelStepper calls |
| `homing.cpp` | `beginAxis` config derivation, `serviceSearchSg` | **to move** to `homing_core`; keep the BSP effects and prints |
| `katapult_enter.cpp` | — | hardware: flash vector read, watchdog |
| `bsp_rp2040.cpp` | — | hardware: GPIO/systick/IRQ |
| `fly_bsp_hw.cpp` | — | hardware: BSP function-pointer table |
| `tmc2209.cpp` (wire) | — | hardware: GPIO9 SIO datagram, oversampled reply, IRQ |

Done in this change:

- [x] `lib/status_led` module (public API + state) on the gate at 100 %.
- [x] `lib/span_measure` module (public API + state) on the gate at 100 %.
- [x] `lib/sine_core` (bench cosine) on the gate at 100 %.
- [x] `lib/playback` module (public API + state) on the gate at 100 %.
- [x] `status_led_bsp.cpp` and `playback_bsp.cpp` are the only hw files for those modules.

Remaining:

- [x] `lib/can_core`; `can_node.cpp` keeps the can2040/PIO/IRQ binding.
- [x] `fly_node` / `lib/fly_loop`; the pure decisions (status/health,
      heartbeat, stop plan, home-plan overrides, TMC retry gate) are in
      `fly_node`. `main.cpp` keeps the hardware orchestration: frame decode,
      apply to playback/sine/span/homing/steppers, and the TMC bring-up loop.
- [x] `bench_core` command gating; `bench_console.cpp` keeps the effects.
- [x] `stepper_axes` `timedChunk` retry over a BSP op.
- [x] `homing_core` absorbs the `beginAxis` config derivation.
- [x] `homing_core` absorbs the `serviceSearchSg` SGTHRS write application
      (`homing_core::write_sgthrs` does the BSP write and DIAG clear).
- [x] Close the remaining gate misses: `motion_core.cpp`, `show_hbp.cpp`
      and `tmc2209.cpp` (branches). `show_node.cpp` and `tmc_wire.cpp` are
      now 100 % and on the required list. Closed 2026-12-01: edge tests in
      `tests/test_motion_edges.cpp`, the malformed-HBP2 suite in
      `tests/test_show.cpp`, and the best-effort current read in
      `tests/test_tmc2209.cpp`; provably dead defensive branches removed.
      `tests/fly_coverage.sh` exits 0.

### R10. Residual generic code in `hw_untested` (source audit)

Rule is the same as R9: `rp2040/src/hw_untested/` keeps only hardware binding
(GPIO, PIO, SIO, systick, USB, watchdog, FastAccelStepper, can2040, boot ROM).
Every branch below is a pure function of numbers and belongs in a gated lib
with a host test. Process one item at a time; `./build/motion_core_tests` must
exit 0 after each, and `pio run -d rp2040` must still link. Do not flash.

Duplicates first (delete code, reuse the tested core):

- [x] `can_node.h` `is_motion/field/type/window` and the `Type` enum duplicate
      `mc_id_field/mc_id_type/mc_id_window/mc_id_make` and the wire type
      constants. Add the missing `MC_TYPE_*` macros to `motion_core.h`, delete
      the local helpers/enum, and update `can_node.cpp` and `main.cpp`.
- [x] `main.cpp` `move_to` repeats the `target_mm == 0 || > 4000` reject that
      `fly_node::plan_move_to` already enforces; delete the HW-side copy.
- [x] `can_node.cpp` `parse_version` reimplements semver parsing already in
      `release_core` (`rc_semver_parse`); build `mc_version_t` from the tested
      parser and keep only the `SS_FW_VERSION`/`SS_BUILD_ID`/dirty inputs in HW.

Pure policy to lift, each with a host test:

- [x] `main.cpp` status/health builders (`send_status`/`send_health`): valid
      and diag masks, seq wrap, `mc_status_t`/`mc_health_t` assembly. HW keeps
      `analogReadTemp`, the TMC status getters and the send.
- [x] `main.cpp` 1 Hz heartbeat scheduler: status/health phase offsets, drift
      correction, "send on state change". HW supplies `now_ms` and the send.
- [x] `main.cpp` shared STOP / REIDENTIFY ordering (cancel span, cancel home,
      stop playback, stop sine, stop axes, set idle) as one `fly_node` result.
- [x] `can_node.cpp` RX classification/filter (type routing, ASK/ASSIGN,
      POSMAP/DRUM/REIDENTIFY match, motion ownership) as a pure classifier over
      `(id, dlc, data, state)`; the IRQ only queues. Reuse `mc_board_accepts_id`
      where the posmap does not override it.
- [x] `can_node.cpp` `apply_posmap` and `apply_drum` position→field mapping and
      circumference→Q16 as pure helpers; HW keeps `mc_set_axis_*`.
- [x] `can_node.cpp` DISC/VERSION stagger and +1 ms retry as pure scheduling.
- [x] `homing.cpp` `stepsForMm`, `defaultPreDownSteps`, `defaultBackoffSteps`,
      and the `beginAxis` `PhaseConfig` derivation (the `-1` → 50/60/40 mm
      rules and the 20 ms settle blanking) into `homing_core`.
- [x] `homing.cpp` per-axis span store into a pure `homing_core` config store
      (`homing_core::SpanStore`).
- [x] `homing.cpp` SG trace ring (`pushSgLog`/`resetSgLog`/`logPrint`) as a
      pure ring plus CSV formatter behind a sink (`lib/homing_trace`).
- [x] `bench_console.cpp` `homing_locked`/`sine_allows` command gating into
      `bench_core`.
- [x] `bench_console.cpp` `HomeArg` → homing config mapping into `bench_core`
      (`bench_core::home_config` over `homing_core::Config`).
- [x] `bench_console.cpp` line framing/discard into a `bench_core::LineReader`.
- [x] `span_measure_bsp.cpp` report formatting into a shared formatter; HW
      keeps packing and send (`span_measure::format_report`).
- [x] `stepper_axes.cpp` `timedChunk` retry loop over a BSP op; HW keeps the
      FastAccelStepper calls (`stepper_core::run`).

### R11. BSP purity and firmware-package state (audit 2026-12-01)

Source: `doc/audit.md`. Rule (binding under R9/R10): the BSP owns registers and
low-level drivers only and holds no mutable state; every *decision* lives in a
gated lib with a host test, while `hw_untested/` may keep thin wiring/state.
Process one item at a time; `./build/motion_core_tests` exits 0 after each,
`pio run -d rp2040` still links. Do not flash.

Resolve the rule first, because Finding 2 assumes one reading of it:

- [x] Reconcile §2 of the audit with `doc/`. R9 permits node-wiring state but
      forbids a decision branch in `hw_untested`; record that as binding in
      `doc/audit.md` §8. Finding 2 is therefore permitted wiring, not a move.

The one clear violation (Finding 1):

- [x] Move the DIAG watch/latch state out of module scope into the gated
      `lib/diag_latch` with explicit `State&` parameters. `lib/bsp` is now
      header-only; `tmc2209` owns the state and `tmc_wire::Config` polls it.
- [x] Keep the latch contract green: `DIAG1`–`DIAG5` prove a latched trip
      survives re-arming and only an explicit take clears it.

Firmware-package state (Finding 2), permitted wiring under R9. Confirmed on
2026-12-01 that each holder's decisions route through the gated helpers; the
remaining branches are hardware adapters, wire guards, state bookkeeping, or
prints (see `doc/audit.md` §9):

- [x] `stepper_axes.cpp`: `engine`, `axes[4]`, `s_enabled[4]`.
- [x] `homing.cpp`: `s_config`, `s_pending_mask`, `s_axis`, `s_homed_mask`,
      the SG stats, `s_phase`, `s_ring`, `s_sg_log`, `s_written_sgthrs`.
- [x] `can_node.cpp`: the CAN queues/counters, `board_id`, the pending
      disc/reident/version and posmap/drum state, `own_version`.
- [x] `main.cpp`: `s_node_state`, `s_tmc_ready`, `s_tmc_retry`,
      `s_boot_done`, `s_bootloader_pending`, `s_boot_start_ms`,
      `s_status_beat`, `s_health_beat`, `s_health_seq`.
- [x] `bench_console.cpp`: `s_move_accel[4]`, `s_line`, `s_quiet`,
      `s_reinit_requested`.

Close the audit record:

- [x] Finding 4 confirmed no-action (the duplicate helpers call the tested
      cores).
- [x] Re-run `./build/motion_core_tests` (463 pass) and add
      `lib/diag_latch/src/diag_latch.cpp` to the gate at 100.00 % lines /
      branches and to `doc/host_test_coverage.md`; evidence folded into
      `doc/audit.md` §9.
- [x] Firmware links (`pio run -d rp2040`) and the BSP RAM check passes with
      `diag_latch::poll` required in RAM. Do not flash as part of this item.
- [x] `tests/fly_coverage.sh` is clean: the R10 branch misses in
      `motion_core.cpp`, `show_hbp.cpp` and `tmc2209.cpp` are closed, so the
      whole gate is green (all required units 100.00 % lines and branches).

## 0. Facts the code must keep

### 0.1 What 10 ms and 1 s are

Homing runs at `speed_hz = 2000` µstep/s and 16 µstep (200 full steps per
revolution). One full step is 16 µsteps and takes 8 ms. Ten milliseconds is:

| Quantity | Value |
|----------|------:|
| Microsteps | 20 |
| Full steps | 1.25 |
| Full-step periods | 1.25 (the ripple repeats every 8 ms) |

Thread length uses `steps/mm = 200 × microsteps / C`. At 2000 µstep/s and
16 µstep that is `0.625 × C` mm/s, so 10 ms moves `0.00625 × C` millimetres.

| Spool | C (mm) | Speed | Distance in 10 ms | Distance of one full step |
|-------|-------:|------:|------------------:|--------------------------:|
| AX0, the small spool (c30) | 30 | 18.75 mm/s | 0.1875 mm | 0.15 mm |
| Target spool (c80) | 80 | 50 mm/s | 0.50 mm | 0.40 mm |

`homing.h` says `78 mm/s`. That figure is `0.625 × 124.8 mm`, the old 40 mm
diameter drum. AX0 is the c30 spool. The largest spool this ring is sized for
is the c80. Do not put 78, 125.7, or π×40 into the ring, the tests, or a
comment you add.

A 10 ms bucket does not smooth the 8 ms full-step ripple. The deadband in
§5 does that. Do not widen the bucket to “fix” the ripple.

### 0.2 The ring is 1 s, the bucket is 10 ms

`10 × 100 = 1000`. One hundred buckets of 10 ms are one second.

- [x] `kBucketMs = 10`
- [x] `kRingBuckets = 100`
- [x] A static assert checks `kBucketMs * kRingBuckets == 1000`
- [x] The open bucket collects samples for 10 ms, stores one average, then advances
- [x] The threshold reads the completed bucket that is 1 s old
- [x] The open bucket and the newest completed buckets are not the threshold

### 0.3 DIAG is the latched rising edge

StallGuard pulses DIAG. A level sample misses the pulse, and a pin that stays
high is not a new stall.

The only legal observation is the RP2040 IO bank rising-edge latch
(`gpio_get_irq_event_mask`, bit `GPIO_IRQ_EDGE_RISE`), or the sticky flag the
firmware stores when it accepts that latch. `gpio_get` and `digitalRead` of a
DIAG pin are forbidden in every file, including logs, the health frame, the
bench `diag` command, and `printDriver`.

- [x] `hw_untested/homing.cpp` `pollSearch` takes the latch. It does not `digitalRead` the DIAG pin.
- [x] `hw_untested/main.cpp` `send_health` fills `diag_mask` from the sticky bit.
- [x] `hw_untested/bench_console.cpp` `command_diag` prints the sticky bit.
- [x] `hw_untested/tmc2209.cpp` `printDriver` prints the sticky bit.
- [x] `hw_untested/tmc2209.cpp` `diagWatchTripped` masks `GPIO_IRQ_EDGE_RISE` only. Any bit in the event mask still aborts, and the comment still says a pin level aborts. That is R6.

`takeDiagEvents()` already takes the rising-edge latch and sets the sticky
`diag_event` bit. Homing and the runtime endstop guard are the consumers.
`send_health` and the bench print read the sticky bit. They must not call
`takeDiagEvents` (that would steal the edge) and must not read the pin.

A high pin with no latched rising edge does not abort a transfer and does not
accept a home. A latch that is set aborts even after the pin has gone low.

### 0.4 Writes are the lower risk, reads are the higher risk

A TMC write has no reply. `IFCNT` advancing by 1 means the driver accepted one
write. It does not mean the bits are the bits we sent. `GCONF` is readable,
so those bits are checked with mask `0x1C7`. `CHOPCONF` reads fail about 7 of
8 times while the motor steps, and SG reads fail a large fraction of the time
while stepping. A failed or corrupt read is the common fault. A dropped write
is the uncommon one.

Consequences, all tested:

- [x] A failed read is not `SG_RESULT = 0`, not a stall, and not a reason to write the register again
- [x] A read that fails does not enter the SG bucket
- [x] `SGTHRS` is not rewritten because its readback failed
- [x] The stub’s normal fault tests drop or corrupt reads. A dropped write is a separate, rare test. Do not make a 50 % write-failure rate the world the homing tests run in

### 0.5 `evaluate` is the 8-parameter function

- [x] `homing_core.h` and `homing_core.cpp` declare and define `evaluate` with the same 8 parameters. Callers in `tests/test_homing_core.cpp`, `tests/test_homing_repeatability.cpp`, and `hw_untested/homing.cpp` use that declaration.
- [x] `sg` and `sg_valid` are not parameters. `SgState`, `sgReset`, `sgPush`, `sgThreshold`, `State::sg`, and `Params::sg_ref_delay_steps` / `sg_factor_q8` are gone. Do not add `sg` or `sg_valid` to the header.
- [x] The whitepaper names `evaluate`. It does not name `homing_core::step`.

### 0.6 Behaviour that already exists — do not write it again

- `adaptive_sgthrs_free_mean`: DIAG fires at `SG_RESULT <= 2 × SGTHRS`. The
  register value is `(free_mean + 2) / 4`, clamped to 0…255, and 0 when
  `free_mean < 4`. Tests HC22 pin 226→57, 180→45, 103→26, 4→1, 3→0, 0→0.
  The ring uses this function. Do not invent a second scale factor.
- `setSpreadCycle` writes `GCONF` and reads it back with mask `0x1C7`.
  Homing already selects StealthChop for the search and SpreadCycle afterwards.
- `writeAddressRegVerified` tries 3 times. Each try reads `IFCNT`, writes,
  reads `IFCNT`, and succeeds only when the unsigned 8-bit delta is 1.
- [x] `applyConfig` is deleted. `tmc_regs::write_verified` is the one verify path. Do not add a second one.
- [x] The moving SG read aborts when DIAG trips (`stop_on_diag`). The pin-level half is gone (§0.3). Init and every read that is not the moving SG read pass `stop_on_diag = false` and run to completion.
- Bootstrap `SGTHRS` is 90, from `homing.h`, until the ring has a 1 s sample
  and §5 writes a replacement. 90 stays as that initial value. It is not
  rewritten at the start of the search.

## 1. Two board packages, one interface

Policy includes one header and nothing from the Pico SDK, Arduino,
FastAccelStepper, or `hardware/gpio.h`.

```
lib/fly_bsp/include/fly_bsp.h     the struct of operations below
lib/tmc_regs/                     register formulas and write_verified; on the coverage gate
lib/fly_safety/                   guard_on_diag and bootloader_step; on the coverage gate
lib/bench_core/                  bench line parser; on the coverage gate
tests/fly_bsp_stub.cpp            host implementation, covered by the gate
rp2040/src/hw_untested/           every remaining Fly source, absent from the gate
    fly_bsp_hw.cpp                GPIO, SIO, UART1 RX if used, systick, PIO, CAN, USB, watchdog
    main.cpp                      thin wiring only: construct the hardware BSP and call lib
```

There is no `rp2040/src/app_tested/`.

- [x] No `.cpp` under `rp2040/src/` sits outside `hw_untested/`. The thin `main` lives inside `hw_untested/` and is listed in `doc/host_test_coverage.md`.

§2 is the rule that decides this. A branch that decides motion, current, a register value, or a phase stays in a lib.

`tmc_uart_bits` stays the datagram codec (CRC, encode, sample decode). Do not
add register formulas to it. Those formulas move to a new gated lib,
`lib/tmc_regs`: `mresFor`, `csFor`, `currentScale`, `iholdFor`,
`chopconfValue`, the `GCONF` mask `0x1C7` and the pure `GCONF` bit checks,
and `stallArmed` as a pure function of the status fields it already reads
(`drv_status`, `sgthrs`, `tstep`, `tcoolthrs`). The live status shadow stays
beside the chip code. `homing_core` does not take these either.

`fly_bsp.h` is a plain struct of function pointers plus a `void* ctx`. No
virtual classes, no templates. The stub and the hardware file each fill one
struct. The BSP moves one register transaction. It does not move UART bytes.
The 3-attempt `IFCNT` loop is not a BSP operation. §4 owns it.

`enum class SgRead : uint8_t { Ok, ReadFail, DiagAbort }` lives in `fly_bsp.h`.
`sg_read` returns `SgRead`. `reg_read` and `reg_write` return `bool`.

| Operation | Contract |
|-----------|----------|
| `diag_pending(axis)` | 1 when the rising-edge latch for that axis is set. Does not clear it. No pin level exists in this API. |
| `diag_take(axis)` | Returns and clears that latch into the sticky bit. |
| `diag_sticky(axis)` | The sticky bit. Health and the bench print use only this. |
| `diag_clear(axis)` | Drops latch and sticky. Used after a threshold write, as the firmware does today. |
| `sg_read(axis, stop_on_diag, uint16_t* sg)` | Returns `SgRead`. See §3. |
| `reg_write(axis, reg, value)` | One register write. No retry, no `IFCNT` read, no byte buffer. Returns false when the stub drops it. |
| `reg_read(axis, reg, uint32_t* value)` | One register read. Returns false and leaves `*value` unchanged on failure. |
| `stepper_start / stepper_stop / stepper_abort / stepper_stopped` | The homing phases call these. The hardware side is FastAccelStepper. The stub records the calls and advances a scripted position. |
| `drivers_enable(bool)` | One bank call, the same shape as `stepper_axes::setEnabled`. Not per axis. The bootloader test counts this single call. |
| `request_bootloader_reset()` | The stub records the call and does not reset the process. Hardware calls `katapult_enter::request`. |
| `now_ms()` | The ring and the phases take time from here. The stub advances it. Hardware passes `millis()`. |

Add an operation only when a moved branch needs it. Do not copy
`tmc2209.h` into the struct.

### Where each current file ends

- [x] `homing.cpp` phase, blanking, current escalation, travel cap, and accept move into `lib/homing_core`. `evaluate` and the SG ring are there. Do not start a second state machine. That is R1.
- [x] `homing.cpp` calls `stepper_axes` and `tmc2209` through `fly_bsp`. `digitalRead` of DIAG is gone. The retry helpers are `homing_core` on the BSP. That was R3.
- [x] `mresFor`, current scale, `stallArmed`, and the `GCONF` bit checks live only in `lib/tmc_regs`. `tmc2209.cpp` programs the chip through them. That was R4.
- [x] The 3-attempt `IFCNT` loop and delta check are `tmc_regs::write_verified`. `writeAddressRegVerified` calls it. It calls `reg_write` / `reg_read`.
- [x] The post-write `GCONF` readback, mask `0x1C7`, is `tmc_regs::write_gconf`. It calls `write_verified`, then one `reg_read`.
- [x] The SIO bit loop, systick, pad setup and IRQ-mask programming are `rp2040/src/hw_untested/bsp_rp2040.{h,cpp}` behind `lib/bsp/include/bsp.h`; the datagram/byte loop is `lib/tmc_wire` (shared, host-tested).
- [x] `guard_endstop` and the bootloader order are `lib/fly_safety` (`guard_on_diag`, `bootloader_step`). `hw_untested/main.cpp` calls them.
- [x] `setup` / `loop` wiring is `hw_untested/main.cpp`, listed in the coverage doc.
- [x] The bench line parse and the checks on the parsed fields are `lib/bench_core`. It returns a command struct. No `Serial`, no GPIO, no boot ROM.
- [x] USB read, prints, `reset_usb_boot`, and the code that performs a parsed command are `hw_untested/bench_console.cpp`.
- [x] “Stop, wait until stopped, disable, then reset” is `bootloader_step`. The watchdog register write is `hw_untested`.
- [x] `can_node.cpp`, `stepper_axes.cpp`, and `status_led.cpp` are under `hw_untested`. Frame encode/decode stays in `motion_core` / `show_core`.
- [x] `sine.cpp` and `span_measure.cpp` are under `hw_untested/` and listed in `doc/host_test_coverage.md` as deferred policy. Do not create `lib/motion_plan`. Do not convert the sine `float` math to integer. Do not fold the span sequencer into `homing_core`.
- [x] `playback.cpp` is under `hw_untested`. Show decisions live in `show_core`. This file is the stepper and CAN binding.
- [x] `board_pins.h` is pin numbers, with no functions and no coverage line. It is included from `hw_untested` only.

`hw_untested/` is allowed to contain the wire engine, the register writes
that touch the chip, the thin wiring, and the two deferred files
`sine.cpp` and `span_measure.cpp`. It is not allowed to contain the SG ring,
the deadband, the homing phase, the endstop decision, the bootloader order,
or the bench parser. A new decision added to `sine.cpp` or `span_measure.cpp`
in this change is a review failure.

## 2. Coverage gate (Fly image only)

The gate measures every translation unit compiled into the host test binary
from this list:

- `lib/motion_core/src/motion_core.cpp`
- `lib/homing_core/src/homing_core.cpp`
- `lib/tmc_uart_bits/src/tmc_uart_bits.cpp`
- `lib/tmc_regs/src/tmc_regs.cpp`
- `lib/diag_latch/src/diag_latch.cpp`
- `lib/fly_safety/src/fly_safety.cpp`
- `lib/bench_core/src/bench_core.cpp`
- `lib/fly_node/src/fly_node.cpp`
- `lib/can_core/src/can_core.cpp`
- `lib/homing_trace/src/homing_trace.cpp`
- `lib/stepper_core/src/stepper_core.cpp`
- `lib/show_core/src/show_hbp.cpp`
- `lib/show_core/src/show_miss.cpp`
- `lib/show_core/src/show_node.cpp`
- `lib/fly_bsp` sources, if any code lives there beyond the header
- `tests/fly_bsp_stub.cpp`
- every new policy `.cpp` this work adds under `lib/`

`rp2040/src/hw_untested/**` is the only Fly source that is absent from that
binary. `doc/host_test_coverage.md` lists each of those files on one line:
path, and the reason it touches a pad, PIO, the USB peripheral, or the
watchdog. A file whose reason is “Arduino” or “too hard to test” is a review
failure. Move the branch out.

Tooling on this Mac is Clang source-based coverage (`-fprofile-instr-generate
-fcoverage-mapping`), then `llvm-profdata merge` and `llvm-cov report`.
`tests/fly_coverage.sh` builds with that flag, runs `motion_core_tests`, and
exits non-zero unless every gated file reports 100.0 for lines and 100.0 for
branches. The script writes `build/fly_coverage.txt`. Do not commit a
hand-written report.

A line or a branch below 100 has an entry in `doc/host_test_coverage.md`:
file, line, the condition, and why no test can reach it. “Defensive” and
“hardware” are not reasons for code that sits in `lib/`. There is no such
entry today, and the expected result of this work is an empty exception list.

Run the gate after every step below. `./build/motion_core_tests` exiting 0 is
necessary and is not the coverage evidence.

## 3. TMC stub

`tests/fly_bsp_stub.cpp` is a register file for the four TMC2209 UART node
addresses (one per axis, 0..3), plus the DIAG latches. "Four addresses" means
those four nodes, not four registers. Each node holds the registers listed
below.

The stub is a plain register file. It does not call `tmc_uart_bits`. The
codec stays covered by its own host tests. The only code that turns a
register operation into UART bytes is `hw_untested`, which calls
`tmc_uart_bits` on the way to the pin. `write_verified` calls `reg_read` and
`reg_write` directly. A test observes the stub by counting those calls and by
reading the stored register. There is no byte buffer at this boundary.

Registers the tests need: `GCONF`, `IFCNT`, `IHOLD_IRUN`, `TCOOLTHRS`,
`SGTHRS`, `CHOPCONF`, `SG_RESULT`, `DRV_STATUS`. `IFCNT` is an 8-bit counter
that wraps. `SG_RESULT` is scripted by the test (a sequence or a constant),
not computed from a motor model.

`sg_read(axis, stop_on_diag, &sg)`:

| Condition | Result |
|-----------|--------|
| Test armed a read fault for this call | `ReadFail`. `*sg` unchanged. Latch unchanged. |
| Test armed a corrupt read | `Ok` and a wrong value. Counts as a successful sample only if the test asked for that; the homing tests use faults that return `ReadFail`, so a corrupt value cannot silently become a bucket sample unless a test asks for it. |
| `stop_on_diag` is true and that axis’s rising-edge latch is set at entry or becomes set before the scripted reply completes | `DiagAbort`. `*sg` unchanged. The latch stays pending so `diag_take` still reports it. |
| `stop_on_diag` is false | The latch is ignored. The read completes. |
| Otherwise | `Ok` and the scripted `SG_RESULT`. |

`reg_write` is one register transaction. The stub applies the fault to that one call.
`tmc_regs::write_verified` is what the tests call. It performs the 3-attempt
loop: `reg_read(IFCNT)`, `reg_write`, `reg_read(IFCNT)`, success only when the
unsigned 8-bit delta is 1.

| One raw `reg_write` | What the stub does | What `write_verified` sees |
|---------------------|--------------------|----------------------------|
| Dropped write (rare test) | `IFCNT` unchanged, call returns false | 3 attempts, then false |
| Corrupt write (rare test) | `IFCNT` advances by 1, stored bits differ | the following `GCONF` readback fails the mask |
| Normal | `IFCNT` advances by 1, stored bits match | true on the first attempt |

Read faults are the default injection (`fail_read_every = 2` in the fault
test). Write faults default to off. One test drops a single write and expects
3 attempts then failure. One test corrupts a `GCONF` write, expects the
readback mask `0x1C7` to fail, and expects no fourth algorithm to “fix” it by
writing a different register.

The stub has no function that sets a pin level. Adding one is a review failure.

The tests set the latch through `stub_diag_edge(axis)`. That sets the
rising-edge latch only. It does not create a pin level, and there is still no
getter for one.

`sg_read` supports the latch becoming set during the call. `stub_diag_edge`
before the call covers "set at entry". `stub_arm_diag_during_sg_read(axis)`
arms the next `sg_read`: the latch is clear when the call starts, and the stub
sets it after the request is accepted and before `*sg` would be stored. With
`stop_on_diag` true that call returns `DiagAbort` and leaves `*sg` unchanged.
With `stop_on_diag` false the same arm leaves the latch pending and the read
still returns `Ok`. The hardware bit loop polls the latch between bits; the
stub has no bits, and this arm is the whole of "becomes set before the reply
completes".

## 4. One verify path

The host-tested write is `tmc_regs::write_verified`, the 3-attempt `IFCNT`
sequence now in `writeAddressRegVerified`. The loop, the delta check, and the
counters live in that function. `hw_untested` performs one register transaction when `reg_write` or `reg_read`
is called, and that is where the bytes are encoded. §3's fault tests call
`write_verified` and count the stub's `reg_read` / `reg_write` calls.
`reg_write_verified` is not a BSP operation.

`tmc_regs::write_gconf` is the post-write readback. It calls `write_verified`,
then one `reg_read` of `GCONF`, and compares mask `0x1C7`. A failed readback
is `ReadFailed`. It does not issue another write beyond the attempts inside
`write_verified`. `CHOPCONF` is not read back while the axis is moving; the
shadow written by the verified write remains the record, which is what
`configureDriver` does today.

`SGTHRS` uses the same verified write. §5 decides whether to call it.

## 5. SG ring and the one threshold write

New code in `lib/homing_core`, with its own types. Do not add parameters to
`evaluate`.

```
kBucketMs      = 10
kRingBuckets   = 100
kSgthrsDeadband = 4          // absolute difference of the SGTHRS byte
```

`SgRing` holds 100 completed-bucket averages, the open-bucket sum and count,
the open-bucket start time, the head index, and how many buckets have been
completed (saturates at 100).

`sg_ring_sample(ring, sg, now_ms)` records one successful read into the open
bucket. Callers do not call it on `ReadFail` or `DiagAbort`.

`sg_ring_roll(ring, now_ms)` closes the open bucket when
`now_ms - start >= 10`. The stored value is the integer average
`(sum + count/2) / count`. A bucket with zero samples copies the previous
average (hold) once a bucket has already been completed. One call closes
every bucket whose window has ended, including a
time jump of several buckets. A jumped bucket with no samples holds. The
return value is how many buckets were stored (0 when nothing closed).

There is no open bucket until the first `sg_ring_sample`. The constructor
does not set a start time of 0. Roll before that first sample returns 0 and
stores nothing. The first sample sets `bucket_start_ms` to that sample's
`now_ms` and counts as one sample in a 10 ms window that starts then. A late
first sample does not join a window that began at 0, and it does not backfill
the gap. After at least one bucket has been completed, an empty window holds
the previous average and does advance. "The first empty bucket stores nothing
and does not advance" means only this not-yet-started state.

The search poll orders the calls like this:

- [x] `closed = sg_ring_roll(now_ms)`
- [x] If `closed > 0` and `sg_ring_delayed` returns a value, call `sgthrs_decision` once. A roll that closes several buckets still makes one decision, against the delayed value after the roll.
- [x] If this poll has an `SgRead::Ok` sample, `sg_ring_sample`.

`sg_ring_delayed` staying true across the polls inside one bucket is not a reason to decide again. A Write candidate therefore cannot fire on every pass. Test 2 depends on roll-before-sample: the sample at t = 10 is rolled into bucket 1, not averaged into bucket 0.

`sg_ring_delayed(ring, &sg)` returns false until 100 buckets have been
completed. It then returns the bucket at `(head - 100) mod 100`. That is the
oldest completed bucket. With a 10 ms bucket it started 1000 ms before the
newest completed bucket ended, and it ended 990 ms before that newest bucket.
Implement the formula. The older sentence "ended 1000 ms before" was loose.
It does not return the open bucket.

`sgthrs_decision(written, delayed_sg)`:

- [x] `candidate = adaptive_sgthrs_free_mean(delayed_sg)`
- [x] If `candidate == 0`, return Hold (the existing function’s “mean too small” result). Do not write 0 over the bootstrap.
- [x] If `abs(candidate - written) <= 4`, return Hold.
- [x] Otherwise return Write(candidate).

`<= 4` covers a change of 1, 2, or 4. A change of 5 writes. The comparison is
on the `SGTHRS` byte, not on the raw `SG_RESULT`. Because the byte is
`mean/4`, four counts of `SGTHRS` are sixteen counts of `SG_RESULT`.

The search calls `tmc_regs::write_verified` only when that once-per-roll
decision returns Write. After a successful write it sets `written` to the
candidate and clears the DIAG latch (the firmware already does this so edges
from the old threshold do not accept). A failed write leaves `written`
unchanged. The next poll inside the same bucket does not try again. The next
roll decides again from whatever `sg_ring_delayed` returns then. A failed
readback does not change `written`.

Expected shape of a home: zero `SGTHRS` writes until the ring has 1 s of
buckets, then one write when the candidate first differs from 90 by more than
4, then no further writes while the delayed average stays inside the deadband.
That is the “ideally once”. A second write is legal only for a move larger
than 4 and must have a test that shows the move.

- [x] `cal_start_steps`, `cal_end_steps`, and `monitor_sg` are gone from `homing::Config`. The bench `home` `[mon]` argument is gone. Do not put those knobs back.

`SG_RESULT` is read for the whole search so the ring stays full. Every
successful sample also goes into the existing diagnostic trace (`pushSgLog`,
`kSgLogSize` 10000, already a wrapping buffer). Do not grow that buffer and
do not change `kSgSampleMs`. A 10 ms bucket with no sample holds. The accept
is still the DIAG latch (or `DiagAbort` of the SG read, which is the same
latch). The software compare does not accept a home by itself. `evaluate`
keeps the blanking rules it has today (acceleration ramp, deceleration tail,
minimum travel).

`MC_HOME_FLAG_MONITOR_SG` stays in `motion_core` and the panel keeps sending
it. The node ignores the bit. Do not edit `esp32gui/`, `test_payloads.cpp`,
or the flag's pack/unpack. `span_measure` stops setting `monitor_sg` because
the field is gone. The trace is always recorded.

### Tests that must exist, with these numbers

Time is the stub’s `now_ms`. Speed and spool do not appear inside the ring;
§0.1 is why the constants are 10 and 100, and a comment next to the constants
cites the c30 and c80 rows.

- [x] `kBucketMs * kRingBuckets == 1000`.
- [x] Samples at t = 0 (SG 220) and t = 9 (SG 200) average to 210 in bucket 0. A sample at t = 10 starts bucket 1.
- [x] One hundred completed buckets of 220. `sg_ring_delayed` returns 220. `adaptive_sgthrs_free_mean(220)` is 55. `written` is 90. Decision is Write(55). One verified write. The next fifty buckets of 220 produce Hold. Write count stays 1.
- [x] From written 55, candidates 57, 59, and 51 are Hold. Candidate 50 is Write(50).
- [x] After the ring is full of 220, the open bucket receives SG 2. `sg_ring_delayed` stays 220. No write.
- [x] A `ReadFail` between two samples does not change the sum or the count.
- [x] A `DiagAbort` does not change the sum or the count. `diag_take` on that axis still returns the edge. The phase accepts, subject to the blanking `evaluate` already implements.
- [x] An empty 10 ms bucket copies the previous average. It does not store 0.
- [x] At 99 completed buckets, `sg_ring_delayed` is false and the write count is 0. `written` is still 90.
- [x] A scripted read fault on every second SG read still fills the ring from the successful reads. It does not write `SGTHRS` early and does not write it twice.
- [x] Three direct `sgthrs_decision` calls, not three consecutive 10 ms buckets. The delayed value does not change on the next bucket; it changes when the test supplies a new `delayed_sg`. Start with `written = 90`. First call, `delayed_sg = 220`, candidate `(220+2)/4 = 55`, Write. The stub drops every `reg_write` (`IFCNT` unchanged), `write_verified` returns false after 3 attempts, `written` stays 90. Second call, `delayed_sg = 358`, candidate `(358+2)/4 = 90`, `abs(90-90) = 0`, Hold, and the `reg_write` count stays 3. Third call, `delayed_sg = 200`, candidate `(200+2)/4 = 50`, `abs(50-90) = 40`, Write, and one more 3-attempt sequence runs.
- [x] `stop_on_diag == false` with the latch set completes the read and does not return `DiagAbort`.
- [x] `stop_on_diag == true` with the latch set returns `DiagAbort` and does not report a numeric SG.

`test_homing_repeatability.cpp` keeps calling the 8-parameter `evaluate`.
Do not thread the ring through those trace replays in this change; the ring
has the tests above. The trace replay stays a DIAG-accept test.

## 6. DIAG abort is hardware-untested and stub-tested

The bit loop (or the UART RX path in §7) lives in `hw_untested`. Between units
of work it polls `diag_pending` for the armed axis. On a rising-edge latch it
stops the transfer and returns `DiagAbort`. It does not read the pin.

The host never runs that loop. The stub’s `sg_read` implements the same return
codes, and tests 7, 12, and 13 are the evidence. `doc/host_test_coverage.md`
names the hardware file and says the cycle timing cannot run on the host; the
abort contract is the stub.

## 7. Wire engine — do not change it in this work

GPIO9 is the single half-duplex `PDN_UART` wire for all four drivers. It is
UART1 RX. It is not a UART TX pin. The RP2040 UART has no single-wire mode.
Both PIO blocks are already allocated (CAN and four step generators). The
request bytes therefore cannot be handed to the UART peripheral on GPIO9.

What is possible later, inside `hw_untested` only, with no policy change and
no pin change:

- Drive the request with SIO, as today
- Switch GPIO9 to UART1 RX and let the UART peripheral take the reply
- On `DiagAbort`, disable that UART and drop the partial reply

PWM on GPIO9 (PWM slice 4, channel B) produces a repeating pulse. It does not
produce a UART frame and it does not decode one. Do not implement a PWM UART.

Do not move the wire to GPIO8 (status LED, UART1 TX), GPIO4 (CAN RX), or
GPIO20 (heater).

The stub has no baud, no pin function, and no PWM. Switching the hardware
receiver is a later change that must pass the same §3 tests.

## 8. Endstop guard and bootloader (same gate)

`guard_endstop` today stops playback, sine, and span measure, invalidates
home, and sets `FAULTED`. It does not stop the steppers. `loop` calls it only
when `homing::busy()` is false, so homing keeps the latch.

`fly_safety::guard_on_diag` is a pure function. It is not a set of callbacks
and it does not grow the BSP with playback, sine, or span operations. Inputs
are the latch mask and the mask of axes that are running. It returns:

| Field | Meaning |
|-------|---------|
| `abort_mask` | Running axes whose latch is set. The wiring calls `stepper_abort` for each bit. Position stays where the stub left it. |
| `invalidate_mask` | Same axes. The wiring clears those homed bits. |
| `stop_generators` | True when `abort_mask` is non-zero. The wiring then calls `playback::stop`, `sine::stop`, and `span_measure::cancel`. |
| `fault` | True in that same case. The wiring sets `MC_STATUS_FAULT`. |

An event on an axis that is not running produces an empty action. The host
test checks the struct. It does not link playback or sine. The wiring that
applies the struct is the straight-line code in `hw_untested/main.cpp`.

`bootloader_step` is also pure. The BSP operations it is written against are
`stepper_stop`, `stepper_stopped`, `drivers_enable`, and
`request_bootloader_reset`. One poll:

- [x] If any axis is not stopped, call `stepper_stop` for those still moving. Do not call `drivers_enable` or `request_bootloader_reset`.
- [x] If every axis reports stopped, call `drivers_enable(false)` and then `request_bootloader_reset()` in that same poll. Hardware does not come back from the reset, so the two calls cannot be split across polls. The stub returns from both, and the test checks that enable was recorded before the reset.

The test feeds `stepper_stopped == false` for several polls and sees no
disable and no reset. The watchdog write stays inside the hardware
`request_bootloader_reset`. The host never resets.

## 9. Order of work

These are review checkpoints on the working tree, not permission to commit.
Commit only when the user asks. Do not run `pio run -t upload`, `picotool`,
or any flash or reset.

`pio run -d rp2040` with no upload target is allowed from step 1 onward. It
is a compile check of the firmware link, including `homing_core`. It is not
evidence of coverage.

Each step builds `./build/motion_core_tests` to exit 0 before the next step.
Once `tests/fly_coverage.sh` exists, that script is the bar.

- [x] Make `evaluate`’s declaration and definition the same 8-parameter function. Delete `SgState`, `sgReset`, `sgPush`, `sgThreshold`, `State::sg`, and `Params::sg_ref_delay_steps` / `sg_factor_q8`. No test calls them. Fix the whitepaper sentence. Do not change homing behaviour.
- [x] Add `lib/fly_bsp/include/fly_bsp.h` and `tests/fly_bsp_stub.cpp` with the fault model. Tests §3 and the write/read cases. No firmware change yet.
- [x] Add the SG ring and `sgthrs_decision` plus the tests in §5. No firmware change yet.
- [x] Move the homing phase onto the BSP. That is R1. `hw_untested` holds the current bit-bang.
- [x] Move the guard and the bootloader order onto the BSP.
- [x] Delete the five DIAG pin reads in §0.3. The bit-bang polls the latch only. `diagWatchTripped` still accepts any event bit: that is R6.
- [x] Add `tests/fly_coverage.sh` and `doc/host_test_coverage.md`.
- [ ] Close every miss on the gated files, or record a line-level justification that survives review. The script fails closed (R5 done); the remaining misses are `motion_core.cpp`, `show_hbp.cpp`, and `tmc2209.cpp` branches. `show_node.cpp` and `tmc_wire.cpp` are done.
- [x] R1–R7 are done. The remaining work is the R8 list above plus the coverage misses; the evidence is the script’s exit code and `build/fly_coverage.txt`. Do not flash.

## 10. Review failures

A review rejects the change when any of these are true:

- A DIAG pin is read with `gpio_get` or `digitalRead`
- `evaluate` gained `sg` or `sg_valid` parameters
- `SgState`, `sgReset`, `sgPush`, or `sgThreshold` remain
- `cal_start_steps`, `cal_end_steps`, `monitor_sg`, or the bench `home` `[mon]` argument remain
- `MC_HOME_FLAG_MONITOR_SG` or the panel pack path was edited
- A `lib/motion_plan` was added, or sine `float` math was rewritten
- The bench parser lives in `hw_untested`, or `lib/bench_core` calls `Serial` or the boot ROM
- `guard_on_diag` takes callbacks, or playback/sine/span were added to the BSP
- `drivers_enable` is per axis, or the bootloader disables before every axis reports stopped
- A second threshold formula sits beside `adaptive_sgthrs_free_mean`
- `SGTHRS` is written from the open bucket, from a bucket younger than 1 s, or for a byte change of 1, 2, or 4
- A failed SG read becomes 0 in the ring
- The stub can set a pin level (`stub_diag_edge` and `stub_arm_diag_during_sg_read` are the latch API and stay)
- The BSP exposes a verified write, or the 3-attempt loop lives in `hw_untested`
- The stub calls `tmc_uart_bits` or exposes a byte buffer
- `sgthrs_decision` runs more than once for a single `sg_ring_roll` call
- Guard or bootloader policy lives outside `lib/fly_safety`
- The `GCONF` mask readback lives outside `tmc_regs::write_gconf`
- `applyConfig` and `write_verified` both still decide retries
- Register formulas were added to `tmc_uart_bits`
- A `.cpp` remains directly under `rp2040/src/` rather than under `hw_untested/`
- Policy code includes Arduino, the Pico SDK, or FastAccelStepper
- A decision branch lives in `hw_untested`
- The coverage script is missing, or a gated file is under 100 % with no line-level entry
- The panel, the web app, or a non-Fly lib was edited
- A board was flashed
- The ring comment or a test uses 78 mm/s or a 125.7 mm circumference
- A PWM UART, or a UART transmitter on GPIO9, was added
- R8 changed the baud, edited `bb_tx_read`, or taught the stub to paint samples

## 11. Not this change

Recorded so they are not mistaken for part of the gate and not deleted as
forgotten:

- `HOME_SETTLE_MS` and `settle_ms` are still 10 s. The 1 s SG delay is a different constant.
- Retract geometry in the firmware comments is still r = 50 mm, b = 60 mm.
- The bootloader and guard fixes of §8 are in this change. Cosmetic bench text is not, except removing the DIAG pin reads.
- `printDriver` / `command_status` do not print the microstep shadow. `microsteps()` already tracks it. A later bench change can print it.
- `mc_bus_load_percent_with_overhead` still adds the fixed SYNC/ACK/stuffing estimate. The per-group miss report is not in that formula yet (`motion_core.h` says so).
- There is no CAL frame. Drum circumference is `MC_PARAM_DRUM`. Span is the span report. Do not invent a CAL frame.
- Panel UI, fleet home buttons, and the stress script stay as they are.
