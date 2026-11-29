# Open tasks

Consolidated from the previous `doc/todo.md` (show-path work plan) and
`doc/todo_bench.md` (bench TODO). Only open work remains here; completed
items stay in git history. Tick an item only after the host tests (and the
bench evidence, where it applies) pass.

## Motion safety and bootloader entry

- [ ] DIAG handling differs by context. Homing is expected: accept, read the
      commanded position before zeroing (the second accept of a double home is
      the full excursion `N` because the first home zeroed the stop), stop
      immediately and zero. A non-homing hit is an error even though the
      per-axis DIAG pins identify the driver: the assertion is not proof the
      axis reached the top, so emergency-stop (not decelerated), set FAULT,
      keep the commanded position, and invalidate the home reference so a
      re-home is required. Production motion reads no UART implicitly
      (`poll` drives only the explicit `mon`); homing reads SG_RESULT only in
      the 30..40 mm calibration window unless the HOME monitor flag (or the
      bench `mon` argument) asks for the full trace. Bench evidence still
      open.
- [ ] Before any `jump` / `ENTER_BOOTLOADER` reset, bring every axis to a
      decelerated stop, wait until the axes are actually standstill, then
      disable the drivers, and only then request Katapult. Applies to the
      panel `jump <board>` path and the fleet upgrade path. Today the handler
      disables the drivers immediately after `stepper_axes::stopAll()`
      (`rp2040/src/main.cpp` enter-bootloader branch).

## Homing and fleet

- [ ] All-board home feature: every assigned board homes in parallel; on each
      board AXIS 0…3 are homed one at a time; each axis result is reported
      back to the ESP32.
- [ ] GUI for the all-board home: one view of all 30 boards with four small
      per-axis flags — green = done, red = failed, yellow = homing in
      progress, blue = not homed, gray = not assigned.
- [ ] Home geometry: retract `r = 50 mm` before the search and pull back
      `b = 60 mm` from the endstop; require `b > r` so a reversed
      (double-home) pre-retract cannot press into the stop. The old `b > 2r`
      was over-conservative: the reversed pre-down moves toward the stop by
      `r` only. `r` must also cover the 30..40 mm SG calibration window when
      the ball starts at the top. Confirm the 10 mm margin on the bench.
- [ ] Reduce the endstop hold from 10 s to 1 s: `HOME_SETTLE_MS` in
      `tools/bench_cosine_test.py`, the `settle_ms` argument the bench scripts
      pass to `home`, and the `homing::Config::settle_ms` default in
      `rp2040/src/homing.h`. The 10 s hold was for pendulum settle; re-check
      homing repeatability at 1 s and update `doc/bring_up_test_spec.md` if
      accepted.
- [ ] Gate 1 still open: AX1 (c30) needs a stronger thread and a stop that
      does not touch the thread (the thread parted at the stop, where
      `T_stall/r` is ~3.3× the c100 tension). Gate 2 is blocked on a second
      Fly. Scan/stats/moves/run-stop/monitor pass; AX0 (c50) and AX2 (c100)
      home.
- [ ] Execute the stress test plan (`tmc2209_characterization.md` §15): two
      endstop→endstop runs for the span reference, 1 h at max speed, then the
      stop delta. Needs hardware and a
      `doc/bench/tmc2209/<date>-<motor>-stress-01/` record.
- [ ] Top→bottom→top run in one spool direction (top stop → bottom
      turnaround → top stop) to measure `N` rotations, then derive thread
      length `L = N·C/2` and the one-way stroke. Node span field and
      `span <axis> <turns>` exist; the homing cap is `(N + 1) × 3200` steps
      and the timeout is the search time + 10 s. Remaining: the measurement
      run, the panel PARAM/CAL frame, and the UI.

## Panel UI

- [ ] Per-motor drum circumference override control. The API/config exists
      (`drum_override_0p1mm[]`, `config_store_drum_*`); the CONFIG screen only
      edits the global value today.
- [ ] Panel UI shows each motor's endstop-to-endstop rotations/stroke;
      regenerate the host PNGs and keep `layout audit: clean`.

## Motion and chopper (bench)

- [ ] Fleet idle > 1 s: if every stepper has been at standstill for more than
      1 s, switch the chopper to StealthChop for the quiet hold; switch back
      to SpreadCycle before the next move. Needs a shared idle timer and a
      mode policy; never switch while an axis is moving.

## Bench console / firmware visibility

- [ ] Show the current microsteps in `status` from the firmware shadow
      (`tmc2209::microsteps(axis)`), e.g. `micro=4`. CHOPCONF reads fail ~7/8
      on this rig and the `read` table does not decode MRES.
- [ ] Decode MRES in `read <axis>`:
      `microsteps = 256 >> ((CHOPCONF >> 24) & 0xF)` (4 = 16 µstep,
      6 = 4 µstep).
- [ ] Optional: echo the resulting setting in the `micro` command reply.

## Tests and docs

- [ ] CAL decode test (the CAL frame is the last uncovered host test in the
      show-path set).
- [ ] Fold the miss report (~1.3 %) and the CAL cadence (once CAL exists) into
      the whitepaper §3.3/§4.6 bus-budget recomputation. The §4.6 overhead is
      already in `mc_bus_load_percent_with_overhead`.
- [ ] Write the `doc/bench` execution records (stress test, Gate 1/2 runs).

## Resolved before consolidation

- CAN-Katapult is installed on the bench Fly and is what launches the
  application. Confirmed 2026-11-29: the app accepted an enter-bootloader
  request (`jump 0` from the panel console), disabled the drivers, reset into
  Katapult, and stayed on CAN with no USB CDC node. This supersedes the old
  `todo_bench.md` item "CAN Katapult: not installed".
