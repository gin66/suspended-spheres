# Replace oracles that restate the code

These call production code and still cannot catch the homing regression.
Rewrite the oracle. Do not delete the production call.

- [x] `HC10` in `tests/test_homing_calibrate.cpp` asserts `sgthrs_cur == 49`,
      the value the comment derives from the same formula. Assert the
      relations the comment already states: the level steps down, the band
      accumulates, the result stays inside the configured band. No literal
      `49`. (99777af)
- [x] `captured SG(travel) replay` in `tests/test_homing_replay.cpp` searches
      the CSV for `sg <= 2 * reg` in the test, then calls
      `adjust_sgthrs`. The trip decision has to be the production function.
      (99777af; the band scan and the homing run both use `sg_trip`.)
- [x] `TRACE-10X` in `tests/test_homing_repeatability.cpp` injects `diag=true`
      at the manifest accept and computes `N` from the manifest. Feed each
      row's `sg` into the production threshold. A row flagged `run_on` in
      `doc/bench/homing_repeatability/20261122/results.txt` must stay
      classified as run-on. A clean row must not.
      (Each row now goes through `sg_trip(sg, thr/2)` and `evaluate`; a
      row-level trip is the accept. When no row crosses, the recorded accept
      is the inter-sample latch and the gap is checked. A constant-false or
      inverted `sg_trip` fails the test.)
- [ ] `SC6` records calls on `ContractDouble`. After `hostgate-12` the accept
      sequence is visible as BSP calls from `homing::poll`. Delete `SC6`
      once that poll test exists. Until then do not add another double.
      **Blocked on hostgate-06/12**: `hostgate-12` owns the accept order
      assertion; leave `SC6` until then.
- [x] `OVR1`, `OVR3`, and `OVR8` in `tests/test_homing_overrun.cpp` plant
      `latch = true` on the stub. Drive `diag_latch` (`tests/test_diag_latch.cpp`
      already does). A level held high across the window-open clear is an
      input. Planting the boolean is not. (The tests drive `stub::diag_edge`
      and read the latch through `Ops`.)

`tests/test_workflow.cpp` (W1–W6) reads `release.yml` as text. Leave it. It
is not evidence about the Fly.

Done when none of the rewritten asserts names a constant that appears only
in the test and the function under test.

## Status — 2026-12-04

Four of the five rewrites are in (`99777af` for HC10 and the replay, this
change for TRACE-10X; OVR1/3/8 already drive `stub::diag_edge`). `SC6`
remains because its replacement is the `hostgate-12` accept-order assertion,
which is not in the suite yet.

TRACE-10X evidence: replacing `sg_trip` with `return false` fails `TRACE-10X`
(`ax0_run01: sg_trip(sg=118, thr=180) = 0`); inverting it fails `HC10` first.
With the production comparator, `./tests/run.sh` passes all 543 tests and the
run-on rows (`ax0_run07`, `ax0_run10`, `ax1_run02`) stay run-on while every
clean row stays within 0.25 turn of its axis mean.
