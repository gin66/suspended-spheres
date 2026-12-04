# Replace oracles that restate the code

These call production code and still cannot catch the homing regression.
Rewrite the oracle. Do not delete the production call.

- [ ] `HC10` in `tests/test_homing_calibrate.cpp` asserts `sgthrs_cur == 49`,
      the value the comment derives from the same formula. Assert the
      relations the comment already states: the level steps down, the band
      accumulates, the result stays inside the configured band. No literal
      `49`.
- [ ] `captured SG(travel) replay` in `tests/test_homing_replay.cpp` searches
      the CSV for `sg <= 2 * reg` in the test, then calls
      `adjust_sgthrs`. The trip decision has to be the production function.
- [ ] `TRACE-10X` in `tests/test_homing_repeatability.cpp` injects `diag=true`
      at the manifest accept and computes `N` from the manifest. Feed each
      row's `sg` into the production threshold. A row flagged `run_on` in
      `doc/bench/homing_repeatability/20261122/results.txt` must stay
      classified as run-on. A clean row must not.
- [ ] `SC6` records calls on `ContractDouble`. After `hostgate-12` the accept
      sequence is visible as BSP calls from `homing::poll`. Delete `SC6`
      once that poll test exists. Until then do not add another double.
- [ ] `OVR1`, `OVR3`, and `OVR8` in `tests/test_homing_overrun.cpp` plant
      `latch = true` on the stub. Drive `diag_latch` (`tests/test_diag_latch.cpp`
      already does). A level held high across the window-open clear is an
      input. Planting the boolean is not.

`tests/test_workflow.cpp` (W1–W6) reads `release.yml` as text. Leave it. It
is not evidence about the Fly.

Done when none of the rewritten asserts names a constant that appears only
in the test and the function under test.
