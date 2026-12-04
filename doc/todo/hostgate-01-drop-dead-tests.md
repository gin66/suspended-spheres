# Delete tests that cannot fail

535 tests are registered (`add_test` under `tests/`). Five cannot fail when
the product changes. Delete them. Do not replace them with another test of
the same shape.

- [ ] Delete `H1` in `tests/test_runner.cpp`. The body returns 0.
- [ ] Delete `TRACE` and `TRACE-PRE` in `tests/test_homing_trace.cpp`. They
      read only the travel column, call `homing_core::evaluate` with `diag`
      forced true, and run the same check on `pre_fix` and `post_fix`. The
      comment says the predicate is data-independent.
- [ ] Delete `POLICY BUSY %` in `tests/test_homing_timing.cpp`. The busy
      percentages are arithmetic on constants in that file. Changing
      `homing.cpp` does not change them.
- [ ] Delete `SC7` in `tests/test_stepper_core.cpp`. `ContractDouble` is
      written to reject `forceStopAndNewPosition`.
- [ ] Delete the `(void)` calls in `cov fasthash` (`tests/test_payloads.cpp`)
      and in `cov steps` (`tests/test_steps.cpp`) that discard
      `mc_fasthash64`, `mc_um_to_steps_axis`, and `mc_steps_to_um_axis`. Keep
      the assertions that check a return code.

The `cov` tests in `tests/test_homing_phase.cpp` stay. They call
`homing_core::stepPhase` and assert the phase. The name is wrong; the
assertions are real. Rename them off the `cov` prefix in the same change.

Done when those five registrations are gone and `./tests/run.sh` still
exits 0 for the tests that remain.
