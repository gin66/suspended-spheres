# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Calibration-independent homing and span oracles

Gap: `doc/host_testing_lessons.md` §2.5 and §4.2; `doc/rp2040_audit.md`
§4.4/§4.5. The oracle was rewritten in the commit that changed the formula:

- `HC10` asserts `sgthrs_cur == 49`, the constant `75799b4` wrote.
- `span sequence height` asserts `height == n_steps / 2`.
- `TRACE` and `TRACE-PRE` divide a CSV in the test and never call
  `homing_core`.
- `TRACE-10X` fits the abandoned free-mean threshold to the November rig.
- A missing replay fixture is skipped.

- [ ] Replace fixed values with invariants that survive the next calibration:
      a pre-window edge is discarded by production code, an accepted stop
      zeroes the position, the SGTHRS update stays inside the configured band,
      the span drop ends where the phase sequence says, repeats terminate.
- [ ] Make a missing fixture a failure, not a skip.
- [ ] Any constant that remains comes from `doc/bench/` or
      `doc/tmc2209_characterization.md`; cite it beside the assert or in the
      test comment.
- [ ] Name, for each changed oracle, the measured invariant it now asserts and
      why the parent commit would not pass by construction.

Done when no test in `tests/test_homing_*.cpp` or `tests/test_span_measure.cpp`
hard-codes today's tuned value.
