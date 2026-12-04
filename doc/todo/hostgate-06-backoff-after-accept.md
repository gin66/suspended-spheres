# The accept path stops, zeroes, then backs off

Three earlier failures are call sequences in the policy, already described
in `doc/rp2040_audit.md`:

- `b0beb9e` called `getCurrentPosition` inside the abort and the axis froze
- `703bf78` used `forceStopAndNewPosition` and the backoff was dropped
- `89cb74f` skipped the stop

- [ ] After accept, `homing::poll` issues, in order: stop-now, set position
      0, then the backoff `stepper_start` once the driver reports stopped
      and the current restore has finished. It does not call
      `stepper_position` while the search move is active.
- [ ] The host stub records the call list. The test fails if position is
      read during the search, if the backoff start is missing, or if a
      second abort is issued for the same accept.
- [ ] Drive one recorded clean trace
      (`tests/fixtures/homing/repeatability/ax2_run01.csv`) through
      `homing::poll` with the level raised at the travel where that file's
      SG collapses. The stub's commanded steps at abort match that
      collapse, not a later sample.

Done when each of the three sequences above fails this test if put back
into `homing::poll`.
