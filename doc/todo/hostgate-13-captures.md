# Replay the captures through `homing::poll`

The captures are already in the tree. Do not record another one for this
item.

Fixtures: `tests/fixtures/homing/repeatability/` (30 homes) and
`tests/fixtures/homing/current/`. The run-on rows are named in
`doc/bench/homing_repeatability/20261122/results.txt`.

- [ ] A loader reads `traveled,sg` and presents each sample to
      `homing::poll` as the SG result and the commanded travel. Time
      advances by the sample period the file was recorded at.
- [ ] The DIAG level input goes high only when the production threshold
      says the sample is a stall, inside the open window. The test does
      not force `diag=true` at the manifest's accept column.
- [ ] Clean rows abort within one sample of the SG collapse. Run-on rows
      stay run-on: the collapse is late and the test expects that late
      travel, so a change that silently accepts early on those files
      fails too.
- [ ] A missing file fails the test.

Done when `homing::poll` is the function under test for every row, and
`evaluate` is not called directly by this file.
