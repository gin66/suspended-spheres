# One iteration: order and exclusions

Contract: `doc/motion_streaming_whitepaper.md` §5.8.2.
Why: `doc/rp2040_audit.md` §4.1.

Still `fly_loop`. Effects name the subsystem calls. They do not call
`homing::`, `playback::`, or `stepper_axes::`. The test feeds one iteration
and reads the effect list in order.

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] DIAG is considered only when homing is idle, and the guard effect is ordered before playback poll, sine poll, and homing poll. A DIAG mask while homing is busy produces no abort.
- [ ] A guard hit (`fly_safety::guard_on_diag` already decides the mask) returns abort of that mask, stop playback, stop sine, cancel span, invalidate those homes, and `FAULT`. The test asserts that list. Position is not read inside `fly_loop`.
- [ ] `tmc_poll` is absent from the effect list while homing is busy, and present when homing is idle.
- [ ] While `bootloader_pending` is set and `bootloader_step` has not finished, the effect list is only the bootloader step. DIAG, playback, homing, span, and heartbeats are absent.
- [ ] `reinit` returns abort-homing (not cancel), stop all axes, disable all axes, and TMC begin. Node state is `IDLE` when begin reports every driver ready, otherwise `WAIT_DRIVER`.
- [ ] With `board_id < 0`, the effect is heartbeat reset for status, health, and position. Nothing is sent.
- [ ] With `board_id >= 0`, status, health, and position sends follow the existing `fly_node` heartbeat functions. Do not reimplement the cadence. Call it.
- [ ] `derive_node_state` runs after the frame effects of the same iteration. A home that `start` accepted is `HOMING` at the end of the iteration. A home that `start` rejected leaves the previous state. A guard fault is still `FAULT` after derive. Write one test per sentence.
