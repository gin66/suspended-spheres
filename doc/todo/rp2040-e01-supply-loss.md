# Supply-loss guard

Contract: `doc/motion_streaming_whitepaper.md` §5.8.2.
Why: `doc/rp2040_audit.md` §4.1.

New library `lib/fly_loop`. Public header, no Arduino, no `Serial`, no GPIO.
`poll` takes an explicit `now_ms` and a facts struct (homing busy, span busy,
playback active, sine active, any axis running, `tmc_ready`, supply-lost
mask, DIAG latch mask, pending frames already unpacked by the caller or raw
bytes plus the existing `motion_core` unpack — pick one and use it for every
later `rp2040-e*.md` file). It returns effects. `main.cpp` is not edited
here except a comment pointing at the new library, and it still owns the
live loop. The first tests fail before the move, then the production
function makes them pass. Add `lib/fly_loop/src/fly_loop.cpp` to the coverage
gate in the same change as the first function.

Done when `./tests/run.sh` exits 0 and `tests/fly_coverage.sh` exits 0.
Do not flash.

- [ ] Add `lib/fly_loop` to `tests/CMakeLists.txt` and to the required list in `tests/fly_coverage.sh` and `doc/host_test_coverage.md`.
- [ ] Failing test, then implementation: a non-zero supply-lost mask, sampled on a 1000 ms cadence, while `tmc_ready` is complete and homing, span, playback, sine, and stepping are all idle, returns disable-all-axes, `tmc_ready` clear, and `MC_STATUS_WAIT_DRIVER`. A second sample in the same lost state emits nothing.
- [ ] Failing test, then implementation: the same mask while any of those activities is busy emits nothing and does not disable.
- [ ] Failing test, then implementation: after a loss, a later sample with a zero mask clears the lost flag and sets `tmc_ready` to 0 so the existing idle retry runs. It does not enable axes.
