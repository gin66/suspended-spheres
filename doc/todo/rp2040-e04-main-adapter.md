# `main.cpp` becomes the adapter

Contract: `doc/motion_streaming_whitepaper.md` §5.8.2 and §5.10.
Why: `doc/rp2040_audit.md` §4.1.

`loop()` and `handle_frame` call `fly_loop` and apply the effect list.
Delete the parallel `if` chains. Behaviour on the board stays the same for
this item. Serial text stays where it is until `rp2040-e10-serial-arm.md`.
The `SS_RELEASE` sine stubs stay until that file, and `fly_loop` still emits
stop-sine / poll-sine. The release stubs swallow those effects until that
file removes them. Say that in a comment on the stub so the two-program gap
stays visible.

Done when `./tests/run.sh` exits 0 and `pio run -d rp2040` links. Do not flash.

- [ ] Replace the body of `loop()` and `handle_frame` with: gather facts, `fly_loop::poll`, apply effects. `apply_stop` dies with the move. A `StopPlan` action the applier does not recognise fails the host test in `rp2040-e03-frame-fanout.md`, because the action list is produced and asserted there.
- [ ] `guard_endstop`'s sequence (abort, stop generators, invalidate, `FAULT`) is the poll-order effect list applied here. The only extra line in `main.cpp` is the position read for the log, behind `logs_enabled()`, and it is not on the homing-accept path.
- [ ] `setup()` is unchanged in this item apart from constructing `fly_loop` state. Boot prints stay until `rp2040-e10-serial-arm.md`.
- [ ] `doc/host_test_coverage.md`: `main.cpp`'s reason becomes "CAN poll, `millis`, GPIO DIAG take, stepper and UART calls, USB prints". Delete any sentence that calls the frame fan-out or the VM-loss guard a hardware reason.
- [ ] `pio run -d rp2040` links. Do not flash.
