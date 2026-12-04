# Accept does not suspend the PIO

Contract: `doc/motion_streaming_whitepaper.md` §5.7.
Why: `doc/rp2040_audit.md` §4.2.
Test rule: `doc/motion_streaming_tdd.md` §15.

Model the FastAccelStepper contract as a hardware-boundary double. The
double is not a second homing sequencer.

| Call while a move is active | Result |
|-----------------------------|--------|
| `getCurrentPosition` | The call suspends. A following move is dropped. |
| `forceStopAndNewPosition` | The queue stops. The next `move` is suspended and dropped. |
| `setCurrentPosition` | The command position changes. The next `move` runs. |
| `forceStop` | The queue stops. A following `move` runs. |

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] Put the accept/abort rebase choice in `lib/` (next to the existing abort result in `homing_core`, or in `stepper_core` if it is only a stepper rule). The choice is `setCurrentPosition` of the accepted position, with no `getCurrentPosition` on that path. A test drives the contract double: abort, rebase, backoff move, and the backoff move is issued.
- [ ] The same test fails if the rebase is `forceStopAndNewPosition` or if abort calls `getCurrentPosition`. That is the parent of `b0beb9e` and of `703bf78`.
- [ ] `fly_bsp_hw.cpp` `op_stepper_abort` and `op_stepper_set_position` apply that choice and do not grow a second policy. `homing.cpp` does not call `currentPosition` on the accept path.
- [ ] `guard_endstop`, `send_position`, and `jog` may still read position. Each read is outside a homing accept. Add a one-line comment at each call naming why the PIO is idle or why the read is telemetry. Do not route them through `getCurrentPosition` inside `op_stepper_abort`.
