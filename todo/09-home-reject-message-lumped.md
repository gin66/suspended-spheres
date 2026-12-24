# "rejected (busy, not ready, or axis running)" is one combined message

Status: resolved (code, 24 Dec)
Group: home-all (HOME ALL queue / cancel)

## Observed

Bench/console logs show:

- "home: rejected (busy, not ready, or axis running)"
  — identical wording for three different underlying failures.

## Next step

Distinguish: phase busy vs !driverReady(axis) vs stepper running, and
log which axis failed. See also 03.

## Resolution (24 Dec session)

- `homing::start` records the gate that fired: `StartReject::{Busy,
  InvalidMask,NotReady,Running}` + `startRejectAxis()` (`lib/homing`).
- Bench console: "home: rejected (busy)" / "(axis N not ready)" /
  "(axis N running)" / "(invalid axis mask)" (`bench_console.cpp`).
- CAN/panel path prints the same with the mask (`fly_iterate.cpp`
  handleHome). `beginAxis` skips (not faults) an axis that became unready or
  busy between queue and run, naming the axis, and the queue continues.
