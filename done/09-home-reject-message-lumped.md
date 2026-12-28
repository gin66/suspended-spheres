# "rejected (busy, not ready, or axis running)" is one combined message

Status: resolved (code 24 Dec; split message confirmed on HW 28 Dec, v0.1.105)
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

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- Gate recording: `homing::start` stores `StartReject::{Busy, InvalidMask,
  NotReady,Running}` + `startRejectAxis()` (homing.cpp); the enum is
  `lib/homing/include/homing.h`.
- Bench console prints the split messages (bench_console.cpp: "home:
  rejected (busy)" / "(axis N not ready)" / "(axis N running)" / "(invalid
  axis mask)"); the CAN/panel path (fly_iterate.cpp handleHome) prints the
  same with the mask.
- `beginAxis` names and skips (not faults) an axis that became unready or
  busy between queue and run; the queue continues.
- Host tests assert every gate variant (test_homing_controller.cpp:
  NotReady+axis, Running, InvalidMask, None); 656/656 pass.
- HW confirmation on v0.1.105: the 28-Dec cancel-then-restart repro
  (doc/bench/todo03_cancel_restart_20261228.log) printed
  `home: rejected (busy)` for a redundant start while a home ran — the
  lumped wording is gone on the bench.
