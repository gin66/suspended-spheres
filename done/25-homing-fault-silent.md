# Homing faults are silent on the console

Status: closed as outdated — code + host test landed 27 Dec (HC-CTRL19,
fault line emitted); the original failure was the todo/24 UART write issue,
now fixed. Operator: outdated; no further work.

## Fix (implemented 2026-12-27)

`applyResult()` emits
`home: tmc%u@%u fault=<reason>` on the `r.faulted` branch (before the
homed-bit clear), so every fault path — the refused-write Mode fault, the
StopWait DRV_STATUS driver fault, the applyEffects current/SG-threshold
faults — reaches the log. Host test HC-CTRL19 refuses `set_spread_cycle`,
runs the home, and asserts `state == Fault` plus a `fault=mode` line in the
captured log. 645 tests green; `fly_micro4` and `fly_micro4_katapult` build.

## Verification after the next flash

Re-run `tools/home_cycle_test.py`; a repeat of the 27 Dec failure now prints
`home: tmc0@0 fault=mode` (or the applicable reason) at the moment of the
fault instead of 120 s of silence.

Group: homing-observability (same family as todo/09, todo/14)

## Observed

`tools/home_cycle_test.py` runs on 27 Dec aborted twice with
"home timed out after 120s (accept=None)" — run 1 axis 1, run 2 axis 0
(`doc/bench/home_cycle_reverify_20261227.log`,
`doc/bench/home_cycle_reverify_run2_20261227.log`). The serial log shows a
healthy measure phase, then `phase=retract`, then nothing for 120 s.

The controller had faulted: `home status` right after the abort reported
`state=fault … reason=mode`. `start()`/`beginAxis()` clear `c.reason`, so the
fault was set by that very home: `startSearch`'s `setSpreadCycleRetry` failed
3× (GCONF write + readback) → `FaultReason::Mode`. The underlying write
failure is todo/24; this todo is the observability gap that made it an opaque
timeout.

## Why it is silent

- `phaseName()` returns nullptr for `Phase::Fault`, so the phase-transition
  line in `homing::poll()` does not fire.
- The `r.faulted` branch of `applyResult()` sets `c.reason`, clears
  `homed_mask`/`pending_mask` and the axis — but emits no line.
- Only `home status … reason=<x>` reveals the fault; a bench script or a CAN
  operator sees a home that never completes.

## Fix sketch (done — see above)

- Emit the fault in `applyResult()` (critical, so it survives a full TX):
  `home: tmc%u@%u fault=<reason> phase=%s`, and/or name `Fault` in
  `phaseName()`.
- Host test: a HC-CTRL case that forces a refused `set_spread_cycle` (stub)
  and asserts the fault line reaches the log capture — the current stub log
  capture already exists for HC17/HC18.

## Next step

- Add the fault line + host test; re-run `home_cycle_test.py` and confirm a
  repeat of the todo/01 failure now prints a fault line instead of timing out.