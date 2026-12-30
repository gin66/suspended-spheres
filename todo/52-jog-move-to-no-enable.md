# 52 — UP/DOWN jog and move-to never enable the driver output

Status: fixed on host (30 Dec 2026) — red host repros FR8/FT7 failed
against the current code, the fix lands the enable on the Jog/MoveTo
frame effect, the full suite is green (697 tests). Awaiting the bench
re-test on v0.1.113 (fresh node boot, no HOME, no MOTOR_ENABLE: a
single-axis jog moves; an unready driver is never enabled).

Group: motion-safety (FR-MOT-017 single-motor exception)

## Observed

- A single-motor UP/DOWN jog on an axis that was never homed or explicitly
  enabled in this node session does not move, while the fly console echoes
  `command: UP mask=0x02 steps=-50930 hz=509` and the node's position
  counter advances. Long-press UP and long-press DOWN behave the same.
- `stepper_axes::begin()` disables every axis output at boot
  (`disableOutputs()`, `setAutoEnable(false)` — "a suspended ball is held by
  current, not by a brake"). The Jog/MoveTo path never re-enables:
  `handleJog`/`handleMoveTo` call `bsp.stepper_start` ->
  `stepper_axes::move` -> `FastAccelStepper::move()`, which has no enable
  gate and returns MOVE_OK. The TMC2209 power stage stays off: the state
  machine runs, the counter counts, the ball hangs.
- HOME and HOME x2 auto-enable (the homing enable effect), and the sine path
  enables its axis (`sine.cpp` `set_axis_enabled`), and playback moves axes —
  only the manual jog/move-to path omits it. The panel's UP/DOWN
  (`commission_test_motor`) sends the command directly, with no
  MOTOR_ENABLE in front.

## Impact

- FR-MOT-017: "a manual command to a single motor (jog or move-to) runs as
  requested" — it does not run. todo/40's acceptance ("a jog or move-to of
  one motor runs as requested" with no range) fails on HW.
- The silent no-op is worse than a refusal: the console echo and the
  position counter say the move happened.

## Next step

1. Host repro on the production loop, red against the current code: a Jog
   frame to a disabled axis enables that axis's output before the move
   starts; same for MoveTo. The enable keeps the driver-ready interlock
   (never enable an unready driver, as the EnableAxes effect does).
2. Fix: enable the masked axes on the Jog/MoveTo frame effect — node-side,
   like HOME and sine. Operator decision 30 Dec: "HOME and HOME X2 - both
   auto enable. So UP/DOWN makes sense to auto enable, too."
3. Bench: after the fix, a fresh node boot plus a single-motor jog on a
   no-range axis moves as requested (supervised).

## Acceptance

- Node boot, no HOME, no MOTOR_ENABLE: a single-axis UP/DOWN jog moves the
  axis (the no-range manual exception actually runs).
- The enable never fires for an unready driver.
- The host repro is red against the tree before the fix.

## References

- `doc/system_requirements.md` FR-MOT-017.
- `lib/fly_loop/src/fly_iterate.cpp` handleJog/handleMoveTo, EnableAxes
  interlock.
- `rp2040/src/hw_untested/stepper_axes.cpp` begin()/move().
- `lib/sine/src/sine.cpp` set_axis_enabled (the existing precedent).
- todo/40 (the acceptance this blocks).