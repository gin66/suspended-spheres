# Logged travel is model-derived, not measured position

Status: open
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

When the motor visibly stops ("drivers off") or only goes down, `travel=`
keeps increasing at ~2004 steps/s per 500 ms log interval regardless.
The homing poll uses `travelAt(elapsed_ms, speed_hz, accel)` — a
kinematic model of the commanded move (homing.cpp comment: "the executed position is not read every poll").

## Consequence

Logs can look like a long healthy search while the axis is stationary.
It also hides missed steps: if FastAccelStepper stops at a cap, faults,
or the driver drops out of StealthChop (drivers off), nothing in `home:` lines says so.

## Next step

Decide whether the log should print actual stepper position
(`stepper_axes::currentPosition`) alongside model travel, and whether a mismatch between the two should raise NoProgress instead of running to cap.
