# Logged travel is model-derived, not measured position

Status: decided (documented 24 Dec - observability kept, no auto-fault)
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

## Decision (24 Dec session)

- Observability: the log line prints the executed position (`pos=`, read once
  per 500 ms line via `stepper_position`) next to the modelled `travel=`; a
  flat `pos=` under a rising `travel=` is now visible in the trace, which was
  the report's actual complaint.
- No mismatch fault is added. In this open-loop architecture the step counter
  is the Pico's own step generation: it diverges from the model only if the
  step generator itself stops. Every realistic stall mode is already covered
  by a dedicated path - a mechanical jam raises StallGuard/DIAG, a driver
  drop is caught by the DRV_STATUS check at StopWait entry and the held-DIAG/
  thermal policy - and every phase is bounded by the finite-move cap plus
  timeout (TravelLimit/Timeout), so a stationary axis ends the search
  bounded, not open-ended.
- A position-based auto-fault would risk halting healthy homes on a glitchy
  read for a failure class the caps already bound. Revisit only on bench
  evidence of divergence without a DIAG event.
