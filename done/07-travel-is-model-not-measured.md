# Logged travel is model-derived, not measured position

Status: decided (documented 24 Dec - observability kept, no auto-fault;
re-verified 28 Dec on v0.1.105)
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

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, decision above stands:

- Observability is in the shipped log: `pos=` (executed position, read once
  per 500 ms line via `stepper_position`, homing.cpp) prints next to the
  modelled `travel=`; today's traces (todo02/todo03/home_cycle_v01105)
  show both columns.
- The claimed fault paths are in code: one DRV_STATUS read at StopWait
  entry (`(drv & 0xF) != 0` -> DriverFault, homing.cpp), and every phase is
  bounded by the finite-move cap plus timeout (TravelLimit/Timeout,
  homing_core.cpp).
- Step-counter integrity: home_cycle_v01105 (today, same board) verifies
  every down-move by polling `pos` until it equals the commanded position
  exactly - 40/40 homes landed exact, zero rejects/aborts/faults. No
  divergence evidence.
- The decision is reinforced by today's traces: in a healthy Measure the
  model `travel=` leads the actual `pos=` by ~120 steps in the first 500 ms
  window (AX0: Δtravel=750 vs Δpos=631; AX1: 753 vs 632 — ramp/start
  offset) and converges to <10 steps by phase end (AX0 7, AX1 9); Search
  tracks within ~20 steps throughout (Retract/Crawl/Backoff are silent —
  phase transitions print per todo/14; the `t=` lines are Search/Measure
  only). (The `t=` lines' `pos=` is the real
  read; the accept line's `pos=` is the commanded `accept_position`.) A
  naive pos-vs-travel mismatch fault would false-trip on that transient —
  exactly the risk the decision cites. Keep the revisit clause: only
  persistent divergence without a DIAG event reopens this.
