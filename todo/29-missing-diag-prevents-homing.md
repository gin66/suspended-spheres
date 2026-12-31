# Missing DIAG must prevent homing/motor movement

Status: open (report 28 Dec; HW repro pending)

Group: system-requirements / motion precaution (fly_loop / fly_precaution)

## Observed

The DIAG signal is the driver-fault / StallGuard observability path. If DIAG is missing (not asserted / not present), homing and motor movement are not currently prevented. A missing DIAG must stop the system from homing and from any motor movement.

## Hypotheses

1. The current DIAG handling only acts on an asserted DIAG (latch/held-level trip); a missing/absent DIAG is treated as "no fault".
2. Homing and motion commands are not gated on DIAG presence.

## Next step

- Gate homing and motor movement on DIAG presence: if DIAG is missing, refuse homing and commanded motion (and report the condition).
- Add a host-test plan for the missing-DIAG gate (red → green).
