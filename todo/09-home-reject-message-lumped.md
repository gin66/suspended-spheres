# "rejected (busy, not ready, or axis running)" is one combined message

Status: open
Group: home-all (HOME ALL queue / cancel)

## Observed

Bench/console logs show:

- "home: rejected (busy, not ready, or axis running)"
  — identical wording for three different underlying failures.

## Next step

Distinguish: phase busy vs !driverReady(axis) vs stepper running, and
log which axis failed. See also 03.
