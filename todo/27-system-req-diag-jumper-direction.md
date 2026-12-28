# system_requirements.md: DIAG jumper detection + stepper direction/polarity switch

Status: open (report 28 Dec; HW repro pending)

Group: system-requirements (system_requirements.md)

## Observed

- system_requirements.md does not specify detection of a missing/bad DIAG jumper connection.
- The possibility to switch the direction/polarity of a stepper for UP direction is not specified.

## Hypotheses

1. The DIAG jumper is a physical/wiring component; its presence/absence is not verified at power-up.
2. The stepper direction/polarity (which way UP is driven) is hard-coded and not switchable.

## Next step

- Add a requirement to system_requirements.md for DIAG jumper detection (missing/bad connection).
- Add a requirement to system_requirements.md for switching the stepper direction/polarity for UP direction.
