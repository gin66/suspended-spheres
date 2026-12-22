# DIAG jumper init check via register 0x06 pin read

Status: open
Group: sg-diag (SG_RESULT + DIAG observability)

## Feature request

1. Read pin values via register `0x06` and output them via serial.
2. During init, check whether the DIAG jumper is mounted:
   - Find a way to provoke `DIAG=1` and then reset it back to 0, in order
     to check that the DIAG path works end-to-end.
   - If the jumper is not mounted (or the check fails), this is a major
     issue: inform via serial and on the ESP32 as verbal info.
   - Alternative to consider for seeing whether the TMC is driving the DIAG
     line: enable GPIO pull-up / pull-down and observe the resulting level.

## Acceptance

- Serial output shows pin values read via `0x06`.
- Init performs the DIAG jumper check (provoke 1, reset to 0).
- A missing/unmounted jumper or a failed check is reported as a major
  issue via serial and verbally on the ESP32.

## Open

- How to provoke `DIAG=1` and reset it back to 0 during init.
- Whether GPIO pull-up / pull-down can be used to tell whether the TMC is
  driving the DIAG line.
