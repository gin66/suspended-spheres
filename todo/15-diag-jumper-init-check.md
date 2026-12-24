# DIAG jumper init check via register 0x06 pin read

Status: open (code side implemented 24 Dec; HW verification + ESP32 report pending)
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

## Implementation (24 Dec session)

- IOIN (0x06) cannot show the DIAG pin: it reports the driver's *input*
  pins, DIAG is an output. The end-to-end check therefore forces the
  comparator: `tmc2209::diagPathCheck(axis)` reads IOIN + SG_RESULT, writes
  SGTHRS=255 (trips DIAG for every possible SG_RESULT), reads the live GPIO
  level, restores the saved threshold and requires the level to follow
  `SG_RESULT <= 2*SGTHRS`. Per-axis result on serial, sticky fault mask via
  `tmc2209::diagPathFaultMask()`.
- Hooks: reported once per boot from `rt_tmc_begin` once all drivers are
  ready (`main.cpp`), and on demand via the bench console `diag path`
  (refused while homing owns SGTHRS). IOIN is printed per axis with the
  result, satisfying the register-read acceptance item.
- Host test TM21 pins both outcomes against the UART sim (SG_RESULT 60
  passes, 200 fails with the restored level held high).
- Open: (a) bench confirmation of the baked-in assumption that the comparator
  evaluates at standstill (SG_RESULT holds); a healthy board failing `forced`
  means pin/wiring, failing `restored` means the StallGuard path itself.
  (b) The ESP32 verbal/major-issue report needs a CAN/health field and panel
  surface - recorded as follow-up, not guessed here.
