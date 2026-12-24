# SG_RESULT looks stale/frozen while moving

Status: open (code side done 24 Dec; bench decision pending)
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

- Some homes show SG stuck at exactly one value (e.g. 116) for seconds,
  then a fresh phase shows the band jumping.
- Other runs show SG rising monotonically by ~22 per log interval,
  which is not a plausible physical StallGuard signal.
- SG reads fail intermittently (sg_fail climbing alongside sg_read).

## Hypothesis

StallGuard only updates SG_RESULT in StealthChop, and TSTEP must be
inside the StallGuard window (TCOOLTHRS). With a long 2 m span at
2000 steps/s and slow motion, TSTEP may sit outside the window so SG_RESULT never updates.

## Next step

Use `status <axis>` (once it works) to print DRV_STATUS/TSTEP during a
home; confirm the stallArmed condition in tmc_regs, and decide whether homing speed should be chosen inside a calibrated TSTEP window.

## Code side (24 Dec session)

- `status <axis>` refreshes and prints DRV_STATUS (decoded otpw/ot/s2g/ola/
  olb/stst/stealth), SG_RESULT vs 2*SGTHRS, TSTEP, PWM sums and the STALL/
  DIAG flags (`tmc2209::printDriver`), and the reads are no longer blocked by
  a stale diag-abort flag (todo/10), so the dump works during and after a
  home.
- Remaining is the bench decision the report asks for: whether homing speed
  must sit inside a calibrated TSTEP window for SG_RESULT to update at all
  (StealthChop + TCOOLTHRS). That needs the register dumps during a home
  from `doc/tmc2209_characterization.md`'s harness; no code change until
  then.
