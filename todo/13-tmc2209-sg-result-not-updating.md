# SG_RESULT looks stale/frozen while moving

Status: open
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
