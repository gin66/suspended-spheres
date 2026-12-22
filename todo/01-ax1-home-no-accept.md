# AX1 home runs long with no accept while AX0 accepts

Status: open
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

Bench run, `home 1`:

- Measure: SG climbs through ~160–194 and levels off (thr=180).
- Search then runs to `travel=10000`, t≈5500 ms, with no accept.
- SG in Search stays at or above the threshold (194 > thr=180), so no DIAG accept ever fires.

The same board's `home 0` accepts normally in this range. AX1 needs a specific
explanation — stalled endstop detection, wrong direction to the stop,
SG_RESULT not updating in StealthChop at this speed/current (300 mA), or the
TSTEP window disarming StallGuard.

## Next step

Reproduce with `status 1` / register dumps during the Search: confirm
StealthChop is active (`drv=0x… stealth=`), `sgthrs`, TSTEP vs
TCOOLTHRS, and whether SG_RESULT updates at all while the axis is moving.
