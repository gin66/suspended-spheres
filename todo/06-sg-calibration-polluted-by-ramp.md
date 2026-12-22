# Free-band calibration polluted by ramp/decel SG dips

Status: open
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

- Measure-phase logs show SG dipping to 0–4 during the acceleration
  ramp (e.g. `sg_min=18 sg_max=248` by t≈1000), while the Search SG
  sits at a stable, high band (224–274 > thr=180).
- The adjust loop only moves the threshold by ~2 per iteration
  (thr: 180 → 178), so it cannot bridge a free band whose minimum is
  near zero.

## Hypothesis

The core's SG-band accumulation should exclude ramp/decel samples, but
the logged sg_min/sg_max include every raw read — or the adjust step is
too small when `band` spans 0–270. Also unclear whether the low SG values
at acceleration are physical StallGuard behaviour or an artifact of a stale register.

## Next step

Check how pollMeasure builds sg_min/sg_max (band_open gating, ramp/decel
blanking) vs how homing.cpp accumulates sg_min/sg_max for the log, and
decide whether adjust should start from a blanked minimum.
