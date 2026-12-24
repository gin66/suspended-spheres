# Free-band calibration polluted by ramp/decel SG dips

Status: resolved (code, 24 Dec)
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

## Resolution (24 Dec session)

- The calibration band excludes the artifacts: `pollMeasure` accumulates
  `sg_min/sg_max` only inside `bandOpen()` (past the accel blank, before the
  decel tail) and skips sg==0 reads; the same gating feeds the reported
  `bsg=` window in the log line. `adjust_sgthrs` runs on that blanked band.
- The raw `sg_min/sg_max` in the log stay unblanked on purpose (they show
  what the ramp did); the blanked window is `bsg=n:min..max`.
- The "physical or artifact" question is answered in the core header: the
  ramp/decel dips are move artifacts, "measured 0..8 in the Measure's decel
  tail", which is why they are blanked for both trip and band.
- The adjust step is `band/8` of the blanked band in DIAG-level units (floor
  1), so the loop moves by a fraction of the *true* free-band width per
  lower instead of the polluted raw band.
