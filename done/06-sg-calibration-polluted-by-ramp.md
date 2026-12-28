# Free-band calibration polluted by ramp/decel SG dips

Status: resolved (code 24 Dec; re-verified 28 Dec on v0.1.105)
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

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- `bandOpen()` (homing_core.cpp) opens the band past the accel blank
  (speed*1000/accel + 20 ms) and closes it before the decel zone
  (speed²/(2*accel) + 1000 steps); `pollMeasure` accumulates the band only
  when `band_open && sg_valid && sg != 0`.
- The log's `bsg=` window uses the same `homing_core::bandOpen` gating
  (homing.cpp) and skips zero reads; the raw `sg_min/sg_max` accumulate
  every valid read unblanked, on purpose.
- The artifact claim is documented in the core header: ramp/decel dips
  "measured 0..8 in the Measure's decel tail", blanked for trip and band.
- `adjust_sgthrs` steps `band >> 3` (band/8, floor 1) on the blanked band.
- Host tests pin it: the phase test excludes invalid and zero SG samples
  inside the band; HC5 replays the *bench-recorded* free bands
  (ax0/ax1/ax2 repeatability CSVs) through the production `adjust_sgthrs`
  and asserts no false trip by construction; test_homing_replay replays
  recorded traces through the same production formula. 656/656 pass.
- Today's v0.1.105 traces show the documented signature: raw sg_min=6..8
  (ramp dips visible) next to the clean blanked window — todo02 log
  sg_min=8/sg_max=256 vs bsg=23:224..256;
  home_cycle_v01105 AX0 sg_min=6/sg_max=262 vs bsg=23:220..262.

No code change; no new HW run needed (calibration is verified against
recorded bench bands; today's traces are consistent).
