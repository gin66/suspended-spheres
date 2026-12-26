# AX1 home: sg=0 on every sample, then stops

Status: resolved (HW, 22 Dec — current staged firmware)

## HW verification 2026-12-23 (port /dev/cu.usbmodem1134201)

Same runs as todo/01: sampled SG is no longer identically 0; it rises
through the measure/search (e.g. sg=138 → 218 → 238) and accepts.
`status`/register dumps show the driver online; physical direction
matches `kAxisUpSign[1] = +1` (pos moves upward through the search).
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

Bench run, `home 1`:

- Every sampled SG value is exactly 0: sg_min=sg_max=0, thr stays at the
  bootstrap (180) for both Measure and Search.
- `lvl=1`, ev/abort/diag all 0 throughout, then the trace simply stops
  (no accept line).
- "Motor only goes down": visible motion is downward despite the Search
  being configured to drive toward the upper stop.

## Hypotheses

1. SG_RESULT is frozen/stale (driver not in StealthChop, or TSTEP outside
   the StallGuard window so SG never updates).
2. The axis is not actually moving toward its upper stop — direction
   (up_sign) or the pre-down/Search sign is wrong for AX1.
3. The stepper move ended early (cap) while the homing model kept
   sampling because `travel` is computed from elapsed time, not position.

## Next step

Dump registers (DRV_STATUS stealth bit, TSTEP) and confirm the physical
direction of motion vs `kAxisUpSign[1] = +1`.
