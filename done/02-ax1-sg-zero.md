# AX1 home: sg=0 on every sample, then stops

Status: resolved (HW re-verified 28 Dec on v0.1.105; moved to done/)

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

## HW re-verification 2026-12-28 (v0.1.105 build 1798450108, port /dev/cu.usbmodem11343101)

Reopened 27 Dec (batch re-verification); re-verified clean on the tagged
v0.1.105 build (tag v0.1.105 = commit 9ed10bc, build ID = commit time,
tree clean). Host tests: 656/656 pass.

Focused `home 1` (doc/bench/todo02_ax1_home_20261228.log):

- SG no longer identically 0: measure 140 → 152 → 208 (sg_max),
  search/retract 234 → 252 → 256, `accept-sg sg_read=87`.
- `accept t=1884 travel=2768 pos=2768` then `ok home_steps=-1528`;
  ev/abort/diag all 0 throughout.
- Controller-side direction: pos rises −2484 → +2768 through the search,
  matching `kAxisUpSign[1] = +1`.
- Physical observation (user, on the bench): normal homing — short down
  pre-move, upward travel through measure/retract/search, stop at the
  upper stop, small down backoff.

Endurance context: doc/bench/home_cycle_v01105_20261228.log (same build,
same board) — 5 cycles × 4 axes, 80 accepts, zero rejects/aborts; AX1
`accept-sg sg_read=216/94`, sg_max 262.

Note: `home_steps=-1528` for AX1 is `-up_sign * backoff_steps`
(homing_core.cpp), the designed backoff offset — its sign semantics are
tracked in todo/04, not here.
