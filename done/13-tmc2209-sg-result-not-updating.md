# SG_RESULT looks stale/frozen while moving

Status: resolved (bench decision 28 Dec: current homing speeds sit far
inside the TSTEP window; SG_RESULT updates during home; no code change)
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

## Bench decision 2026-12-28 (v0.1.105 build 1798450108)

In-home register dumps (doc/bench/todo13_inhome_status_20261228.log,
`home 1` with `status 1` mid-home) answer the question:

- During the search: `stst=0 stealth=1 sgthrs=90 tcoolthrs=0xfffff
  tstep=1641`, `sg_result=60/180` — every `stallArmed` condition holds
  (moving, StealthChop, sgthrs != 0, TSTEP inside the window), and
  SG_RESULT is live.
- During the measure: `tstep=1031`; the dump's `sg_result=0` is a ramp
  transient (the adjacent t= line reads sg=142; the band stays blanked,
  bsg=0:-1..-1, until the window opens — todo/06 semantics).
- TSTEP at homing speeds (1031/1641) is ~1000x below TCOOLTHRS=0xFFFFF:
  the window is not a constraint. The frozen-SG hypothesis (TSTEP outside
  the window) is refuted at the current speeds; the original "SG stuck at
  one value" symptom was todo/02 (sg=0 everywhere), fixed by the homing
  work. The "monotonic +22 per interval" pattern does not reproduce in
  any 28-Dec trace (values are non-monotonic, banded).
- Homing's accept path does not gate on stallArmed: it reads SG_RESULT
  directly via op_sg_read and uses the core's band/DIAG logic; stallArmed
  gates the bench stall shadow flag and is pinned by test_tmc_regs.cpp
  (all four conditions and their negations). 656/656 pass.
- The intermittent sg_fail (1-4 per phase in today's traces) is real but
  is the ~10% read-failure rate tracked by todo/16, not a TSTEP-window
  effect.

Decision: no homing-speed change and no code change; the current speeds
are inside a working TSTEP window. Side note filed in todo/33: the early
move dump showed stealth=0 while a later one showed stealth=1 — the
bit-30 label across the move belongs to the DRV_STATUS mapping question.
