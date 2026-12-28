# Home logs go silent between phases

Status: resolved (code + HC18 24 Dec; HW-confirmed 28 Dec — every phase
transition logged); SG-frozen sub-question -> todo/13 (closed)
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

Bench run, `home 0`:

- First block: Measure (thr=180) ends at t≈1501, `sg` dips to 2.
- Second block: a new phase starts (t resets, thr=180), `sg` frozen at
  exactly **56** for ~40 samples (19→42 reads), `sg_min=sg_max=56`.
- Then nothing — no further lines for a while.
  A second `home 0` is rejected as busy, and only after that do lines
  reappear at thr=178 (i.e. a third phase started, with SGTHRS
  lowered by `adjust_sgthrs`).
- Finally a manual stop prints "cancel requested" / cancelled.

## Why the silence

In `homing::poll()` logging only happens while
`c.phase == Phase::Search || c.phase == Phase::Measure`. The phases in between:

- **Adjust** (back down by `measure_travel`, then re-run Measure)
  and
- **Retract** (back down after a clean Measure),
and any accept path — `StopWait` dwell (`settle_ms`, ~1059 ms), restore,
**Crawl**, and **Backoff**

produce no `home:` lines at all. If the Measure/Search trips a false trip
or reaches its cap, there is no "adjust", "retract" or accept print for the
silent gap. On top of that, `emit()` drops a line when Serial TX has less than
256 bytes free (`logRoom`), so the accept / `ok-sg` lines can vanish.

## Remaining questions

1. Why is SG frozen at exactly 56 for two full log intervals? That looks like
   `SG_RESULT` never updates (see 13) — e.g. the axis is not actually
   moving, or it has left StealthChop — while `travel=` keeps rising as a
   pure time-based model.
2. Is the held-level DIAG (`lvl=1` throughout, `ev/abort/diag=0`) what
   finally trips the phase once accel-blank / settle passes?
3. Should Adjust/Retract emit a short line so phase changes are visible?

## Next step

Add (temporarily or permanently) one log per transition into Adjust/Retract/
StopWait/Crawl so silent gaps are explicable, and check what is actually
happening to the stepper during `StopWait` (stopped?) and how long those phases take.

## Resolution (24 Dec session)

- Every silent-gap phase now announces entry with a critical line:
  `phase=adjust|retract|crawl|stopwait|backoff`. The StopWait -> Crawl/
  Backoff continuation is decided inside `applyResult` (restore), so that
  hop logs from the restore branch as well; `HC18` walks a full
  PreDown->Measure->Retract->Search->accept->StopWait->Crawl->Backoff->ok
  cycle and asserts the line order.
- The accept line plus `phase=stopwait` mark the dwell; the crawl/backoff
  lines bound the 9 s back-down; the 500 ms sample lines bound Search/
  Measure. No phase transition is unlogged now.
- The "SG frozen at exactly 56" observation remains a bench question
  (todo/13): it is a register/StealthChop question, not a logging one.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- `phaseName()` covers all five silent-gap phases (adjust/retract/crawl/
  backoff/stopwait, homing.cpp, comment cites todo/14) and every phase
  change emits the critical `phase=` line via emitCritical.
- HC18 walks the full PreDown->Measure->Retract->Search->accept->StopWait
  ->Crawl->Backoff->ok cycle with backoff > crawl and asserts the line
  order. 656/656 pass.
- HW across the 28-Dec logs (todo02, todo08 HOME ALL, todo13): six
  complete homes, each printing phase=retract, phase=stopwait, phase=
  crawl, phase=backoff — no silent gap in any run. phase=adjust did not
  occur (no false trip today); HC18 pins its ordering.
- The remaining question 1 (SG frozen at 56) was answered by todo/13's
  28-Dec bench decision: TSTEP at homing speeds sits ~1000x inside
  TCOOLTHRS, SG_RESULT updates during the home, and the frozen-SG
  symptom was todo/02.
