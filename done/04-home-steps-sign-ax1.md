# AX1 accept: pos=4686 but ok home_steps=-1528

Status: resolved (analysis 24 Dec; re-verified 28 Dec on v0.1.105, no code change)
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

`home 1`: "accept t=2843 travel=4686 pos=4686", then
"ok home_steps=-1528".

## Question

Is the negative `home_steps` correct? It looks like it records only
the backoff/crawl displacement (-up_sign × crawl/backoff steps), not the
accept position. Check AX0's accept (pos=-5536, home_steps presumably a
positive backoff) for consistency: is `home_steps` meant to be the final,
post-backoff position relative to zero at accept, or a delta?

## Next step

Trace `pollBackoff` / crawl handling in homing_core and confirm
what consumers expect from `(long)phase.home_steps`.

## Answer (24 Dec session)

`home_steps` is the final position relative to the home reference, not the
accept position: `pollStopWait` zeroes it at the accepted stop (the position
is rebased to 0 there), and Crawl/Backoff completion set
`home_steps = -up_sign * backoff_steps` (`homing_core.cpp` pollCrawl/
pollBackoff). The header states the contract: "steps from home: 0 at stop,
backoff after". The commanded accept position is kept separately in
`accept_position` ("read the commanded position before zeroing") and is what
span measurement consumes (`lastAcceptPositionSteps`).

So the observed `ok home_steps=-1528` is the backoff displacement in the
re-based frame (negative for up_sign=+1 wiring), identical semantics on both
axes; AX0's value is the same quantity, not an inconsistency. No code change.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, answer above stands:

- Contract pinned in code: `homing_core.h` "steps from home: 0 at stop,
  backoff after"; zeroed at the accepted stop, set to
  `-up_sign * backoff_steps` at Crawl/Backoff completion
  (`homing_core.cpp` pollCrawl/pollBackoff); `accept_position` keeps the
  commanded position read before zeroing and is what span measure consumes
  (`span_measure.cpp` via `lastAcceptPositionSteps`).
- Host test pins the sign: `test_homing_phase.cpp` asserts
  `r.home_steps == -c.up_sign * c.backoff_steps`; 656/656 pass.
- Bench evidence (today, same board): focused `home 1` gives AX1
  `home_steps=-1528` with the accept position on its own `accept` line
  (doc/bench/todo02_ax1_home_20261228.log); home_cycle_v01105 shows
  exactly 20x -1528 (AX1/AX2, up_sign=+1) and 20x +1528 (AX0/AX3,
  up_sign=-1) across 5 cycles - consistent semantics on every axis.

No HW action needed beyond the 28-Dec runs above; no code change.
