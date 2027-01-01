# 69 — Audible motor "catch-up" every few minutes during the show

Status: open. Operator observation, bench 2027-01-01, production
v0.1.132, outputs-on show soak.

Group: motion quality (audio)

## Observed

During the 10-minute outputs-on show run, at least every few minutes at
least one motor was **audibly** running faster for a short stretch, as
if catching up with a position it had fallen behind. Heard only — no
visual confirmation, no per-axis timestamp recorded. The show kept
playing; no fault, no CAN error movement, no TMC counter movement
during the run (doc/bench/tmc2209/2027-01-01-uart-outputs-on/).

## Questions

1. Is the sound the tracking loop closing a real position error
   (quintic tracking, ~4 s time constant), or the late-sync re-anchor
   path (commit 2282988) stepping a motor to a new anchor?
2. Does it correlate with the sync cadence, with a particular axis, or
   with a motor passing a mechanical feature (thread, ball, pulley)?
3. Is it inaudible in the delivered installation, or will 100+ spheres
   make it a product defect?

## Suggested next step

Record the sound against the panel show timeline; a `stats`-only
capture (no `status`/`sg` during play) plus the panel position plan for
the same window would show whether a planned position step matches the
audible event.