# 56 — Tape the payout before any stroke-scale change

Status: resolved (2026-12-30, operator decision — no measurement).
The geometry is sufficient: the drum circumference (C = 125.7 mm),
steps/rotation (200) and microsteps/steps (16) are known, so
`3200 / C` = 25.465 steps/mm is exact. `L/N = C/2` is only the round-trip
average, never the payout rate. No tape is required; the factor-of-two
concern is closed and `MC_STEPS_PER_MM_Q16` stays. The tape gate on
todo/41 and todo/45 is lifted by the same decision. The text below is
kept as the record.

Historical status: open. The factor-of-two code change was withdrawn
(30 Dec 2026).
Do not edit `MC_STEPS_PER_MM_Q16` or the drum formula from the options
below. The next action was one supervised tape, written into
`doc/mechanical_analysis.md`, "Doubled drive". todo/41 and todo/45 stay
parked until that line exists.

## Reading withdrawn

`L = N × C / 2` divided by the round-trip count `N` is `C/2`. That is the
average over the trip down and the trip back, not the travel of one
revolution. The same document's worked example (a 2 m stroke is `N ≈ 32`
at `C = 125.7 mm`) is `C` per payout revolution, which is the node
constant `3200 / C`. `N × C = 3177 mm` is not a candidate stroke: it
counts the return as further payout. Installing `3200 / (C/2)` would
command a full round trip for one one-way length.

The v0.1.113 DOWN halt at 39441 steps is about 12.3 turns, about 1.55 m
at `C` per turn, just inside the panel stroke of about 1.56 m. That fits
the signed rate. It is not a tape.

## Session note, kept as the wrong reading

The bullets below are what the bench session wrote before the doc check.
They are not the work order. The bold payout of `C/2` is the withdrawn
reading.

- Mechanism (`doc/mechanical_analysis.md`, "Thread path, wrap and the
  usable stroke", operator description + bench 2026-12-30): doubled thread
  path; one-way stroke `L = N × C / 2` (N = spool/motor turns,
  C = 125.7 mm). **Ball travel per motor turn = C/2 = 62.85 mm.**
  Withdrawn: that quotient averages the return into the payout.
  Physical cross-check: the measured double-home N = 25.28 turns gives
  N × C = 3177 mm endstop-to-endstop — impossible under the 3 m ceiling /
  ~2 m stroke; N × C/2 = 1588 mm fits.
- Bench double-home (v0.1.113, done/53): AX0 N = 25.28 turns → panel
  L_i = 1558.8 mm.
- Panel (`lib/panel_core` `pc_axis_range_0p1mm`):
  `l_axis = turns × C/2 − margins` — consistent with the doc.
- Node (`lib/motion_core`): `MC_STEPS_PER_MM_Q16 = 1668861` = 25.465
  steps/mm = 3200 / C — assumes one turn = C (single path).
  `mc_steps_per_mm_q16_from_circumference_0p1mm` = 3200 / circ — same
  assumption; DRUM 0 (unset) → the default. For the doubled path the node
  would need 3200 / (C/2) = 50.92 steps/mm.
- Bench 30 Dec 2026 (v0.1.114, DRUM pushed 0 0 0 0, take 1460 mm ≤ global
  l_min 2000 mm → 1:1 as authored): finished counters land at
  take-end-mm × 25.465 (axes 2/3, ±7 mm) — the node's mm domain maps to the
  counter at 25.465 steps/mm. If the mechanism is 50.92 steps/mm, the ball
  physically travels half the authored mm (counter 26809 = "1052.8 mm"
  node-mm = 526 mm physical, no slip).
- Homing geometry labels are halved too: backoff "60 mm" = 1528 steps =
  30 mm physical; pre-down "50 mm" = 25 mm physical.
- Precaution: the node's range clamp uses the node-mm domain, so the ball uses
  half the physical stroke — no stroke violation observed, but the scale is
  wrong.

## Consequences if the mismatch stands

These four bullets assume the withdrawn `C/2` reading. They are not a
reason to change the constant.

- Show playback moves the ball at half the authored physical amplitude
  (visual effect halved).
- The node's mm domain = ½ physical mm; the panel's l_axis is physical mm
  — the two domains disagree by the factor.
- todo/41 (scale-and-track) and todo/45 (drum-derived limits) build on this
  scale — decide before them.
- The DRUM parameter cannot express the doubled path with the physical drum
  circumference (1257 → 25.465; the effective payout per turn is 628).

## Options — do not implement

1. `steps/mm = 6400 / circ`. This is the withdrawn reading. It commands a
   full round trip for one one-way length.
2. Set DRUM to 62.8 mm. That stores a circumference the drum does not have.
3. Treat node millimetres as half of physical millimetres. That splits the
   scale the document just made one rate.

## Acceptance

- One supervised move on a homed axis: commanded mm, step count, ball
  travel by tape, written into `doc/mechanical_analysis.md`, "Doubled
  drive".
- The constant changes only in a later commit, and only if that tape
  disagrees with `C` per payout revolution. The expected steps in the
  host check cite the tape, not the new formula in the same commit.
- No tag for this item alone. The fly and the panel ship together after
  the tape is in the doc.

## References

- `doc/mechanical_analysis.md` (wrap section),
  `lib/motion_core` (`MC_STEPS_PER_MM_Q16`,
  `mc_steps_per_mm_q16_from_circumference_0p1mm`,
  `mc_hbp_segment_to_physical`),
  `lib/panel_core` (`pc_axis_range_0p1mm`),
  done/53 (span measurement), todo/41, todo/45.