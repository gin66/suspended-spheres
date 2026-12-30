# 56 — Node steps/mm vs doubled-thread-path stroke scale (factor 2)

Status: open (code-level mismatch, bench-observed 30 Dec 2026). Blocks a
clean read of todo/41 (scale-and-track) and todo/45 (drum-derived limits) —
decide the scale before building on it.

## Facts

- Mechanism (`doc/mechanical_analysis.md`, "Thread path, wrap and the
  usable stroke", operator description + bench 2026-12-30): doubled thread
  path; one-way stroke `L = N × C / 2` (N = spool/motor turns,
  C = 125.7 mm). **Ball travel per motor turn = C/2 = 62.85 mm.**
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
- Safety: the node's range clamp uses the node-mm domain, so the ball uses
  half the physical stroke — no stroke violation observed, but the scale is
  wrong.

## Consequences if the mismatch stands

- Show playback moves the ball at half the authored physical amplitude
  (visual effect halved).
- The node's mm domain = ½ physical mm; the panel's l_axis is physical mm
  — the two domains disagree by the factor.
- todo/41 (scale-and-track) and todo/45 (drum-derived limits) build on this
  scale — decide before them.
- The DRUM parameter cannot express the doubled path with the physical drum
  circumference (1257 → 25.465; the effective payout per turn is 628).

## Options

1. Node default + drum formula → doubled path
   (steps/mm = 6400 / circ): physically correct for this mechanism; the
   DRUM value stays the physical circumference but the formula assumes
   payout = circ/2 per turn — document the semantics.
2. Set DRUM per axis to the effective payout per turn (628): works today;
   62.8 mm is not the physical drum circumference.
3. Keep node-mm = ½ physical mm as the authoring scale: redefine pattern
   authoring and the panel L consistently.

## Acceptance

- Decision documented (one option); host tests for the chosen mapping.
- Bench verification: a show authored at X mm moves the ball X mm
  physically (measure ball travel against counter/steps), and post-show
  positions stay inside [0, l_axis] in the chosen domain.

## References

- `doc/mechanical_analysis.md` (wrap section),
  `lib/motion_core` (`MC_STEPS_PER_MM_Q16`,
  `mc_steps_per_mm_q16_from_circumference_0p1mm`,
  `mc_hbp_segment_to_physical`),
  `lib/panel_core` (`pc_axis_range_0p1mm`),
  done/53 (span measurement), todo/41, todo/45.