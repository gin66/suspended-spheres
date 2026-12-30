# 53 — Node span_steps holds the round trip: the jog clamp allows twice the stroke

Status: fixed on host (30 Dec 2026) — red host repro FS4 failed against
the current code with the doubled band (3141592 µm against a 1570796 µm
one-way stroke from a real in-session double home over the simulated
world); `axisFacts` now reads the stored span as the one-way stroke
(the panel's pushed `l_axis` wins, else the node's measurement halved),
the full suite is green (697 tests). Awaiting the bench re-test on
v0.1.113 (AX0 in-session HOME x2, then a 2000 mm DOWN jog held at the
stroke, no command past the bottom turnaround).

Group: geometry / stroke rule (FR-MOT-017)

## Observed

- After an in-session HOME x2, the node's jog clamp allows roughly twice the
  physical stroke. AX0 (double-home reported N = 25.28 turns, stored rounded
  up to 26): a long DOWN jog commanded the full take against a one-way stroke
  of 12.64 turns; the ball stalled at the bottom turnaround while the
  position counter kept counting, and the next UP command — clamped against
  the diverged counter — drove the ball into the top endstop. The panel
  position display read 0 -> max -> 0: the commanded position, not the
  physical one.
- Cause: the homing span turn count is the round trip (top -> bottom
  turnaround -> top; the homing cap uses
  `(span_turns + 1) x 200 x microsteps`). `fly_loop`'s `axisFacts` fills
  `AxisFacts.span_steps = turns x 200 x microsteps` — the round trip in
  steps, twice the one-way stroke — and `plan_jog`'s down clamp
  (`room = (span_steps - margin) - down`) and the fallback band use it.
- The sine path reads the same stored value and halves it correctly
  (`span x 100 x microsteps` = one-way); `axisFacts` does not. Two consumers,
  one stored fact, two interpretations — the doubled one wins in the clamp.
- The rounding adds error: 25.28 -> 26 stored; halving the integer would give
  13 turns against a true one-way of 12.64 — still past the bottom. The
  panel's pushed `l_axis` (0.1 mm precision, margins included) is the
  accurate one-way stroke, and it is what the playback band already prefers.

## Impact

- FR-MOT-017 "the commanded motion stays inside the measured range" fails on
  the node's own measurement path: a supervised single-motor DOWN jog can be
  commanded past the bottom turnaround, and a following UP from the diverged
  counter slams the top endstop (bench 30 Dec, AX0).
- The fallback band (no pushed geometry) is doubled the same way.
- todo/40's acceptance "a manual target past the stroke is held at the
  stroke" cannot pass on this path.

## Next step

1. Host repro that fails on the current code: after a span measurement in
   the same session, `axisFacts` yields a one-way `span_steps`, and
   `plan_jog`'s down clamp holds the stroke for any requested length.
2. Fix: `axisFacts` derives the one-way stroke — prefer the pushed `l_axis`
   when present (the same value the band uses), else the node's own
   measurement halved to one-way; keep `span_steps > 0` as the has-range
   fact. Check `plan_move_to` and every other consumer of `span_steps`.
3. Bench: re-run the AX0 down/up jog case after the fix; the clamp holds and
   no command leaves the stroke.

## Acceptance

- After an in-session HOME x2, a DOWN jog of any requested length stops
  inside the measured one-way stroke; no command goes past the bottom
  turnaround.
- With pushed geometry the clamp uses `l_axis`; without it, the node's own
  halved measurement.
- The host repro is red against the tree before the fix.

## References

- `doc/system_requirements.md` FR-MOT-017.
- `doc/mechanical_analysis.md` §4 doubled drive (N is the round trip).
- `doc/motion_streaming_whitepaper.md` "Panel double-home", "Doubled-drive
  span".
- `lib/fly_loop/src/fly_iterate.cpp` axisFacts.
- `lib/fly_node/src/fly_node.cpp` plan_jog down clamp.
- `lib/sine/src/sine.cpp` (the correct one-way conversion).
- todo/40, todo/41 (the acceptances this blocks).
- Bench console 30 Dec: `command: UP mask=0x02 steps=-50930 hz=509` (AX1,
  todo/52) and the AX0 down/up endstop sequence (pending operator
  confirmation in the fly console log).