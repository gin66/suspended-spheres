# 61 — Motion occasionally slows down and then speeds up during CYCLE

Status: analysed 2026-12-31 — mechanism measured on production code;
fix is an operator decision (options below). HW re-runs stay clean.

Group: motion-quality (node playback / loop boundary)

## Observed

- Operator, 31 Dec 2026, during the sine_30s CYCLE bench sessions:
  "once in a while the motion gets slowing down and then speeds up."
- Not stated whether it correlated with the loop boundary or seemed
  random; the measurement below answers both.

## Findings (2026-12-31, tools/boundary_probe.cpp over the production
## show_node + motion_core; sd/animations/*.hbp)

1. sine_30s end->start gap per column phase: ±3.5, ±43, ±48.7, ±73.2,
   ±75.4 mm (30 s = 4.2857 × 7 s periods, so no column wraps cleanly).
2. At EVERY loop boundary the adjustment rule fires on EVERY axis
   (fire at the first window of the new loop, lands +4020 ms = the 4 s
   policy D plus window rounding). During those ~4 s the axis leaves the
   animation (its windows are absorbed, D6) and a transition profile
   carries it onto the setpoint 4 s ahead. Measured deviation from the
   pattern: speed 36-69 mm/s (the designed sine speed amplitude is only
   ~45 mm/s) and position up to 78.5 mm — the wave visibly breaks, then
   re-forms. Deterministic and identical at every boundary.
3. The rule fires at every wrap of EVERY take, not only non-loopable
   ones: the bake chains window segments exactly (intra-take gap 0), so
   the wrap gap is the accumulated drift of the chained trajectory back
   at the take start — 5-70 speed codes (0.2-2.8 mm/s) even for a take
   re-baked at an exact 4-period 7.5 s (loopable=1, position gap -4 µm
   still fires). And the adjustment does not blend toward the running
   animation: it re-anchors onto the setpoint D seconds ahead, so the
   ball rides the transition chord instead of the wave for ~4 s even
   when the gap itself is tiny. sine_1p45m (position gap -1 µm) is the
   worst case: fires, lands +5010 ms, deviation up to 181 mm/s and
   568 mm. sine_10s: fires, 116 mm/s, 53 mm.
4. HW: no fault class event exists here — today's runs (incl. a 66.7 s
   two-wrap session on the re-spanned rig) show zero [E], no MISS,
   fly can err=0 drop=0. The slow/fast is not a CAN/feed fault; it is
   the wrap adjustment, periodic with the take length (every 30 s for
   sine_30s). The operator's "once in a while" fits intermittent
   attention to a regular event (or the more prominent columns).

## Options (operator's decision)

A. Accept: todo/59's bar was "absorbed smoothly inside the limits, no
   jump, no fault" — that holds. The visible break-and-reform is the
   absorption itself.
B. Node policy: at a wrap the correction should blend into the running
   animation (position = animation + decaying correction) instead of
   leaving it for D seconds — a tuned change to the adjustment rule,
   needs its own host repro against the D/B suites.
C. Panel-side boundary plan: the panel knows the wrap is coming; stream
   a pre-blended crossfade at the wrap so the node never sees a gap.
   The cleanest fix for arbitrary takes, but a real feature.
D. Content: author takes whose length is a whole multiple of the sine
   period (e.g. 28 s/35 s instead of 30 s) — helps this take only, and
   finding 3 shows even an exact-period re-bake still fires today.