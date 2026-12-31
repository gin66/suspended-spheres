# 62 — The tracking-loop composite can exceed the speed limit

Status: found in review of 59ae3f4 (2026-12-31), host-measured; open.
Group: motion-quality (node playback / limits)

## Observed

The correction profile is bounded to the policy limits
(`MC_TRANSITION_V_MAX_UM_S` = 300 mm/s, `MC_TRANSITION_A_MAX_UM_S2` =
1.5 m/s²), but the commanded motion is `animation + correction`.  The sum
is not bounded: an animation running near the limit and a correction
moving in the same direction add.

Repro at the production `motion_core` (no doubles):

- axis seeded at 500 000 µm;
- frame `p0` = 560 000 µm, `v0` = 300 000 µm/s (ordinary-tier peak);
- the node's activation rule computes `dp` = -60 000 µm, `dv` = 0 and
  starts the 4 s correction;
- commanded composite speed reaches 322 500 µm/s at +1.992 s
  (`mc_axis_speed_um_s`), against the 300 000 µm/s policy ceiling.

A shorter check with the sine take: the correction itself stays inside
the bounds, and the verified sine_30s boundary composite stays far below
300 mm/s; the violation needs the animation already near the ceiling in
the correction's direction, or a high optional-tier animation (up to
1.3 m/s) plus the correction.

## Notes

- The band clamp and the chunk step limit (`MC_MAX_STEPS_PER_CHUNK`) are
  unchanged: the endstop/stroke guarantee still holds.
- ES4 passes because its arbitrary requests are piecewise constant
  (`v0 = 0`): the composite there is the correction alone.
- A general limiter in `mc_step_chunk` would break S2/S3/S7, which
  deliberately run 1.2 m/s (optional tier) at constant speed and expect
  the exact chunk count; the limit is tier-dependent and the fly has no
  tier input.

## Options (to decide)

- Plan the correction against the buffered animation's speed over the
  correction window (the node holds future frames up to the feed-ahead).
- Bound the correction's speed against the segment's instantaneous speed
  and re-reference as the animation speed changes.
- Define "configured maximum speed" per tier on the wire (or separate
  ordinary/optional policy ceilings) and enforce the composite on the
  chunk path only above that ceiling.
