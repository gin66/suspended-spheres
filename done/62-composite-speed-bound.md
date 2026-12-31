Status: done (host + HW verified 2026-12-31, v0.1.126/v0.1.127)

Close-out:
- Composite limiter in the managed chunk path keeps animation + correction
  inside derived speed/a_max/−g; ML4 repro (was 322.5 mm/s) passes.
- HW: v0.1.126/v0.1.127 sine_30s CYCLE 100 s clean; no fault/MISS/[E],
  fly CAN err=0 drop=0.


Status: limiter implemented and host-green 2026-12-31 (ML4 in
tests/test_motion_limits.cpp); bench verification pending. Found in review
of 59ae3f4.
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

## Direction (operator, 2026-12-31)

Only the physical speed limits are hard; the system must stay inside them
at all means. The limit is not an ASM-015 tier ceiling: it is derived from
the motor capability with margin (63), the drum circumference/microsteps
and the panel-selected `v_max`/`a_max` (45, 64). The tracking loop must
enforce the composite limit while keeping the animation smooth: a reversal
must not produce "up fast, stop, go down" (an acceleration jump). That
acceleration continuity is the separate tracking-loop requirement (65);
both are host-testable and have one specialized bench case.

- Enforce the derived composite speed/acceleration limits for every
  streamed path without breaking the optional-tier step-rate tests (the
  limit now comes from the drum/step-rate derivation, not a hardcoded
  300 mm/s).
- Plan the correction against the animation's speed (buffered frames and/or
  instantaneous segment speed) so the composite stays inside the limit.
- Keep the band clamp and chunk step limit as the stroke guarantee.
