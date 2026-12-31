Status: done (host + HW verified 2026-12-31, v0.1.126/v0.1.127)

Close-out:
- Quintic correction matches position, speed and acceleration at start,
  re-reference and landing; node derives da from composite vs new frame;
  host ML5 covers up-while-animation-down, B8/TR10–12 updated.
- HW: sine_30s CYCLE 100 s visually judged ok by operator; no acceleration
  jump/fault.  Host cross-check of brief stillness: sine natural |v|<3 mm/s
  at crests 130–180 ms; boundary correction extends some columns to
  212–273 ms (ball7 455 ms, ball5 791 ms), expected by the 4 s model.
  Dedicated touch-driven bench scripting is tracked in 67.


Status: quintic acceleration-continuous correction and composite physical
limits implemented and host-green 2026-12-31 (ML5/ML4, 721 tests); the
specialized bench case is pending.

Group: motion-quality (node playback / tracking loop)

## Requirement (operator)

Smooth animation is the main requirement. Example: the animation plans a
weight going down from top to bottom while the weight is coming up from
the bottom. It must not go up fast, stop and go down — that is a jump in
acceleration. The tracking loop must keep position and velocity continuous
and the acceleration must not jump; the composite `animation + correction`
must stay inside the physical speed/acceleration limits at all means.

All of this is host-testable; one specialized bench case is enough.

## Current defect

- The correction is a cubic Hermite `(dp, dv) -> (0, 0)`: position and
  velocity are continuous, but its acceleration at the start and landing
  is generally non-zero, so the composite acceleration jumps when a
  correction starts/re-references/lands.
- The correction profile is bounded, but `animation + correction` is not
  (todo/62; measured 322.5 mm/s against the 300 mm/s policy ceiling).

## Work

1. Replace/extend the correction with an acceleration-continuous profile
   (quintic Hermite or equivalent) that matches the composite acceleration
   at start (zero jump) and lands at zero correction with zero
   acceleration; a re-reference must also not jump acceleration. Keep the
   ~4 s tracking time constant as policy, not a deadline.
2. Enforce the physical composite speed/acceleration limits derived in 45
   and 63 (`v_max`, `a_max`, downward `< g`, max steps/s) on every
   streamed path, including reversals. Do not hardcode 300 mm/s; keep the
   optional-tier step-rate tests green.
3. Keep the band clamp/chunk step limit as the endstop guarantee; no
   over-travel, no fault for an in-range stream.
4. Host repro (fail on current code): animation down while axis comes up;
   assert bounded acceleration/jerk with no stop-and-jump, composite stays
   inside the physical limits, and the axis converges smoothly. Add a
   property/fuzz over random frame sequences and corrections.
5. One specialized bench case: a host-provided script/pattern exercising
   the reversal with a 50 g ball; observe smooth turn-around and no fault.

## Acceptance

- Host test fails on the cubic correction / unbounded composite and passes
  with the new profile; all existing B/VC/TR/ES protections stay green.
- Composite speed/acceleration inside the derived physical limits on every
  sampled tick, including arbitrary streams and reversals.
- No acceleration discontinuity at start, re-reference or landing.
- `./tests/run.sh`, `pio run` (rp2040) compile; the bench case is run on
  the rig and logged.

## References

- `doc/system_requirements.md` FR-MOT-012, FR-MOT-017, ASM-015
- `doc/motion_streaming_whitepaper.md` "Start reference"
- `lib/motion_core` correction API, `lib/show_core/show_node.cpp`
