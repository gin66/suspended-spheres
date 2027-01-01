# 87 — POSE: slow invisible start, ALL ZERO at −10, MID/END not at one height, peak points up

Status: open. Reported 2027-01-01 by the operator after a HW run of the POSE
screen (the amendment of todo/43). ALL UP / ALL DOWN of that item verified
well and todo/43 is closed; the pose issues below continue here.

Group: motion / panel UI

## Observed (HW)

1. **A pose plays as an animation with a prefill; the start feels slow.**
   The pose is baked as an animation take and streamed through the normal
   show path (`action_pose_run`, `esp32gui/src/main.cpp:830`; take
   duration = transition + `PC_POSE_GAP_CLOSING_MS` = 16 s tail,
   `lib/panel_core/include/panel_core.h:202`). The part before the first
   visible motion is not visible, so RUN feels slow until the balls start
   moving. A static pose has no time-varying content, so the prefill can be
   much shorter than for a moving take.

2. **ALL ZERO ends at −10.** After ALL ZERO the balls rest at about
   −10 mm instead of the homed zero. `pose_field_um` returns 0 for
   `POSE_ALL_ZERO` (`lib/pattern_core/src/bake.cpp:173`), so the offset is
   introduced downstream: find it (posmap / `up_sign` / stroke margins /
   clamp / node seeding) and remove it.
   Operator finding (2027-01-01): this demonstrates another issue —
   during animation the fly has not ensured that the balls stay within
   range. A host test that confirms this faulty behaviour is a
   prerequisite: no fix attempt before the repro exists (test first,
   then fix).

3. **ALL MID and ALL END must use the minimal span of all motors.** The
   field is a fixed authoring-scale value (mid = 1000 mm, end = 2000 mm,
   `pose_field_um`) scaled per motor by that motor's own stroke
   (`stroke_relative` in `action_pose_run`), so motors of different strokes
   end at different heights. Operator decision: define both against the
   **minimal stored span of all motors**, so that after reaching its
   position every motor stands at the same height (mid = min_span/2,
   end = min_span). The panel knows every stored span at bake time. This
   supersedes the "½ of its stored stroke" / "end of its stored stroke"
   semantics of the todo/43 amendment table; record the change where the
   pose semantics are documented. A pose still stays inside every stroke
   and keeps the FR-MOT-017/018 refusal rules.

4. **CENTRE PEAK points up; it must peak towards the bottom.** On the HW
   the centre peak appears as a peak up; the operator expects a peak
   towards the bottom. The field adds a positive amplitude around pos 0
   (`POSE_CENTRE_PEAK`, `bake.cpp:188`); the sign against the stroke
   direction (`up_sign` / posmap) is wrong for the installed geometry.
   Correct the sign and confirm on the HW.

## Work

1. Slowness: measure RUN → first visible motion on the bench and locate
   the wait (STOP confirm + load + lookahead priming in
   `esp32gui/src/show_player.cpp`, the 16 s gap-closing tail, the stream
   lead). Give a static pose a much shorter prefill/take than a moving
   take — e.g. drop or shorten the gap-closing tail for a constant field —
   without losing the convergence-to-target behaviour or the always-available
   STOP. Keep the measurement in the record (before/after).
2. ALL ZERO: host test FIRST that reproduces the faulty behaviour — an
   animation whose commanded target leaves the stored range is not held
   in range by the fly (the −10 observation) — and only then locate and
   fix the offset at its source, so the baked target of every ball is
   exactly the homed zero after the panel-side mapping.
3. MID/END: compute the minimal stored span over all motors at bake time
   and evaluate mid/end against it; host tests for the min-span rule and
   for equal final height across unequal strokes; the scale-down rule for
   a pose that exceeds a stroke stays.
4. Peak sign: host test pinning the direction (peak value towards the
   bottom for the installed orientation); fix the field or the mapping.
5. Re-run the existing pose host tests (field values, plane, peak, sine,
   30-board virtual-CAN e2e) after the changes.

## Acceptance

- RUN → first visible motion measurably shorter for a static pose; the
  motion still converges to the pose and STOP works at any time.
- ALL ZERO leaves every ball at the homed zero (HW check).
- ALL MID / ALL END leave every ball at the same height, based on the
  minimal span of all motors (HW check).
- CENTRE PEAK visibly peaks towards the bottom (HW check).
- `./tests/run.sh` green; the virtual-CAN 30-board e2e passes all poses.

## References

- `lib/pattern_core/src/bake.cpp` (`pose_field_um`, `evaluate`),
  `lib/pattern_core/src/json.cpp` (pose names).
- `esp32gui/src/main.cpp:825-948` (`action_pose_run`),
  `esp32gui/src/show_player.cpp` (start/load/stream path),
  `lib/panel_core/include/panel_core.h:202` (`PC_POSE_GAP_CLOSING_MS`).
- todo/43 (original POSE spec and amendment; closed),
  `doc/motion_streaming_whitepaper.md` §4.2 (gap closing),
  `doc/system_requirements.md` FR-MOT-017/018.