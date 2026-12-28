# 40 — Unknown band refuses motion

Status: open

## Defect

`playback` boots with `s_l_min_0p1mm = 20000` (2000 mm). `mc_step_chunk` skips the upper clamp while `g_axis_span_um` is 0. Jog and move-to call `stepper_start` and never enter the clamp. A show with no geometry frame therefore runs the nominal stroke. That is the 28 Dec endstop run (`todo/18`). `FR-MOT-017`.

## Work

1. `s_l_min_0p1mm` starts unset. No geometry frame → the mapper faults and emits no steps. 2000 mm stays the HBP authoring scale only.
2. One function issues every non-homing move: playback `timed_chunk`, sine `timed_chunk`, jog, move-to. Unknown band → fault, zero steps. Target past the stored band → fault, zero steps. Homing keeps its own `stepper_start` (`FR-MOT-010`).
3. Do not add a panel check as the fix. The panel re-push is `todo/36`.

## Acceptance

- Fresh node, no geometry frame: playback, jog, move-to and sine issue 0 steps and fault.
- After one geometry frame with the bench span (~1.45 m): a command at 1900 mm faults and adds no steps.
- Homing still searches to the stop.
- Host repro fails on the current tree before the change.
