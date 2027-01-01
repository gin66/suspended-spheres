# 88 — POSE: adjustable flat surface — orient the plane at will, corner up/down

Status: open. Reported 2027-01-01 by the operator. Operator idea (word for
word): "a nice feature would be to have always a flat surface and
possibility on each corner to move it up/down, so that the flat surface can
be orientated at will. It could even be above/below and the surface is the
clamped. For this should use tappable slider with additional up/down arrows."

Group: panel UI / motion

## Idea

A pose where the balls always form a **flat surface** over the grid, which
the operator orients at will:

- each corner of the grid has an up/down control; moving a corner
  re-orients the surface;
- the surface can sit above/below the current zero window (base height
  adjustable), not only tilted between 0 and span;
- the surface is clamped: no ball leaves its stored stroke.

This generalises the fixed `TILTED PLANE` pose (todo/43 amendment #4,
`POSE_TILTED_PLANE`, `lib/pattern_core/src/bake.cpp:178`).

## Open points (decide before implementing, record in `doc/`)

1. Degrees of freedom: a truly flat surface over a rectangular grid has
   three DOF (base height + tilt_x + tilt_y, `z = a + b·x + c·y`); four
   independent corner heights are generally not coplanar. Default: keep the
   surface flat by construction — a plane parameterisation where the corner
   handles drive base/tilt (moving one corner rotates the plane about the
   opposite edge). Alternative: four corner sliders with a fitted plane.
2. "above/below" + clamp: how far the base height may reach, and whether a
   plane that exceeds a stroke is clamped per motor (the surface would warp)
   or shifted (the surface stays flat). The operator says "the surface is
   the clamped" — default: keep the surface flat and clamp it so every ball
   stays inside its stored stroke (FR-MOT-017/018).
3. Stroke-relative scale: the current plane field uses the fixed 2000 mm
   authoring scale (`bake.cpp`); todo/87 item 3 moves MID/END to the minimal
   span of all motors. This pose must use the same stroke-relative semantics
   as todo/87 (the panel knows all spans at bake time).
4. Live vs RUN: the existing pose path bakes and streams at RUN
   (`action_pose_run`, `esp32gui/src/main.cpp:830`); default: same here —
   parameters are baked at RUN, no live motion while a slider is dragged.

## UI

- New widget: **tappable slider with additional up/down arrows** (tap the
  track sets the absolute value, the arrows nudge). The UI has no slider
  today (`ui.cpp` uses +/- buttons for the transition,
  `esp32gui/ui/ui.cpp:3191-3201`); the widget must keep the host harness
  layout audit clean on the 800 × 480 POSE screen (`build_pose`,
  `esp32gui/ui/ui.cpp:3168`).
- One control per corner (or per DOF, per open point 1), plus the existing
  RUN/STOP.

## Work

1. Shared core (`lib/pattern_core`): a parameterised plane pose (base +
   tilt, or the chosen corner form) as an `OP_POSE` variant with
   parameters, so pattern_check, panel, webapp and the tests evaluate one
   definition (the rule of the todo/43 amendment).
2. Panel: POSE screen entry with the sliders; the parameters flow through
   `action_pose_run` into the bake; heights stroke-relative via the stored
   spans; the refusal rules stay (homed, range stored, FR-MOT-017/018).
3. Tests: host field tests — the surface the parameters produce is a plane,
   heights match the parameters, clamped values stay inside the stroke; the
   30-board virtual-CAN e2e reaches the plane; the layout audit stays clean.

## Acceptance

- The POSE screen offers the adjustable plane; moving a control re-orients
  the surface and the surface stays flat at every setting.
- The surface can sit above/below the zero window and is clamped inside the
  stored strokes (HW check).
- The slider is tappable and has up/down arrows; the host layout audit is
  clean.
- `./tests/run.sh` green.

## References

- `lib/pattern_core/src/bake.cpp` (`pose_field_um`, `POSE_TILTED_PLANE`),
  `lib/pattern_core/include/pattern_core/types.h` (`OP_POSE`, `Layer`).
- `esp32gui/ui/ui.cpp:3168-3215` (`build_pose`),
  `esp32gui/src/main.cpp:825-948` (`action_pose_run`).
- todo/87 (stroke-relative semantics, min span), todo/43 (original plane
  spec), `doc/motion_streaming_whitepaper.md` §4.2,
  `doc/system_requirements.md` FR-MOT-017/018.