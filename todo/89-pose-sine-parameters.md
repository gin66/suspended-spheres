# 89 — POSE: parameterised 2D sine wave — amplitude, phase, frequency per axis

Status: open. Reported 2027-01-01 by the operator. Operator idea (word for
word): "similar idea for a 2D sine wave with amplitude, phase and frequency
for x/y respectively."

Group: panel UI / motion

## Idea

A pose whose surface is a **2D sine wave** the operator shapes at will, with
its own **amplitude, phase and frequency for x and for y** respectively —
i.e. six parameters, adjusted with the same tappable-slider-with-arrows
widget as todo/88:

```
z(col, row) = base
            + A_x · sin(2π·f_x·(col/(cols−1)) + φ_x)
            + A_y · sin(2π·f_y·(row/(rows−1)) + φ_y)
```

This generalises the fixed `SINE XY` pose (todo/43 amendment #6,
`POSE_SINE_XY`, `lib/pattern_core/src/bake.cpp:202`), which today is one
hard-coded diagonal wave with a fixed 0.20 m amplitude and no controls.

## Open points (decide before implementing, record in `doc/`)

1. Sum vs diagonal: the formula above is the **separable sum** (an
   egg-crate: one wave family per axis). The todo/43 amendment left the
   SINE XY reading open (one 2D diagonal wave vs two orthogonal sines,
   default diagonal). With per-axis amplitude/phase/frequency the separable
   sum is the natural fit — confirm with the operator and record the choice.
2. Frequency semantics and limits: `f_x`/`f_y` in periods across the grid;
   clamp to a sane range (e.g. 0.25…4) so a ball never commands faster than
   the configured maximum speed/acceleration (FR-MOT-017/018, todo/63
   envelope). Phase in 0…2π.
3. Base height: where the wave sits (mid of the stroke by default, or
   adjustable like todo/88's base). Keep it inside the stroke with the same
   clamp rule as todo/88.
4. Stroke-relative scale: amplitudes and base must be stroke-relative via
   the stored spans, exactly as todo/87 item 3 requires for MID/END; the
   fixed authoring-scale value today (`bake.cpp:202`, 1000000 µm base) goes.
5. Static vs live: default is a static snapshot baked at RUN, like the
   other poses; no live re-bake while a slider is dragged (same decision as
   todo/88 open point 4).

## UI

- Reuse the tappable slider + up/down arrows widget from todo/88 (one per
  parameter: A_x, φ_x, f_x, A_y, φ_y, f_y). Six sliders plus RUN/STOP must
  fit the 800 × 480 POSE screen; the host harness layout audit must stay
  clean. Decide with todo/88 whether the two share one parameter-panel
  pattern or get their own screen/section.

## Work

1. Shared core (`lib/pattern_core`): a parameterised sine pose (base +
   A_x/φ_x/f_x + A_y/φ_y/f_y) as an `OP_POSE` variant with parameters —
   one definition for pattern_check, panel, webapp and tests.
2. Panel: POSE screen controls; parameters flow through `action_pose_run`
   into the bake; the baked trajectory is clamped to each stored stroke;
   refusal rules unchanged (homed, range stored, FR-MOT-017/018).
3. Tests: host field tests — period per axis, phase shift, amplitude limits,
   clamped values inside the stroke; the 30-board virtual-CAN e2e reaches the
   wave; the layout audit stays clean.

## Acceptance

- The POSE screen offers the parameterised 2D sine; moving A/φ/f for x and
  y re-shapes the surface, and it stays inside the strokes (HW check).
- The sliders are tappable with up/down arrows; the host layout audit is
  clean.
- `./tests/run.sh` green.

## References

- `lib/pattern_core/src/bake.cpp` (`pose_field_um`, `POSE_SINE_XY`),
  `lib/pattern_core/src/json.cpp:49` (`sine_xy` name),
  `lib/pattern_core/include/pattern_core/types.h` (`OP_POSE`, `Layer`).
- `esp32gui/ui/ui.cpp:3168-3215` (`build_pose`),
  `esp32gui/src/main.cpp:825-948` (`action_pose_run`).
- todo/88 (slider widget), todo/87 (stroke-relative semantics, min span),
  todo/43 amendment #6 (original SINE XY), todo/63 (speed envelope),
  `doc/motion_streaming_whitepaper.md` §6.9 (pattern schema),
  `doc/system_requirements.md` FR-MOT-017/018.