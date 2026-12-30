# 40 — Stroke comes from the range

Status: resolved (30 Dec 2026) — HW-confirmed on v0.1.113. The panel
refuses the play with the full-screen "HOME REQUIRED" warning while AX1
has no range and the fly issues no steps; the single-motor jog runs,
sine refuses, the clamp holds the stroke and homing still searches. See
the close-out below.

## Rule

`FR-MOT-017` (requirements v5.7). Five facts:

1. Homing has no range and no valid stroke. It is allowed to run.
2. A single home sets the zero. Together with a stored range, that zero is the valid stroke.
3. A double home measures the range, and that range is the valid stroke (`L_i` in the whitepaper; `L_min` is the shortest of those).
4. Animation, sine and any command that moves more than one motor stay inside the stroke. They are refused when any motor they would move has no range. The panel refuses that run. A double-homed motor accepts any streamed request, and the commanded motion stays inside the measured range and inside the configured maximum speed and maximum acceleration.
5. The one exception is a manual command to a single motor (jog or move-to). With no range it runs as requested, and a person supervises it. With a range it stays inside that motor's stroke. When every motor in a show has a range, the animation is playable.

The 2000 mm figure is the authoring scale. It is never a stroke. That is the 28 Dec endstop run (`todo/18`): the show played 2000 mm while the stored range was about 1.45 m.

## Work

1. Node: no stored range → animation, sine and a command that moves more than one motor issue no steps. Homing still searches. A manual jog or move-to of one motor runs as requested.
2. Node: with a stored range, that single manual command stays inside the motor's stroke, as do sine and animation.
3. Panel: if one motor that an animation or a multi-motor run would move has no range, that run does not start. The single-motor manual command still starts.
4. Do not add a second clamp, a fault code for "target past the stroke", or a geometry-frame state machine. The range is the stroke.
5. Later, not this task: mark the unbounded single-motor move as unsafe by color on the panel. The behavior above does not wait for the color.

## Acceptance

- Fresh node, no range: playback, sine and an all-motors command issue 0 steps. A jog or move-to of one motor runs as requested. Homing still searches.
- After a single home and a stored range: a manual target inside the stroke runs; a manual target past the stroke is held at the stroke.
- Panel with one motor that has no range: play does not start. A single-motor jog on that motor does start.
- Host repro fails on the tree that plays the 2000 mm scale as the stroke.
- The unhomed case and the range-defined case are separate starts. StallGuard and the endstop replay, from a measurement or from synthetic data, belong to the unhomed case. The range-defined case sets the zero and the range directly.

## References

- `doc/system_requirements.md` `FR-MOT-017`, `FR-MOT-018`, `T-MOTION-001`.
- `doc/motion_streaming_whitepaper.md` geometry.
- todo/36 (panel re-pushes the stored range on fly-present).
- todo/41 (scale a too-large take; track with a time constant).

## Close-out (30 Dec 2026)

- Host: FS1/FS2/FS3 in `tests/test_fly_stroke.cpp` (T-MOTION-001), the
  three separate starts; quality PASS 29 Dec on 25630da.
- HW on v0.1.113 (fly build 1798627866 dirty 0), three states:
  - Unhomed / no range: a single-motor UP/DOWN jog on AX1 runs as
    requested (todo/52 fix — the silent no-op is gone); sine on AX1
    refuses (`sine: no stored range; run HOME x2 first`); the panel
    refuses the play with the full-screen "HOME REQUIRED" warning
    (`HOME required: board 0 axis 1; play refused`) and the fly issues
    no steps.
  - Range defined: AX0 in-session HOME x2 (25.28 turns, status 0);
    the 2000 mm DOWN hold is clamped to the one-way stroke (39441 steps
    against the 50929 requested — todo/53 fix) and UP/DOWN/UP all halt
    inside the stroke; manual targets inside the stroke run.
  - Homing still searches: HOME x2 completes (todo/51 sequence, backoff
    1528 steps, panel stores the report).
- Acceptance met on HW: play/sine/multi-motor refuse without a range,
  the single-motor manual command runs, a manual target past the stroke
  is held at the stroke, and the 2000 mm authoring scale is never a
  stroke.
