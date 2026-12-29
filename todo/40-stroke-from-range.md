# 40 — Stroke comes from the range

Status: open (host-verified, quality PASS 29 Dec on 25630da; awaiting HW re-test). Replaces `todo/40-unknown-band-refuses-motion.md`.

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
