# 41 — Scale a too-large take, then track it

Status: resolved — host-verified, HW-verified on v0.1.117: fit take
`sine_1p45m` played 1:1 (full 1.45 m sweep, final counters match the host
model); with panel `L_min=500` the take was scaled down to 500 mm and the
commanded counters matched the host model; clean finishes, no fault/endstop.
Replaces `todo/41-virtual-can-asserts-the-band.md`.

## Rule

`FR-MOT-017`. Once every motor the run would move has a range, the animation is playable.

- A take that fits the stroke (`L_min`, the shortest stored range) plays as authored, in millimetres.
- A take larger than the stroke is scaled down, speeds included, so that it fits. The whole take uses one scale.
- Each motor then reduces the difference between its position and speed and the animation's position and speed with a time constant of about 4 s. Four seconds is not a deadline. If the animation ends or changes sooner, a new difference appears and the motor reduces that one.
- A double-homed motor accepts any streamed request, including an arbitrary one. Every commanded sample stays inside that motor's measured range, the configured maximum speed, and the configured maximum acceleration (ASM-015). The stream is not refused because a sample asks for more.

## Work

1. Playback mapping: fit → authored millimetres; larger than `L_min` → one scale-down to `L_min`. The HBP file stays as authored.
2. Per motor, close position and speed error with that time constant. Do not require the error to be zero at 4 s, and do not hold the show until a fixed transition finishes.
3. Host repro on the production show path: a take inside the stroke keeps its millimetres; a 2000 mm take on a ~1.45 m stroke stays inside the stroke and is smaller than the authored travel; animation with no range issues no steps (todo/40). A single-motor jog with no range is the exception and is not part of this repro. The repro fails on the tree that plays 2000 mm as the stroke.
4. Property repro on the same production stream, started already double-homed. Do not replay the home inside this case. Feed arbitrary position requests and assert every commanded sample stays inside the measured range, the maximum speed, and the maximum acceleration. The repro fails on the tree that follows a request past those limits.
5. In that same animating case, inject TMC UART error states, including overtemperature. The bench does not overheat, so this fault exists only as a host injection. The production thermal and UART path must handle it during the stream.
6. Point `T-MOTION-001` at these repros. `tests/test_show_endstop.cpp` (SE1) stays as the record of the old clamp. It is not the oracle for this rule.

## Acceptance

- Known range, take fits: played millimetres match the file.
- Known range, take larger than the stroke: commanded travel stays inside the stroke and is scaled down.
- Animation ends at 2 s with error still open: the motor takes the new difference. Nothing requires the 4 s interval to complete.
- Double-homed motor, arbitrary requests: the stream keeps running, and position, speed and acceleration stay inside the measured range and the configured limits.
- No host test passes because "the 2000 mm pattern was followed" while the range is shorter or unknown.

## References

- `doc/system_requirements.md` `FR-MOT-017`, `T-MOTION-001`.
- `doc/motion_streaming_whitepaper.md` geometry and start reference.
- todo/40 (range, refuse, fly limits the stroke).
