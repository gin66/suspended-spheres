# Work order — todo/40 + todo/41

Status: reset. Implementation has not started.
Baseline: `7c4b930` on `main`.

## Discarded

G0 and G1 (`e3596a5` through `8b1787f`) are off `main`. They tested a
different rule: unknown band faults and emits no steps, and a command past
the stored band faults and emits no steps. That rule is withdrawn. Do not
restore `tests/test_band_gate.cpp` or the G1–G8 prompts.

The commits are only in the local reflog. Do not restore those prompts.
The one replacement is `work/prompts/quality-40-41.md`.

## The rule

`FR-MOT-017` in `doc/system_requirements.md` (v5.7) and the geometry
section of `doc/motion_streaming_whitepaper.md`. In short:

1. Homing has no range and no valid stroke.
2. A single home sets the zero. With a stored range, that is the stroke.
3. A double home measures the range, and that range is the stroke.
4. Animation, sine and any command that moves more than one motor stay inside the stroke. No range on any of those motors: that run is refused, on the node and on the panel.
5. One exception. A manual command to a single motor (jog or move-to): no range runs as requested, and a person supervises it; a known range stays inside that stroke. A later panel change marks the unbounded move as unsafe by color. The color is not part of this work.
6. Range known: the animation is playable. A take that fits plays as authored. A larger take is scaled down, speeds included.
7. A double-homed motor accepts any streamed request, including an arbitrary one. The commanded motion stays inside the measured range, the configured maximum speed, and the configured maximum acceleration. The stream is not refused because a sample asks for more.
8. Each motor reduces position and speed error toward the animation with a time constant of about 4 s. That time is not a deadline. An animation that ends sooner leaves a new error, and the motor reduces that one.

Todo/40 is items 1–5. Todo/41 is items 6–8 and the host repro. The property in item 7 is the host check for this class of bug: arbitrary requests in, limits held on the production stream.

## Host cases

Three starts. A case does not walk unhomed → range defined → animating.

1. **Unhomed.** No zero and no range. Homing runs. StallGuard and the endstop are a recorded trace (`tests/test_homing_replay.cpp` is the pattern) or a synthetic trace. Animation and multi-motor motion issue no steps. A single-motor jog or move-to runs as requested.
2. **Range defined.** The test sets the zero and the measured range. It does not replay the home. A single-motor command stays inside the stroke. The panel does not start a show when any motor it would move has no range.
3. **Animating.** The test starts already double-homed and inside a stream. Arbitrary position requests stay inside the measured range, the maximum speed, and the maximum acceleration. A fitting take keeps its millimetres; a larger take is scaled down. The same case injects TMC UART error states, including the overtemperature status. A bench run does not overheat, so this fault is a host injection. The production thermal and UART path handles it.

## How to implement

One implementation session, then one quality session. No architect, tester or developer prompts. Those G1–G8 prompts belonged to the withdrawn fault rule.

Host only, no upload. `./tests/run.sh`.

1. Implementation. Write the host repro from the acceptance in `todo/40-stroke-from-range.md` and `todo/41-scale-and-track.md`. Show it failing on this tree before any production edit. This tree plays the 2000 mm scale as a stroke. Then change production code until the repro and the rest of the suite pass.
2. Do not add a fault for "target past the stroke". With a known range, hold a manual move at the stroke. Scale a too-large take. A double-homed motor keeps any streamed request inside the measured range, the maximum speed, and the maximum acceleration. Refuse animation and multi-motor motion when a range is missing. A single-motor jog or move-to with no range runs as requested.
3. Quality. A separate session runs `work/prompts/quality-40-41.md`. It reverts only the production edit, shows the new cases failing, and writes the verdict to `work/40-41-worklog.md`. It does not fix the code.

Stop the implementation session when the suite is green. A quality FAIL returns to implementation. Moving either todo to `done/` waits for a quality PASS and a supervised bench run.
