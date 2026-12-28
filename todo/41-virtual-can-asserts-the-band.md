# 41 — Virtual CAN asserts the band

Status: open. Depends on todo/40.

## Defect

The harness passes the endstop bug.

- `VC1` (`tests/test_virtual_can.cpp`) runs `fly_loop::iterate`. Its `geometry()` returns a zeroed struct. It asserts `fault_flags() == 0` and `timed_calls > 0`. A missing fixture `return 0`s.
- `SYS1` (`tests/test_system.cpp`) never calls `fly_loop::iterate`. A copied panel talks to `show_node_tick`. Success is "step total matches the HBP." A missing fixture `return 0`s. An endstop run is a pass.
- `SE1` calls `mc_step_chunk` itself and its stub already has the bench span. `T-MOTION-001` cites it as the proof of `FR-MOT-017`.

## Work

Use the existing `test_virtual_can.cpp` loop. Do not write a second simulator.

1. `VC1` with the zero geometry: `timed_calls == 0` and the node faults. A missing golden file fails the test.
2. New case on that same loop: one geometry frame with the stored bench span, then the golden windows. BSP step sum stays inside that span. A 1900 mm command faults and adds no steps.
3. `SYS1` is not a Fly end-to-end test. Remove that claim from `doc/motion_streaming_tdd.md` and `doc/system_requirements.md` `T-MOTION-001`. Point `T-MOTION-001` at the two cases above.
4. Same two cases for jog and sine through `fly_loop::iterate`.

## Acceptance

- Current tree: case 1 fails (`VC1` requires steps).
- After todo/40: case 1 passes, case 2 fails on the unclamped tree and passes once the gate holds.
- No host test remains whose pass condition is "the 2000 mm pattern was followed" while the band is unset.
