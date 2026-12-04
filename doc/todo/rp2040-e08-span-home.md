# One home entry, and the span fast move

Contract: `doc/motion_streaming_whitepaper.md` §5.7.
Why: `doc/rp2040_audit.md` §4.5.

Done when `./tests/run.sh` exits 0. Do not flash. Do not add a new expected
span margin.

- [ ] Move the mm/s→Hz conversion and the 1000 Hz floor from `span_measure_bsp.cpp` into `span_measure`. The host test passes a known steps/mm Q16 and `fast_speed_mm_s` and asserts the Hz. Delete `fast_speed_hz = 10000` from `tests/span_measure_bsp_pc.cpp`. The firmware BSP applies the number the library returns.
- [ ] One test starts a span whose final phase is the band-calibrated home, and one test starts a CAN home with the same geometry. Both enter `homing_core` with `pre_down_steps > 0` and the final pre-down not along the search. The test runs `begin` / `poll` of that phase machine. It does not plant a `PhaseInput` and stop. `span final full home` either becomes that test or is deleted.
- [ ] `span_measure_bsp.cpp` `op_homing_start` calls `homing::start` with the config the library built. It does not assemble a second config.
