# Tests that pretend to guard homing

Contract: `doc/motion_streaming_whitepaper.md` §5.7.
Why: `doc/rp2040_audit.md` §4.4 and §5.
Test rule: `doc/motion_streaming_tdd.md` §15.

Do not add a new expected `SGTHRS` byte. Do not add a new expected span margin.

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] `TRACE` and `TRACE-PRE` call the production blanking predicate (pre-window ignored, in-window accepts) on the recorded samples, or they are deleted. A division of the last travel by 3200 is not a homing test.
- [ ] `TRACE-10X` stops grading `adaptive_sgthrs_free_mean` as the live accept rule. Keep the fixture as a recording. The assertion that remains is one the live path still claims (the recorded accept travel is inside the cap, the recorded DIAG is after the blank). State that in the test comment.
- [ ] The captured-SG replay keeps `next <= reg` only as a property of `adjust_sgthrs`. A missing fixture fails the test. Skipping a missing file is a false pass.
- [ ] `HC5` calls `adjust_sgthrs` (or the band function it wraps). The 10% expression is not reimplemented in the test.
- [ ] `TIMING` keeps its spreadsheet check and its name stops implying `homing.cpp` was measured. Rename it to the quantity it computes.
