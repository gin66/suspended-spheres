# DIAG window clear belongs to `homing_core`

Contract: `doc/motion_streaming_whitepaper.md` §5.7.
Why: `doc/rp2040_audit.md` §4.3.
Test rule: `doc/motion_streaming_tdd.md` §15.

The one-shot clear at `homing.cpp` 541–544 moves next to the phase step that
decides the window. `homing.cpp` applies `diag_clear` when the core asks for
it, once.

Done when `./tests/run.sh` exits 0. Do not flash. Do not add another
`SGTHRS` constant check.

- [ ] Rewrite `OVR8` so it fails on the parent of `c5dc342`: an edge latched before the window is discarded, and the test does not call `diag_clear` itself. An edge after the window stays pending through an `SGTHRS` write and accepts once. The production function under test is the one `homing::poll` calls.
- [ ] Delete the clear from `homing.cpp`. `poll` applies the core's clear request. Removing the apply line fails the rewritten `OVR8`.
- [ ] `OVR1` stays a statement about `write_sgthrs` leaving the latch set. Add one assertion on the poll path that a pre-window edge does not accept.
