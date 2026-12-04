# Accept when the DIAG level is high inside the window

The 2026-12-04 image reached the stop and kept moving. The accept was
recorded with `abort=1` and `ev=0` after the level had been high for about
1.2 s (`doc/host_testing_lessons.md`). AX2's earlier homes accepted from
the pin in 2–4 ms (`doc/bench/homing_repeatability/20261122/results.txt`).
That gap is a sequencing decision. It does not need another bench run.

`diagForEval` takes the edge latch and the SG-read abort. It does not take
the level. A level that stays high after the window-open clear produces no
new edge, so the search continues until some later `SgRead::DiagAbort`.

- [ ] `homing::poll` reads `diag_level` every search poll after the window
      is open. A high level aborts on that poll. It does not wait for
      `SgRead::DiagAbort`.
- [ ] Host test, one poll loop, stub only: level rises and stays high, the
      edge bit stays clear, `sg_read` returns `Ok` for 1200 ms of polls.
      The production poll calls `stepper_abort` on the first poll inside
      the open window. Steps commanded after that poll are zero.
- [ ] The same loop with the level low and no edge does not abort.
- [ ] A pre-window edge is still discarded. A level that is high only
      before the window, and low after it, does not abort.

Done when deleting the level read makes `./tests/run.sh` fail on this
test, and the 1200 ms input does not reach accept.
