# One iteration has the order the firmware runs

`tests/test_fly_loop.cpp` checks the effect list. It does not run the
switch in `main.cpp`. After `hostgate-07`, these are tests of `iterate`.

- [ ] A DIAG latch while homing is idle aborts the axis and stops
      playback, sine, and span before any of them is polled.
- [ ] A DIAG latch while homing is busy does not abort. `homing::poll`
      still runs.
- [ ] `tmc` poll is not called on an iteration where homing is busy.
- [ ] Supply-loss disables the axes and reports wait-driver. The next
      idle iteration may retry bring-up. A moving axis does not.
- [ ] `bootloader_pending` returns after the bootloader step. No homing
      poll, no playback poll.
- [ ] Reinit aborts homing, stops axes, disables them, then begins the
      drivers. The node state is idle only when every axis answered.
- [ ] Board id below zero resets the heartbeat timers and sends nothing.
- [ ] The pace is 250 µs while playback or sine is active, otherwise 1 ms.

Done when each bullet is one assertion on `iterate`, and deleting that
branch in `iterate` fails the assertion.
