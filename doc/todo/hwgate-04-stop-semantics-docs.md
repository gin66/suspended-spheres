# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Stop semantics from the measurement

Gap: `doc/host_testing_lessons.md` §5 bullets 1 and 3. These claim
`forceStopAndNewPosition` "drops the backoff" without a citation:

- `lib/stepper_core/include/stepper_core.h:27-46`
- `rp2040/src/hw_untested/fly_bsp_hw.cpp:100-115`
- `doc/motion_streaming_whitepaper.md` §5.7 and §5.10

- [ ] Use the `hwgate-02` results and the library source
      (`FastAccelStepper.h` forceStop/resume comments and
      `extras/tests/pc_based/test_31.cpp`); do not re-derive from the current
      code or from the test double.
- [ ] State the real contract: `forceStop()` drains the queued steps and bounds
      standstill to about 20 ms; both stops set the admission latch;
      `resumeCommands()` clears it; `forceStopAndNewPosition()` also rebases the
      position and empties the queue.
- [ ] Give the accept path's choice a measured justification, or change the
      choice to match the measurement.
- [ ] Rewrite or remove every comment that describes the old model.

Done when each claim cites a library line or a `doc/bench/` measurement, and no
claim rests on the test double.
