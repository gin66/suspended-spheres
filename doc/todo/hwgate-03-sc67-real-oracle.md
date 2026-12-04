# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# SC6/SC7 must be judged by the real library or a trace

Gap: `doc/host_testing_lessons.md` §2.2 and §5 bullet 2. SC7 shows that the
`ContractDouble` in `tests/test_stepper_core.cpp` was written to reject
`forceStopAndNewPosition`; it says nothing about FastAccelStepper 2.0.2.

- [ ] Replace the double as oracle with the FAS backend from
      `hwgate-02-fas-host-harness.md`, or with the `hwgate-01` trace where the
      effect is hardware timing.
- [ ] Keep only the application policy the library cannot answer: the accept
      path calls `forceStop` then `resumeCommands`, never `getCurrentPosition`,
      and passes the accepted position to `setCurrentPosition`.
- [ ] Do not assert that `forceStopAndNewPosition` is "forbidden" unless
      `hwgate-01`/`hwgate-02` measured why the alternative fails.
- [ ] Show the replacement test failing on `275a384` (the parent of the rebase
      change) and record that command and output in the commit message.

Done when the test can fail on a real library change and its oracle is not a
reimplementation of the code under test.
