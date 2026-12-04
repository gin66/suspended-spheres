# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Run FastAccelStepper 2.0.2 on the host

Gap: `doc/host_testing_lessons.md` §2.1/§2.2 and §4.1 option 2. The stop
mechanism that failed is inside FastAccelStepper, which `motion_core_tests`
does not compile.

The pinned 2.0.2 source already ships a PC backend: `src/pd_test/` and
`extras/tests/pc_based/` under
`rp2040/.pio/libdeps/fly_micro4/FastAccelStepper` (version 2.0.2). Do not copy
it into `lib/` and do not reimplement it.

- [ ] Add a host target that compiles that backend from the PlatformIO-pinned
      source and runs the PC queue tests, including
      `extras/tests/pc_based/test_31.cpp` (the `forceStop` /
      `forceStopAndNewPosition` admission latch).
- [ ] Add one scenario shaped like the accept path: queue the search move,
      `forceStop()`, `resumeCommands()`, then the backoff move; separately
      `forceStopAndNewPosition(0)` with no resume. Assert which queued steps
      execute, when the queue empties, and whether the next move is accepted.
- [ ] Wire it into `./tests/run.sh`. If the pinned source is absent, skip with a
      named reason; never report success silently.
- [ ] Record the source path and version the harness actually compiled.

Done when the real library's admission latch, queue drain, and
`setCurrentPosition` semantics execute in the host run.
