# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Establish the cause of the accept run-on

Follows `doc/host_testing_lessons.md` §1 and §2.2. Do this before changing the
stop path.

The 2026-12-04 image on AX0 (c30) reached the stop, accepted through the SG
read's `DiagAbort` (`abort=1`, `ev=0`) after DIAG had been high for about 1.2 s,
and kept moving. Nothing in the tree establishes whether that travel is queued
steps draining, the DIAG latch path, or both.

- [ ] On the same rig, capture one CAN home whose log shows: DIAG edge time,
      accept time and source, commanded position and `isRunning` at each poll,
      and the first sample at standstill. Extend the bench log only where the
      current lines cannot show that interval.
- [ ] Write `doc/bench/accept_stop/<run_id>/note.md` with the trace lines and
      the commanded steps between DIAG edge, accept, and standstill.
- [ ] Compare the measured drain with the queue model from
      `hwgate-02-fas-host-harness.md`.
- [ ] State in the note which mechanism produced the run-on, or that the trace
      is insufficient and what it lacks.

Done when the note names the cause with trace line numbers. Do not flash without
an explicit request.
