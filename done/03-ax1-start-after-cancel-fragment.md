# AX1 home: rejected (busy) then a mid-phase fragment

Status: resolved (code 24 Dec; HW cancel-then-restart repro 28 Dec on v0.1.105)
Group: homing-ax1 (AX0/AX1 asymmetry)

## Observed

Bench run, `home 1`:

- First line: "rejected (busy, not ready, or axis running)".
  The three failure causes are lumped into one message.
- Subsequent lines start mid-phase: no `pre_down steps=… measure=…
  settle=…` line; the first visible sample is already t≈500, sg stuck
  at exactly 116 with thr drifting down (180 → 178).
- SG is frozen per-phase and then drifts the threshold only by ~2,
  consistent with `adjust_sgthrs` stepping slowly.

## Hypotheses

1. A previous home (cancelled or faulted) left the controller busy, so
   `homing::start` refuses — but then a stray poll of the old phase still
   logs samples, or start proceeds without printing its header.
2. The `pre_down` log line is dropped when Serial TX has no room
   (`logRoom()`), so the header goes missing while later lines fit.
3. SG_RESULT is stale (see 02) and the adjust loop crawls.

## Next step

Reproduce a cancel-then-restart sequence; split the reject message into
busy / driver-not-ready / stepper-running so we can see which gate fired,
and make the phase-start log unconditional or surface dropped lines.

## Code-side status (24 Dec session)

- Reject reasons are split at both surfaces: `homing::start` records
  `StartReject::{Busy,InvalidMask,NotReady,Running}` + axis (`lib/homing`),
  the bench console prints "rejected (busy / axis N not ready / axis N
  running / invalid axis mask)" and the CAN `handleHome` path prints the same
  with the mask (`fly_iterate.cpp`). See todo/09.
- Phase-start headers are critical lines: `emitCritical` holds them in a
  4-entry FIFO and flushes on later polls when TX room returns (HC17), so a
  missing `pre_down` header can no longer happen silently (todo/12).
- A cancelled search cannot leak stray samples: `poll()` samples only in
  Search/Measure, and `start()` refuses while `CancelWait` is busy.
- Remaining: reproduce the cancel-then-restart run on the bench to confirm
  the observed fragment is gone with the current firmware.

## HW verification 2026-12-28 (v0.1.105 build 1798450108, port /dev/cu.usbmodem11343101)

Cancel-then-restart repro (doc/bench/todo03_cancel_restart_20261228.log):
`home 1` -> mid-retract `stop` ("cancelled") -> immediate `home 1`.

- Rejects are split: a redundant start while a home ran printed
  `home: rejected (busy)` — the lumped "busy, not ready, or axis running"
  message is gone (todo/09 code side confirmed on HW).
- No mid-phase fragment: every start printed the full
  `pre_down steps=1273 measure=1146 settle=1059` header before samples;
  no header-less t≈500 stream, no frozen-sg drift (todo/12 critical FIFO
  confirmed; SG also live — 134→198, 232→262 in the same traces, todo/02).
- No stray samples from the cancelled phase: after `cancelled`, output came
  only from the actually-running home; both completed runs reached
  `accept` → `ok home_steps=-1528`.
- Host coverage for cancel-then-start exists (test_homing_controller HC6);
  656/656 host tests pass on this tree.

The 24-Dec code-side status stands; the observed fragment no longer
reproduces. Closed.
