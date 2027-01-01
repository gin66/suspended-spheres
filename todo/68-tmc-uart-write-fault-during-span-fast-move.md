# 68 — TMC0 UART write fault aborts a serial double-home during the fast move

Status: open. Regression observed on the bench on 2026-12-31 during the
todo/39 HW check. Fly is v0.1.129 build 1798736023; panel is v0.1.131.
The Fly side did not change today.

## Observed

A Fly serial `span run 0 200` (serial double-home on AX0, the documented
bench path) failed after ~88 s with `SPAN board 0 axis 0 turns 25.28
status 1`. The operator saw the axis make a **hop on the fast move down to
the bottom and then did not make the fast move up**.

Immediately after:

```
home: state=fault axis=- ma=300 speed_hz=2000 sgthrs=90 max_steps=640000
  home_steps=0 sg=202 sg_min=8 sg_max=254 sg_read=953 sg_fail=817
  reason=mode
```

`reason=mode` is raised by `setSpreadCycleRetry()` in
`lib/homing_core/src/homing_core.cpp` (`startSearch`/`startMeasure`): a
TMC setup write failed. During the `span_measure` FastDown/FastUp phases
only `stepper_axes` moves run; no homing/TMC setup write should be
required there. A fault reported at that point is therefore suspicious.

Earlier the same session had a 1.5 s `status 1` at Homing setup (before
motion) after a reinit, and one clean `status 0 turns 25.27`. TMC0 UART
is marginal on this bench:

```
tmc0@0: rd_ok=6100 rd_att=9043 rd_fail=2943 rd_nostart=110
  rd_stoplow=2832 rd_diag=1 rd_badframe=0 wr=892 wr_ok=104 wr_fail=10
  ifcnt=0x74 checks=3 mism=1 pending=0
```

Repeated `status 0` alternates `ready online` / `ready offline`; `scan`
sometimes answers addresses 2 and 3 only. A later reinit printed all four
drivers `ready`, `driver power ready`.

## How to detect a TMC UART failure today

Bench console (Fly serial, 115200), read-only unless noted:

- `scan` — GCONF read on addresses 0..3; silence is a failed reply.
- `status [axis]` — last transaction state (`online`/`offline`) and
  DRV_STATUS; repeated calls expose intermittent failures.
- `stats [axis]` — counters: `rd_ok`/`rd_att`/`rd_fail`, `rd_nostart`,
  `rd_stoplow`, `rd_badframe`, `rd_diag`, `wr`/`wr_ok`/`wr_fail`,
  `ifcnt`/`checks`/`mism`. A growing `rd_fail`/`wr_fail` or new `mism` is
  the UART evidence. `mism` is the IFCNT write-count check.
- `home status` — homing fault reason (`mode` = spread-cycle setup write,
  `current`, `sgthrs`, `tcoolthrs`) and SG read/fail counts.
- `reinit` (changes state: disables axes) — re-runs the four-driver
  bring-up and logs each register write/readback.

There is no panel-visible or CAN-reported TMC UART health counter yet;
the production symptom is only the generic homing fault reason.

## Hypotheses to check

1. **Unexpected TMC setup during fast move.** Instrument the span state
   machine and homing controller together: log every phase transition and
   every TMC write/failure with timestamps. Prove whether a
   `startSearch`/`startMeasure` setup call happens during FastDown/FastUp
   (e.g. the homing controller is polled/restarted, or FinalHome starts
   early) or whether the fault is stale from another phase.
2. **Concurrent UART use.** `tmc2209::poll()`/health refresh or a status
   query may overlap the span fast move. Check on the real Fly whether a
   UART read/write is in flight when `setSpreadCycleRetry` fails.
3. **Real UART corruption.** TMC0's read failure rate is well above its
   earlier ~6.7 % baseline and `mism` is nonzero. Check EMI from the fast
   move / motor current, SENDDELAY, and the shared UART line; compare
   `stats 0` before/after a fast move with no homing setup.
4. **Hop at the bottom.** Confirm the FastDown end position and the
   `-steps_up` direction; the operator's hop at the bottom may be a failed
   FastUp start or a TMC setup/restore side effect, not a motion-profile
   error.

## Work

1. Add bench-only or always-on log evidence (phase + time + register
   operation + fail) around span fast moves and homing setup so the fault
   site is unambiguous; keep the production image lawful under the tag
   rules.
2. Fix the fault attribution/sequence so a pure FastDown/FastUp phase
   never issues or faults on a TMC setup write; if a TMC write genuinely
   fails, fail cleanly before/after the move, not mid-profile.
3. Decide and implement UART-failure detection/visibility for production:
   preserve counters, log the first failure, and report it distinctly from
   `mode` in health/diagnostics so a bench incident can be diagnosed
   without attaching a serial console.
4. Add a host repro that fails on the current sequence and passes after
   the fix; re-test `span run 0 200` on the bench with `stats 0` before and
   after and confirm the fast down/up completes (or faults with the clear
   UART reason and no hop).

## Acceptance

- A serial double-home (`span run 0 200`) completes the fast down and fast
  up without a TMC setup fault during those phases.
- If TMC UART is lost, the failure is reported as a UART failure with
  counters/log evidence, not an unexplained mid-move `reason=mode` hop.
- The detection path (`stats`, `home status`, production health/log) is
  documented in `doc/bring_up_test_spec.md` / the homing documentation.
- Host tests green and bench evidence recorded.
