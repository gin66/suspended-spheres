# CAN show, outputs on — 10-minute record (clean)

The last row of `doc/uart_thermal_test.md`: CAN traffic and real stepping
together, the power stage on, the show stepping inside the stored stroke.
The question is whether the wire engine still holds `rd_fail`, `wr_fail`,
`sg_fail` and `stoplow` at zero while all four axes step and can2040 runs.
Answer: yes for the whole 10-minute record.

## Image and bench state

Production `fly_micro4` from HEAD, stamped `version 0.1.132 build
1798822136 dirty 0` (tag v0.1.132 = commit bdd9286; the tag is local,
origin had no v0.1.13x at flash time). Flashed via `bootsel` +
`picotool load -v -x`; the panel `query` agrees (board 0 online,
version 0.1.132, build 1798822136). Katapult remains absent; the image is
linked at `0x10000000`.

Before the flash the Fly held `fly_micro4_canquiet` with the balls down
(reloads release them). Sequence before the record:

1. HOME ALL (mode 0) from the panel, pressed by the operator: all four
   axes done, zero failed/cancelled/skipped lines
   (`home-all.log`, 116 s capture). Panel span store at that point:
   AX0 25.27, AX1 6.95, AX2 23.94, AX3 24.97 turns.
2. Axis 1's 6.95 turns was anomalous against the other axes and the
   phase-3c values (~24–25 turns). The operator then ran a double home on
   AX1; the turn value was ok again (not read back in this session). The
   fast moves of that double home latched the axis-1 counters described
   below.
3. After HOME ALL and before the operator's double home, a manual
   `stats` showed tmc0 `rd_fail=1 rd_diag=1` (the long axis-0 home
   search, `sg_read=1495`) and the other axes clean, `wr_ok=12`.

Balls at top, zero established, motor power on. Operator at the bench for
the whole sequence.

## Soak

`soak-10min-183106.log`, harness `work/uart_outputs_on/soak_run.py`
(print-only `stats` every 30 s, `temp` every 60 s, no `status`/`sg`
during the play). Play request 18:31:11.4 local; panel `[I][show] play
sine_60s.hbp` 7.1 s later; streaming from ~18:31:19 (`can rx` 238 →
2759 within one second of the play log); harness stop after 600.5 s,
`abort=None`.

Baseline at 18:31:09 (soak start): tmc0 `rd_fail=1 rd_diag=1`, tmc1
`rd_fail=3 rd_diag=3`, tmc2/tmc3 zero, all `ready=1`, `wr_fail=0`,
`mcu_temp_c=49`. The axis-1 `rd_fail=3 rd_diag=3` and the `wr_ok` jump
12 → 48 landed between the post-HOME-ALL query and this baseline: they
are the operator's AX1 double home. `rd_diag` is the read-fail bucket for
a reply interrupted by a DIAG edge (the `else` branch of
`tmc2209::readTransact`), so all five rd_fail of the session are
DIAG-edge interruptions during homing or double-home motion — none is
`rd_badframe`, `rd_nostart` or `rd_stoplow`.

During the 600.5 s record:

- **UART**: every one of the 21 `stats` snapshots in the log shows the
  counters identical to the baseline — axis 0 `rd_fail=1 rd_diag=1`,
  axis 1 `rd_fail=3 rd_diag=3`, axes 2/3 zero; `rd_nostart`,
  `rd_stoplow`, `rd_badframe`, `wr_fail` never nonzero; `ready=1`
  throughout. `rd_ok` rose +604…+605 per axis, the production poll only
  (one DRV_STATUS read per axis per second).
- **Die temperature**: `mcu_temp_c` 51 °C at seven minute marks, 52 °C
  at the last three (final 52 °C). Passive cooling; no thermal line.
- **CAN**: Fly `err=0 drop=0` throughout; `can rx` 238 → 2,395,146 at
  about 4000 frames/s with no stall. Panel `txfail=0` on all 602 can
  lines, `txq` peaked at 33, `rec=0`; `twai_ecc n=2275362` and the bus
  error counters never stepped (historical).
- **No fault**: no playback fault line from the Fly, no `fault board` or
  `[E][show]` line from the panel, no abort condition fired.

The take was scaled to the stored stroke (axis 1 the smallest band after
the re-measure), so the commanded motion stayed inside every range; the
balls moved slowly under power for the full record.

## Harness artefacts, recorded so the summary is not misread

The harness summary block prints `rd_fail +1` / `+3` and `temps 0`. Both
are artefacts of fixed read windows missing late console replies: the
baseline snapshot parsed empty (deltas were computed against zero) and
the temp list stayed empty while the log carries 10 `mcu_temp_c` lines.
The raw log is authoritative: baseline equals final, counters never
moved. `soak_run.py` now reads each response until quiet (read-until-quiet
helper) for future runs.

## Comparison

The morning production image (`v0.1.129`, build 1798736023) had shown
`rd_fail` in the tens to low hundreds, mostly `rd_stoplow`, before any
soak. This image under a full four-axis stepping show with CAN running
shows none of that: zero movement over 600.5 s. The quiet, one-axis,
die-temperature and four-axis rows (no CAN) were also zero; CAN plus real
stepping does not move the counters either.

## Left on the bench

The Fly holds the production `fly_micro4` v0.1.132 image, outputs on,
axes homed (balls at top), show stopped. Span store: AX0 25.27, AX2
23.94, AX3 24.97 turns, AX1 re-measured by the operator's double home
(value not read back here). `work/handover.md` carries the session state.