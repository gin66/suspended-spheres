# status / stats print nothing after homing

Status: resolved (code 24 Dec; HW repro 28 Dec on v0.1.105 — status/stats
print after homing/cancel)
Group: bench-console (bench console interpreter)

## Observed

Bench run after homing attempts:

- `status ß` → "bad axis" (a UTF-8 typo in the typed line — not a bug).
  `status 0`, `status 1`, bare `status` and `stats 0`: no driver
    line at all (no output).
- A bare help then shows the "tmc0..3" trailer, and `reinit` prints
  only "reinit requested".

## Hypothesis

tmc2209::refresh() makes its reads through readTransact(), which returns
false immediately while a global s_diag_aborted flag is set (set during
homing SG reads, cleared only by takeDiagAborted() inside op_sg_read).
After a home is cancelled/faulted, the flag may stay set forever so
refresh() never reads anything and printDriver prints stale/empty state.

## Next step

Check s_diag_aborted clearing paths on cancel/fault/reinit; reproduce:
run home, stop it mid-way (home 1 / a cancel), then status <axis>.

## Resolution (24 Dec session)

- The hypothesis was correct in shape: gating every read on `s_diag_aborted`
  made status/stats print nothing forever after any homing DIAG abort. The
  gate is removed from `readTransact` (`lib/tmc2209/src/tmc2209.cpp` carries
  the comment); the flag now belongs only to armed (stop_on_diag) reads and
  is consumed by `takeDiagAborted()` in `op_sg_read`, cleared before each
  armed read and set only when the latch actually fired.
- Plain refresh()/printDriver() reads therefore always run; cancel/fault/
  reinit cannot strand the flag into a silent status.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- `readTransact` carries no `s_diag_aborted` gate, with the bug recorded in
  a comment (tmc2209.cpp: gating every read on the stale flag "made
  status/stats print nothing forever after any homing DIAG abort" and
  counted phantom read_diag failures).
- Flag lifecycle: an armed (stop_on_diag) read clears the flag before the
  read and sets it only when the latch fired (`readRegister`);
  `op_sg_read` consumes it via `takeDiagAborted()` -> `SgRead::DiagAbort`
  (fly_bsp_hw.cpp); `takeDiagAborted` is read-and-clear.
- Host tests pin both halves: the armed-abort test asserts
  `takeDiagAborted()` true-then-false; test_bench_tools asserts "a plain
  read (refresh/status) must not be blocked by a stale flag" (armed read
  with trip -> consume -> plain `readRaw` succeeds). 656/656 pass.
- HW repro of the original symptom scenario (doc/bench/
  todo10_status_after_cancel_20261228.log): `home 1` -> `stop` mid-move ->
  `status 1`, `stats 1` and bare `status` all print full lines
  (tmc1@1 ready online …; stats rd_ok=14371 rd_diag=4). The silence does
  not reproduce.
- Side observation filed separately as todo/33: tmc1 now reads
  `ola=1 olb=1` (drv=0x800800c0, sticky) — print-only, no production
  consumer; the same pattern exists in the November bench logs on a
  healthy M0, so it predates today and is a mapping/semantics question,
  not a todo/10 regression.
