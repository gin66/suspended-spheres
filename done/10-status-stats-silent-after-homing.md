# status / stats print nothing after homing

Status: resolved (code, 24 Dec)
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
