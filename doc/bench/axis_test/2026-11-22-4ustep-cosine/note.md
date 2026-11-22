# 4 µstep cosine envelope — AX0, 2026-11-22

Supply: **20 V** bench supply for all runs. 24 V is available next session;
the StealthChop `PWM_SCALE = 254/255` result is a 20 V voltage-headroom
limit and must be re-run at 24 V. The SpreadCycle boundary may also move.

Firmware: worktree `fly_micro4` (mm-aware homing/cosine, `pos`, true-mm
backoff, 10 s hold at the stop before retract, microstep-aware sine scale).
The flashed image at power-down was this build. Two source fixes were built
after the last flash but were not reflashed: the unconditional home
`microsteps` field and the one-shot `diag->stop` log. They do not change the
runs above (the tests always passed `backoff_mm`/`circ_mm`); flash the
committed build before the next session.
AX0 c30: `C = 30 mm`, measured one-way `L = 1.4835 m`, cosine peak
`A = 690 mm` (`L/2 − 50 mm`), 4 µstep, one microstep for home, moves and
cosine. Every test: reference home, then **home at the test start**, verify
`pos = −800` (30 mm), move to the crest `L/2 − A`, cosine, check home.
10 s hold before retract and 10 s after the home.

## Timing cross-check (600 mA SpreadCycle)

| T | wall | expected `2T` | Δ | firmware `v_peak` | `2πA/T` |
|---:|---:|---:|---:|---:|---:|
| 8 s | 16.008 s | 16.000 | +8 ms | 541.92 | 541.92 |
| 7 s | 14.009 s | 14.000 | +9 ms | 619.34 | 619.34 |
| 6 s | 12.007 s | 12.000 | +7 ms | 722.57 | 722.57 |

No period/chunk/scale mismatch.

## Results

| mode | micro | current | T | v_peak | full-step/s | STEP/s | check delta | verdict |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Spread | 4 | 300 | 8 s | 0.542 m/s | 3.62 k | 14.5 k | +0.34 mm | pass |
| Spread | 4 | 300 | 6 s | 0.723 | 4.82 k | 19.3 k | +324 mm | fail |
| Spread | 4 | 600 | 8 s | 0.542 | 3.62 k | 14.5 k | −37.9 mm | marginal |
| Spread | 4 | 600 | 7 s | 0.619 | 4.13 k | 16.5 k | +4.5 mm | pass |
| Spread | 4 | 600 | 6 s | 0.723 | 4.82 k | 19.3 k | +139 mm | fail |
| Spread | 16 | 300 | 8 s | 0.542 | 3.62 k | 57.8 k | +0.11 mm | pass |
| Spread | 16 | 300 | 7 s | 0.619 | 4.13 k | 66.0 k | — | `chunk steps` fault |
| Stealth | 4 | 300 | 9 s | 0.482 | 3.21 k | 12.8 k | +7.1 mm | pass |
| Stealth | 4 | 300 | 8 s | 0.542 | 3.62 k | 14.5 k | +10.5 | pass |
| Stealth | 4 | 300 | 7 s | 0.619 | 4.13 k | 16.5 k | +13.7 | pass |
| Stealth | 4 | 300 | 6 s | 0.723 | 4.82 k | 19.3 k | +5.1 | pass, PWM 254 |
| Stealth | 4 | 300 | 5.5 s | 0.788 | 5.25 k | 21.1 k | — | PWM 255 abort |

## Findings

- **SpreadCycle AX0:** last pass 7 s, first fail 6 s (600 mA). `T_min ≈ 7 s`.
  Raising the current from 300 to 600 mA did not move the boundary; the 6 s
  loss fell from 324 to 139 mm but still failed.
- **StealthChop AX0:** T = 6 s passes with `PWM_SCALE = 254`, i.e. the
  voltage-mode regulator is at its ceiling; T = 5.5 s aborts at 255. The
  measured limit is voltage headroom at 20 V, about 19–21 kSTEP/s, not the
  free-run StallGuard figure. At 24 V the same speed needs less PWM, so this
  boundary should move.
- **16 µstep:** the firmware faults `chunk steps` at T = 7 s (66 kSTEP/s)
  because the cosine chunk is capped at 128 steps / 2 ms. The motor is not the
  limit; 16 µstep lowers the usable speed. 4 µstep is required.
- **Unit note:** the 18/74 kstep/s figures in the TMC section are STEP rates
  at 1/16, not full-step rates. The 1/16 free-run event corresponds to
  ≈1.1/4.6 k full-step/s, and at 4 µstep the same STEP rate is 4/16 of that.
  The loaded Stealth run reached 4.8 k full-step/s (19.3 kSTEP/s at 4 µstep)
  at the 20 V PWM ceiling, so the 18 k event is not the loaded Stealth limit.
- **AX0 endstop hang (2026-11-22):** the Stealth T=5.5 abort left the axis
  hanging at the endstop. The check home ran to its travel limit
  (`pos = 77820`, reason `travel limit before stop`, `ola=olb=1`). The axis
  was stopped, the operator found it hanging at the endstop, and the whole
  setup was powered down for the day. The thread/spool must be freed and the
  axis re-referenced before the next session.

## Data

Key logs in this directory:

- SpreadCycle 300 mA: `20261122T213641_ax0_c30_m4.jsonl`
- SpreadCycle 600 mA: `20261122T214602_ax0_c30_m4.jsonl`
- SpreadCycle 16 µstep: `20261122T215210_ax0_c30_m16.jsonl`
- StealthChop T=35..20 s: `20261122T215725_ax0_c30_m4.jsonl`
- StealthChop T=15..11 s: `20261122T220759_ax0_c30_m4.jsonl`
- StealthChop T=9..6 s: `20261122T221239_ax0_c30_m4.jsonl`
- StealthChop T=6/5.5 s and endstop hang: `20261122T221807_ax0_c30_m4.jsonl`


## Not measured

- AX1 (c100): invalid — the load hit other objects.
- AX2 (d40): not run at 4 µstep; the known 4 µstep false-top mode and the
  gravity ceiling (`T ≥ 1.86 s` at A = 855 mm) still need a verified run.
