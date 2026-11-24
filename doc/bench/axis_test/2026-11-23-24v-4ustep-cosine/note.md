# 24 V cosine envelope — AX1 c50, AX2 c80

Supply 24 V; full NEMA-17 on all axes; 300 mA run/hold; SpreadCycle;
2 cycles per point; stop at the first failure. The directory name keeps the
original `4ustep` label; the AX2 run below is 16 µstep.

## Geometry

Measured by double home (opposite-direction full excursions), 300 mA,
4 µstep:

| Axis | Spool | C (mm) | N (turns) | L (m) | span |
|------|-------|-------:|----------:|------:|-----:|
| AX1 | c50 | 50 | 64.01 / 64.45 | 1.600 / 1.611 | 65 |
| AX2 | c80 | 80 | 44.07 / 44.24 | 1.763 / 1.770 | 45 |

`AXES` uses L = 1.6057 m (AX1) and 1.7662 m (AX2); the cosine amplitude is
`L/2 − 50 mm`: 753 mm (AX1), 833 mm (AX2), i.e. the crest is 50 mm below the
top and the lower point 50 mm above the bottom.

## AX1 c50 — 4 µstep, SpreadCycle, amp 753 mm

`20261124T002237_ax1_c50_m4.jsonl`, `summary_ax1_m4.csv`.

| T | check-home Δ | verdict |
|---:|---:|---|
| 6.0 s | −8.16 mm | pass |
| 5.0 s | +15.59 mm | pass, marginal |
| 4.0 s | +1460.28 mm | **fail**, lost sync; weight dropped, check home recovered it (accept 24,642 steps) |
| 3.5 s and below | — | not run (`--stop-on-fail`) |

The `pwm` values in this SpreadCycle run (237/255) are not applicable; the
chopper is fixed off-time, not a PWM duty. PWM_SCALE is only a StealthChop
voltage-limit signal.

A StealthChop 6 s point (amp 753) completed with `max_pwm=147`
(`20261124T211634_ax1_c50_m4.jsonl`); the run was aborted during the check
home, so no delta was written.

## AX2 c80 — 16 µstep, SpreadCycle, amp 833 mm

`20261124T212656_ax2_c80_m16.jsonl` (the `summary_ax2_m16.csv` was
later overwritten by the 9 s requirement point below).

| T | check-home Δ | verdict |
|---:|---:|---|
| 6.0 s | −1.68 mm | pass |
| 5.0 s | −17.30 mm | pass |
| 4.0 s | +6.32 mm | pass |
| 3.5 s | −16.08 mm | pass |
| 3.0 s | +15.90 mm | pass, marginal |
| 2.5 s | +1564.7 mm | **fail**, lost sync; weight dropped, check home recovered it (accept 65,792 steps = 1645 mm) |
| 2.0 s | — | not run (`--stop-on-fail`) |

Requirement point (nominal maximum): T = 9.0 s, amp 833 mm, 0.58 m/s,
16 µstep — pass, Δ −6.15 mm, homes 2 402 / 2 392 / 2 958 steps, `src=pin`.
Log `20261124T221425_ax2_c80_m16.jsonl`, `summary_ax2_m16.csv`.

The 2.5 s start home false-accepted once via SG (1610 steps vs
2,400 expected, 0.57 turn) and was retried (3183, then 2,397, `src=pin`).
That is the known AX2 false-top mode, now also seen at 16 µstep.

## AX2 c80 — 32 µstep (fixed)

Two issues surfaced in the first attempt: the homing ran at the 4 µstep rate
(`HOME_HZ = 500`; 15.6 full-step/s at 32 µstep), which false-accepted at
≈41 mm; and the last sine chunk could be shorter than the 200 µs / 3200-tick
minimum (138 µs at T = 6 s). After scaling the homing to 125 full-step/s
(4000 µstep/s, 128 000 µstep/s²) and merging the final partial chunk in
`sine.cpp`, the reference home reached the real top (accept 31,685 steps =
396 mm; short start 4,793 = 60 mm), and the sine ran.

`20261124T220219_ax2_c80_m32.jsonl`, `summary_ax2_m32.csv`:

| T | check-home Δ | verdict |
|---:|---:|---|
| 6.0 s | −3.24 mm | pass |
| 5.0 s | −12.04 mm | pass |
| 4.0 s | +11.51 mm | pass |
| 3.5 s | −6.84 mm | pass |
| 3.0 s | +1.91 mm | pass |
| 2.5 s | +1743.56 mm | **fail**, lost sync; weight dropped, check home recovered it (145,893 steps = 1824 mm) |
| 2.0 s | — | not run: 209 k step/s > 200 k ceiling |

The 2.5 s failure is at the same physical speed as the 16 µstep run
(2.09 m/s), so the c80 limit is the motor/voltage, not the microstep or the
chunker. 32 µstep is usable to 3.0 s after the fixes.

A *chunk* is a timed step segment (≤ 128 steps, 200–2000 µs, 3200–65535
ticks) queued to `FasTimed`. The show streams 2 ms chunks from the panel to
the nodes; the bench sine uses the same chunker. The chunk is sized
`128 / v_peak` to keep it within 128 steps; the final partial chunk is now
merged into the previous one when it would be below 200 µs.

## Findings

- At 24 V / 300 mA the c80 envelope is 3.0 s (v_peak 1.74 m/s) pass,
  2.5 s (2.09 m/s) fail; the c50 is 5.0 s (0.95 m/s) marginal,
  4.0 s (1.18 m/s) fail.
- Both failures are lost synchronism at speed, not acceleration:
  `a_peak` is 1.86 m/s² at the c50 4 s point and 5.26 m/s² at the c80 2.5 s
  point (0.19 g and 0.54 g), below the 0.8 g mechanical limit.
- The AX1 4 s/5 s failures were not chunk faults: those cosines completed
  (`done=true`); the check-home lost steps. The chunk bug only aborts after
  the last chunk.
- The larger c80 drum lowers the motor speed for a given load speed, so its
  usable speed is about 1.8× the c50 at the same current.
- Requirement check (ASM-015): nominal fast 2 m in 4–5 s = 0.44–0.59 m/s
  (MUST); optional 2–3 s = 0.8–1.3 m/s (welcome; the 2 s end is a stretch,
  not required). The c80 passes 9.0 s (0.58 m/s nominal), 4.0 s (1.31 m/s) and
  3.0 s (1.74 m/s) at 16 µstep, and 3.0 s at 32 µstep. Both cover the required envelope; 2.5 s
  and faster are outside it.
- StealthChop and SpreadCycle are audibly similar while moving; the quiet
  benefit of StealthChop is at standstill.
