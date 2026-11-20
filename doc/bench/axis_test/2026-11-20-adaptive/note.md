# Adaptive StallGuard homing — 2026-11-20

Fly-Micro4, firmware `c978ccf` plus the adaptive-threshold change, 300 mA,
2000 step/s, StealthChop, `TCOOLTHRS = 0xFFFFF`, `stall_hold_ms = 10`.

## Method

1. Move 30 mm down (free path).
2. Search up; ignore DIAG for 40 mm: 20 mm speed settle, 10 mm gap.
3. Measure `SG_RESULT` over 30..40 mm (20 ms reads).
4. Set `2·SGTHRS = free_min - 20 % of (free_max - free_min)`; write while
   moving; blank DIAG ~20 ms.
5. DIAG edge (ISR-latched, ~1 ms poll) with a 10 ms hold.
6. Back off 30 mm.
7. Standstill.

## Homes

| axis | free SG window | thr | SGTHRS | accept | source | backoff |
|---|---:|---:|---:|---:|---|---:|
| AX0 c50 | 214..248 | 208 | 104 | 58,556 | pin | 1,920 |
| AX1 c30 | 216..238 | 212 | 106 | 94,010 | pin | 3,200 |
| AX2 c100 | 62..124 | 50 | 25 | 57,606 | pin | 960 |

AX2 previously false-accepted at 1,308 steps because the fixed 180 was inside
its 48..138 free band. Free dips during the long searches (AX1 82, AX2 44)
are shorter than the 10 ms hold; no false accepts. Every accept is the
hardware DIAG level, not the SG fallback.

The AX1 first attempt used a 28-turn cap (92,800 steps) and hit the cap
before the stop; 29 turns (96,000) with a 10,000-step down move first let the
40 mm calibration fit. A home started less than ~43 mm below the top has no
calibration window.

## 1.4 m peak-to-peak sine, AX2

`--axis 2 --sine-amp 700 --span-turns 20 --pre-down-mm 0`, crest 300 mm below
the top; the c100 stroke is not yet measured (a one-way home from the lower end is ~1.77 m, a lower bound). Adaptive thresholds: initial 50, ramp
54, sine 48. Ramp delta +4.06 mm; sine endpoint +6.06 mm; periods
4.0/3.5/3.0/2.5/2.0 s; no fault or open load. Log:
`../20261120T220358_ax2_c100_v500_a1000.jsonl`.

Raw console transcripts: `ax0_ax1_adaptive.txt`, `ax1_adaptive_retry.txt`.

## Three-axis ramp+sine rerun, 22:14

Adaptive homing, centred sine, 30 mm backoff, `--pre-down-mm 0`.

| axis | amp | initial home | ramp delta | sine delta | cal thr |
|---|---:|---:|---:|---:|---|
| AX0 | 240 | 3,846 | -2.97 mm | +4.00 mm | 208/206/210 |
| AX1 | 140 | 6,460 | -1.24 mm | +1.79 mm | 212/210/206 |
| AX2 | 700 | 1,980 | +6.31 mm | -0.56 mm | 48/50/50 |

All passed. AX0/AX1 sine final home starts 10 mm below the stop, so its sine
delta is dominated by the stop offset; AX2's crest is 300 mm and the -0.56 mm
is the 1.4 m p-p endpoint. Logs: `../20261120T221454_ax0...`,
`../20261120T221624_ax1...`, `../20261120T221808_ax2...`.
