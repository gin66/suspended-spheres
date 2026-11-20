# Homing and sine repeatability — 2026-11-20

Fly-Micro4, firmware with the DIAG stop, 150 ms `stall_hold_ms`, RAM UART
bit-bang, 300 mA, 2000 Hz search, `SGTHRS = 90`.

## Home, ten times per axis

From the post-home reference: `move` 50 mm down, then `home`. Expected
accept travel = `50 mm × steps/mm + backoff` (640 steps AX0, 1066 steps
AX1). Positive deviation means extra travel into the stop.

| axis | mean | σ | range |
|---|---:|---:|---:|
| AX0 (c50, 64 steps/mm) | +2.08 mm | 1.46 mm | 4.34 mm (−0.12…+4.22) |
| AX1 (c30, 106.7 steps/mm) | +1.88 mm | 0.56 mm | 1.84 mm (+0.57…+2.41) |

The 150 ms hold is 300 steps at 2000 Hz, i.e. up to 4.7 mm of penetration
at AX0; the mean is that penetration, the σ is the stop/thread yield. The
home reference is repeatable to about ±1.5 mm (AX0) and ±0.6 mm (AX1).

Raw console transcript: `home_repeat.txt`.

## Full ramp, four AX0 runs

Deltas vs the 310 mm expectation: −0.03, −1.09, +1.97, +4.84 mm
(mean +1.42, σ 2.26, range 5.93). The +4.84 mm is the high end; n = 4 is too small
to call it a separate regime. Runs are
`20261120T204731`, `20261120T205821`, `20261120T210027`,
`20261120T210233` in the parent directory.

## One sine cycle per period, AX0

Each cycle starts from the same upper crest (490 mm below the reference)
and is homed afterwards; expected accept travel = 490 mm × 64 + 640 =
32,000 steps.

| period | peak speed | endpoint error |
|---:|---:|---:|
| 4000 ms | 377 mm/s | −1.16 mm |
| 3500 ms | 431 mm/s | +3.19 mm |
| 3000 ms | 503 mm/s | +0.66 mm |
| 2500 ms | 603 mm/s | −0.94 mm |
| 2000 ms | 754 mm/s | −0.38 mm |

No speed trend; per-cycle σ 1.59 mm. The five-period test runs these five
cycles without re-homing, so its delta is a random walk (per-cycle σ 1.6 mm
gives a few mm over five cycles; observed +0.94/+8.88/+6.88 on three
repeats). Report per cycle or re-home between cycles before reading a
trend.

Raw console transcript: `sine_periods.txt`.
