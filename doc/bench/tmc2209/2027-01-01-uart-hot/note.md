# UART hot round-robin

Stepping on the production STEP pin, CAN off, recorder on PIO1. The second
row of `doc/uart_thermal_test.md`. The drivers never raised `otpw` or `ot`,
so this is not a hot-die measurement. It is the same counters as the cold
soak while one axis steps.

## Setup

`fly_micro4_gapstep`. Console stamp `version 0.0.0 build 0 dirty 0` (this
debug build did not pass `SS_FW_VERSION`). CAN is not started.
FastAccelStepper starts first. The boot line was `gaplog: recorder ready
PIO1 SM0 pin 9 ~8312500 Hz`. The capture header repeats `pio=1 sm=0`.

Axis 3, 300 mA run and hold (the bench homing current). Oscillating between
commanded positions 0 and −800 steps at 400 step/s. Increasing position is
downward, so the band is the upward side of the start. At the doubled-drive
payout rate, 25.46 steps/mm for `C` = 125.7 mm, that is about 31 mm at
16 mm/s. That rate is the geometry in `doc/mechanical_analysis.md`, not a
tape on the ball. Acceleration was the bench default, 2000 step/s².

Harness, 2027-01-01 13:05:30, 600.5 s. Each pass writes `sg N 40` and then
`status N` on axes 0–3, and queues the next leg when axis 3 is at the end
of the previous one. One `gaplog 3` (GCONF) at 301 s, while the axis was
still in the pattern. Raw log: `serial.log` in this directory.

## Counters

Before the soak every axis was `rd_ok=18 rd_att=18 rd_fail=0 wr=9 wr_ok=0
wr_fail=0`. After:

| Axis | `rd_ok` / `rd_att` | `rd_fail` and classes | `wr` | `wr_ok` | `wr_fail` |
| ---- | -----------------: | --------------------- | ---: | ------: | --------: |
| 0 | 1754 / 1754 | 0 (`nostart` `stoplow` `diag` `badframe`) | 226 | 217 | 0 |
| 1 | 1746 / 1746 | 0 | 225 | 216 | 0 |
| 2 | 1746 / 1746 | 0 | 225 | 216 | 0 |
| 3 | 1764 / 1764 | 0 | 227 | 218 | 0 |

`sg_ok=865` `sg_fail=0` over 217 passes. The clock ended during the last
pass. `rd_att` equals `rd_ok`. On axes 0–2 the new writes equal `wr_ok`
(217, 216, 216), so those frames were not retried. Axis 3's extra
`wr_ok` is the `cur 3 300 300` before the first move. `mism` stayed 0
because the all-axis `stats` does not call `checkIfcnt`. `pending` equals
`wr_ok` here because that count stayed under 256.

868 status lines: `otpw=0`, `ot=0`, `s2g=0`. Axis 3 was `stst=0` on 107
lines and `stst=1` on 112, matching a short move that finishes inside a
pass. Axes 0–2 stayed at standstill. Axis 2 reported `ola=1 olb=1` on
every one of its lines, as in the cold soak. Four status lines reported
`sg_result=0`; nothing else in those lines was a fault flag.

## One gap capture, during the pattern

`gaplog 3` at 301 s: `hz=8312500 pio=1 sm=0 idle=4 sd=2 axis=3 addr=3
reg=00000000 req=05 03 00 A5 ok=1 val=000001C4 rf=0 dn=0 dl=0 db=0
words=167`.

Decoded with `tools/gaplog_decode.py`:

- Reply `05 FF 00 00 00 01 C4 DB`, CRC ok, eight stop bits high. `GCONF` =
  `0x1C4`, the same bytes as the cold capture and the 27 Dec capture.
- Gap 799 samples = 100.3 µs = 25.06 master bit times = 24.72 reply bit
  times. The cold capture the same day was 100.5 µs, 25.13 master bit
  times, 24.71 reply bit times.
- Reply frame rate +1.4 % versus the request. The cold capture was +1.7 %.
  The 27 Dec band was +1.4 % to +2.6 %.
- The gap is one HIGH run of 790 samples (24.78 master bit times), then the
  reply start edge.

## Temperature

`otpw` stayed 0 for the whole ten minutes. On this passively cooled board
that flag is not the thermometer. The RP2040 internal sensor is the
reading, the same `analogReadTemp()` path the health frame uses. This run
did not record it. The reply rate and the gap stayed inside the cold band,
and `stoplow` stayed 0.

## Left on the bench

The move was stopped. Axis 3 is still enabled at 300 mA, in standstill, so
the ball does not drop. The last queued leg was −800 steps and the stop
cut it short, inside that band. The Fly is still on the gapstep image.
Katapult was already removed by the earlier debug load.
