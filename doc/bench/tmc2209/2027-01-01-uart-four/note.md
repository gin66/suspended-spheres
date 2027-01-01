# UART soak with four axes stepping

Same image and round-robin as the one-axis stepping soak, with all four
axes moving together. `temp` is the RP2040 internal sensor, rounded the
same way as the health frame.

## Setup

`fly_micro4_gapstep`, console `version 0.0.0 build 0 dirty 0`. CAN off.
Recorder on PIO1 SM0. Each axis at 300 mA, commanded band 0 to −800 steps
at 400 step/s (about 31 mm at 16 mm/s on the doubled-drive rate, 25.46
steps/mm at `C` = 125.7 mm). That rate is the geometry in
`doc/mechanical_analysis.md`, not a tape. A reload at the start of this
run zeroed the step counters and released the balls until `enable`.

Harness, 2027-01-01 13:35:32, 602.8 s. `sg` plus `status` on axes 0–3, one
`gaplog 0` at 301 s. Raw log: `serial.log` in this directory.

A first attempt the same afternoon was stopped after about a minute. Each
`move` called `playback::stop()`, and that decelerates every axis, so
queueing the next axis aborted the one before it. The image used here
calls `playback::stop()` only while a show is active. This log is that
second run.

## Counters and temperature

Before: every axis `rd_ok=18 rd_fail=0 wr=9 wr_ok=0`. After:

| Axis | `rd_ok` / `rd_att` | `rd_fail` and classes | `wr_ok` | `wr_fail` |
| ---- | -----------------: | --------------------- | ------: | --------: |
| 0 | 1084 / 1084 | 0 | 133 | 0 |
| 1 | 1083 / 1083 | 0 | 133 | 0 |
| 2 | 1083 / 1083 | 0 | 133 | 0 |
| 3 | 1083 / 1083 | 0 | 133 | 0 |

`pending` equals `wr_ok`. `sg_ok=524` `sg_fail=0` over 132 rounds.
`otpw=0` `ot=0` `s2g=0` on all 536 status lines.

Each axis was sampled 133 times and covered −800..0. `stst=0` appeared on
6, 7, 8 and 8 of those status lines: a status round is slower than one
leg, so most samples catch an endpoint.

`mcu_temp_c` was 47 °C at the start, 48 °C at 62 s, 49 °C at 121 s and
181 s, then 50 °C from 241 s through 540 s, 51 °C at 601 s, and 50 °C
after the stop. The one-axis soak had stayed at 45 °C. This is the RP2040
die, not a TMC temperature.

## Gap capture

`gaplog 0`: `pio=1 sm=0`, `val=000001C4`, CRC ok. Gap 100.5 µs, reply
+1.6 % versus the request. The cold capture was 100.5 µs and +1.7 %; the
one-axis captures were 100.3 µs / +1.4 % and 100.1 µs / +1.4 %. Reply
bytes `05 FF 00 00 00 01 C4 DB`. The gap is HIGH for 792 samples, then
LOW for 9, then the reply start.

## Left on the bench

`stopped all`. All four axes left enabled at 300 mA, in standstill. The
Fly stayed on the gapstep image.
