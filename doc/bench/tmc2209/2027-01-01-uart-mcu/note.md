# UART soak with the RP2040 die temperature

Same pattern as the stepping soak, with `temp` logged once a minute. The
reading is the RP2040 internal sensor, rounded the same way as the health
frame. `otpw` is not the thermometer on this passively cooled board.

## Setup

`fly_micro4_gapstep`, console `version 0.0.0 build 0 dirty 0`. CAN off.
Recorder on PIO1 SM0. Axis 3 at 300 mA, commanded band 0 to −800 steps at
400 step/s (about 31 mm at 16 mm/s on the doubled-drive rate, 25.46
steps/mm at `C` = 125.7 mm). That rate is the geometry in
`doc/mechanical_analysis.md`, not a tape.

Harness, 2027-01-01 13:22:04, 600.8 s. `sg` plus `status` on axes 0–3, one
`gaplog 3` at 301 s. Raw log: `serial.log` in this directory.

## Counters and temperature

Before: every axis `rd_ok=18 rd_fail=0 wr=9 wr_ok=0`. After:

| Axis | `rd_ok` / `rd_att` | `rd_fail` and classes | `wr_ok` | `wr_fail` |
| ---- | -----------------: | --------------------- | ------: | --------: |
| 0 | 1802 / 1802 | 0 | 223 | 0 |
| 1 | 1802 / 1802 | 0 | 223 | 0 |
| 2 | 1794 / 1794 | 0 | 222 | 0 |
| 3 | 1812 / 1812 | 0 | 224 | 0 |

`sg_ok=890` `sg_fail=0`. `otpw=0` `ot=0` `s2g=0` on all 893 status lines.
Axis 3 was `stst=0` on 222 lines.

`mcu_temp_c` was 42 °C in the moment after the reload, then 45 °C at the
start of the soak and at every minute mark through 600 s. It did not climb.

## Gap capture

`gaplog 3`: `pio=1 sm=0`, `val=000001C4`, CRC ok. Gap 100.1 µs, reply
+1.4 % versus the request. The cold capture was 100.5 µs and +1.7 %; the
stepping capture without `temp` was 100.3 µs and +1.4 %. Reply bytes
`05 FF 00 00 00 01 C4 DB`.

## Left on the bench

Axis 3 stopped and left enabled at 300 mA. The other outputs were off.
The Fly stayed on the gapstep image.
