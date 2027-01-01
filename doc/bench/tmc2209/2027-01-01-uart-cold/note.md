# UART cold round-robin

Quiet engine, drivers disabled. The ten-minute soak in
`doc/uart_thermal_test.md` (first row). The die stayed cold: `otpw=0` and
`ot=0` on every status line. This does not speak for a hot driver or for
the production image with CAN and stepping.

## Setup

`fly_micro4_gaplog`, console stamp `version v0.1.131 build 1798738106 dirty 1`.
Steppers and CAN are not started, so the recorder takes the first free PIO
state machine and samples GPIO9. `ENN` stays high: the power stage is off
and a round-robin does not heat the die. The UF2 is linked at the default
map, so this debug load removed Katapult. The tree was dirty; nothing was
committed.

Harness, 2027-01-01 12:42:20, 600.4 s. Each pass writes `sg N 40` (the
threshold already in use) and then `status N`, axes 0–3. After the clock,
one `stats` and one `gaplog 0` (GCONF). Raw log: `serial.log` in this
directory.

## Counters

Before the soak every axis was `rd_ok=18 rd_att=18 rd_fail=0 wr=9 wr_ok=0
wr_fail=0`. After:

| Axis | Rounds | `rd_ok` / `rd_att` | `rd_fail` and classes | `wr` | `wr_ok` | `wr_fail` |
| ---- | -----: | -----------------: | --------------------- | ---: | ------: | --------: |
| 0 | 269 | 2170 / 2170 | 0 (`nostart` `stoplow` `diag` `badframe`) | 278 | 269 | 0 |
| 1 | 269 | 2170 / 2170 | 0 | 278 | 269 | 0 |
| 2 | 269 | 2170 / 2170 | 0 | 278 | 269 | 0 |
| 3 | 268 | 2162 / 2162 | 0 | 277 | 268 | 0 |

The wall clock ended during round 269, so axis 3 is one pass short.
`sg_ok=1075` `sg_fail=0` (269×3+268). Each completed pass advanced `rd_ok`
by 8 and `wr` / `wr_ok` by 1: six reads inside `status` (`DRV_STATUS`,
`SG_RESULT`, `TSTEP`, `CHOPCONF`, `PWM_SCALE`, `PWM_AUTO`) and, inside the
verified `sg` write, one write frame plus the two `IFCNT` reads. `rd_att`
equals `rd_ok` and `wr` advanced one-for-one with `wr_ok`, so none of those
frames was retried.

`mism` stayed 0 because the all-axis `stats` does not call `checkIfcnt`.
`pending` is the low 8 bits of `wr_ok` since the last such check
(269 mod 256 = 13, 268 mod 256 = 12). Each `wr_ok` already required an
`IFCNT` advance of 1.

All 1075 status lines: `ready`, `stst=1`, `stealth=0`, `otpw=0`, `ot=0`,
`sgthrs=40`. Axis 2 reported `ola=1 olb=1` (`drv=0x800800c0`) on every one
of its 269 lines; its UART counters match the other axes.

## One gap capture

`gaplog 0` after the soak: `hz=8312500 idle=4 sd=2 addr=0 reg=00000000
req=05 00 00 48 ok=1 val=000001C4 rf=0 dn=0 dl=0 db=0 words=170`.

Decoded with `tools/gaplog_decode.py`:

- Reply `05 FF 00 00 00 01 C4 DB`, CRC ok, eight stop bits high. `GCONF` =
  `0x1C4`, the same bytes as the first 27 Dec capture.
- Gap 801 samples = 100.5 µs = 25.13 master bit times = 24.71 reply bit
  times. The 27 Dec pool was 100.1–102.0 µs, 25.2 master bit times and
  24.7 reply bit times at `SENDDELAY` 2.
- Reply frame rate +1.7 % versus the request. The 27 Dec band was
  +1.4 % to +2.6 %.
- The gap is one HIGH run of 792 samples (24.84 master bit times), then the
  reply start edge.

## Left on the bench

The Fly is still running this gaplog image. Outputs are disabled and the
drivers are in standstill. The hot row (CAN off, steppers started, recorder
on the next free machine, one axis moving) is not built and was not run.
