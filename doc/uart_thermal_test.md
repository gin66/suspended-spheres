# UART thermal test

The 27 Dec gap captures were a cold, quiet bus: drivers disabled, 260 of 260
replies with a valid CRC, the reply bit about 2 % shorter than the request.
That reply is clocked by the TMC2209's trimmed 12 MHz oscillator, and a
running driver heats that die. This plan repeats the same counters cold and
hot. No timing constant is retuned from the result.

The cold image is `fly_micro4_gaplog` (steppers and CAN off, so the recorder
takes PIO0 SM0 and samples GPIO9). The hot image is `fly_micro4_gapstep`:
CAN is not started, FastAccelStepper claims PIO0, and `gap_recorder::begin()`
runs after that so the next free machine is on PIO1.

| Config | Intention |
| --- | --- |
| Gaplog image, `ENN` high. Ten minutes, axes 0–3, one `sg` write of the threshold already in use and one `status` read each pass, then `stats`. One `gaplog` capture. | Confirm the quiet engine is still near zero `rd_fail`, `wr_fail` and `mism`, and record the cold reply gap. |
| Hot image: CAN off, steppers started, then the recorder. One axis at 300 mA, a slow move inside a short band, the same round-robin. One capture after several minutes. `temp` once a minute. | Whether stepping on the production STEP pin moves the reply rate or raises `stoplow`. |
| Same image, all four axes enabled at 300 mA, the same short band, together. Round-robin, `temp` once a minute, one capture. | Whether four step generators plus the round-robin move the reply rate or raise `stoplow`. A person watches all four. |
| CAN on, steppers present, outputs off. A show on the bus. Both PIO blocks are taken, so there is no gap capture. The record is print-only `stats` and `temp`, plus the one-second `can rx` line. No `status` or `sg` while the show plays. | Whether can2040 on core 1 raises UART failures while the mechanisms stay still. The UART load is the production poll: one DRV_STATUS read every 250 ms. |
| Same CAN image, outputs on, the show actually stepping inside the stored stroke. | Whether the CAN traffic and real stepping together raise UART failures. A person watches. |

The `VACTUAL` heat path is not used. The PIO1 image exists.

`temp` is the RP2040 die sensor (`analogReadTemp()`, rounded like the
health frame). `otpw` is not the thermometer: this board is passively
cooled and that flag is not expected to rise. `doc/bench/tmc2209/<run_id>/note.md`
holds the `stats` delta, the captures, `temp`, and `otpw`/`ot`.

Playback and sine refuse a move when any motor they would move has no
stored range. The outputs-off CAN row needs a bench-only bypass of that
gate so a show can start without a double home; the mechanisms stay
disabled. The outputs-on CAN row does not bypass the stroke. It runs only
with a stored range, and the commanded motion stays inside it. A bypass
may install that stored range for the test instead of a new double home.

Each row starts only after the row above is clean (`rd_fail`, `wr_fail`,
`sg_fail`, and `stoplow` still at zero, reply gap still in the cold band).
Where a motor is enabled it is left enabled at the end, so the ball does
not drop. The velocity is written back to 0.

Cold row, 2027-01-01: `doc/bench/tmc2209/2027-01-01-uart-cold/note.md`.
600.4 s, `rd_fail=0`, `wr_fail=0`, `sg_fail=0`, `otpw=0`. One GCONF capture
matches the 27 Dec gap (100.5 µs, reply +1.7 % versus the request).

Hot row, 2027-01-01: `doc/bench/tmc2209/2027-01-01-uart-hot/note.md`.
`fly_micro4_gapstep`, recorder on PIO1 SM0. Axis 3 at 300 mA, 600.5 s,
`rd_fail=0`, `wr_fail=0`, `sg_fail=0`, `otpw=0`. The capture during the
pattern is gap 100.3 µs, reply +1.4 % versus the request. `otpw` never
rose. On this passively cooled board that flag is not the thermometer.
The reading is `temp`: the RP2040 die sensor, the same `analogReadTemp()`
path as the health frame. Axis 3 was left enabled, in standstill.
Katapult was already removed by the earlier debug load and is still
absent. The Fly was later moved off this image.

Die-temperature row, 2027-01-01:
`doc/bench/tmc2209/2027-01-01-uart-mcu/note.md`. Same stepping pattern,
600.8 s, `rd_fail=0`, `wr_fail=0`, `sg_fail=0`. Gap 100.1 µs, reply
+1.4 %. `mcu_temp_c` was 45 °C at every minute mark.

Four-axis row, 2027-01-01:
`doc/bench/tmc2209/2027-01-01-uart-four/note.md`. All four axes, 602.8 s,
`rd_fail=0`, `wr_fail=0`, `sg_fail=0`. Gap 100.5 µs, reply +1.6 %.
`mcu_temp_c` rose from 47 °C to 50–51 °C and held. Each axis covered the
−800..0 band.

The outputs-off CAN image is `fly_micro4_canquiet`. CAN and the stepper
engines run, and an enable request leaves the power stage off, so the
step generators can run while the balls stay still. `openrange` marks
the four axes homed and stores a one-turn span in RAM so the node gate
opens; that span is not a measurement, and a range the panel has already
pushed still wins. `playopen` on the panel skips the panel homing and
span checks and does not write the span store. The show is
`sine_60s.hbp` with cycle on. Both PIO blocks are taken, so this row
has no gap capture; `stats`, `temp`, and the `can rx` line are the
record. `status` and `sg` stay out of that record.

The show does start: `sine_60s.hbp` streams at about 4000 frames/s,
Fly `err=0`, and the motion ring sits at the 5 s lookahead (167).
It does not stay up. The stepper queue then rejects a 2 ms chunk
(`moveTimed` code 1, QueueFull, 2 steps on axis 2) and playback latches
underrun, state 5 flags 0x10, about 7 s in. Retrying a full queue,
which is what that code means, lets the show run to about 14 s and the
node then reports following, flags 0x20. Logs:
`serial-abort-underrun.log`, `serial-attempt2.log`,
`serial-faultsite-code1.log`, `serial-faultsite.log`.

The 14 s following fault is a host-reproducible show-timeline bug, not
a UART or CAN fault: `tests/test_virtual_can.cpp` VC7 replays the real
take over the virtual bus and reproduces it at window ~312 with
`where=3` flags `0x20`, pending 166, 167, 167, 167. Scaling the take to
`L_min` quantizes `v0`, `a0` and `j`; the resulting few-code speed
join gaps made the node re-reference its 4 s correction every 30 ms
window until no duration inside the limits reduced the accumulated
delta. The host fix rounds the scaled coefficients to nearest and lets
the node join inside their quantization bound.

That fix was flashed and run: the show then ran 32.2 s and faulted in
`on_motion` with `where=2` flags `0x10` and all four pending rings at
256 (`soak-10min-164846.log`). This is a second show-timeline bug: a
forward jump in the sync stream (a lost or delayed sync, or a loop stall
draining several syncs) leaves `window_start` ahead of `last_tick`; with
no active axis the tick never advances `last_tick`, activation never
fires again, and the ring overflows on the incoming frames. The host
repro `tests/test_show.cpp` (`test_node_late_sync_recovers`) skips one
sync and fails on the old node code. The fix re-anchors `last_tick` to
`window_start` when no axis is still playing and drops stale pending
frames on activation. Host tests pass (740); the 10-minute record is
waiting on this second fix being flashed and re-run on the bench. The
outputs-on row waits until this one is clean.

The second fix was flashed and the 10-minute outputs-off record completed
cleanly (`doc/bench/tmc2209/2027-01-01-uart-canquiet/note.md`,
`soak-10min-170035.log`, 600.2 s): all four axes stayed `ready=1` with
`rd_fail=0`, `wr_fail=0`, `stoplow=0`, `nostart=0`, `badframe=0`,
`mcu_temp_c` 45–46 °C, Fly `can err=0 drop=0`, and the show ran without a
fault.

Outputs-on row, 2027-01-01: production `fly_micro4` v0.1.132 build
1798822136 (`doc/bench/tmc2209/2027-01-01-uart-outputs-on/note.md`). After
a panel HOME ALL and an operator double home on axis 1, `sine_60s.hbp`
with cycle on ran 600.5 s with the power stage on and the take scaled
inside the stored stroke: every `stats` snapshot in the record shows the
baseline counters unchanged — zero `rd_fail`, `rd_diag`, `rd_nostart`,
`rd_stoplow`, `rd_badframe` and `wr_fail` movement, `rd_ok` rising by the
production poll only; `mcu_temp_c` 51–52 °C; Fly `can err=0 drop=0` with
`can rx` at about 4000 frames/s; panel `txfail=0`, no fault line. CAN
traffic and real stepping together did not raise UART failures. The five
`rd_fail` of the session (all in the `rd_diag` bucket: replies interrupted
by a DIAG edge) predate the record and come from the homing and
double-home motions themselves. All five rows of this plan are recorded.

Thermal-soak baseline, 2027-01-01 (todo/71, closed): the operator ran
continuous animation on the bench with motors on; the board read ~55 °C
after approx. 4–5 min and 56 °C after five more minutes, room temp ~24 °C.
The rise tapers off inside the first five minutes, so the 30-minute table
was not continued; the steady-state mid-50s °C at ~24 °C ambient is the
installation thermal baseline. Consistent with the outputs-on row above
(mcu_temp_c 51–52 °C during the 600.5 s soak, thermal-camera surface ~57 °C
after rest).
