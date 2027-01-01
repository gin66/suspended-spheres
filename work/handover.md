# Handover — 2027-01-01

Three separate threads. Only the first has a written plan, and that plan
is unfinished. The second is a playback retry committed with this note.
The third has not been started.

## Bench right now

The Fly is running `fly_micro4_canquiet`, linked at `0x10000000`.
Katapult is not on the board. The console stamp on this debug image is
`version 0.0.0 build 0 dirty 0`. Outputs are held off: `enable 0 1`
prints `outputs held off`, and the boot line is `outputs held off`.
The show is stopped. The outputs-off CAN row is complete (10-minute
record clean, log `doc/bench/tmc2209/2027-01-01-uart-canquiet/soak-10min-170035.log`);
the next row is outputs-on.

The balls are down. Each reload calls `disableOutputs()` before the
new image starts, and several images were loaded today. The step
counters read 0, which the firmware treats as the top. That reading is
not the physical position.

`openrange` may still be in RAM from the last probe (`homed=0x0F`,
`span_turns=1`). It is lost on reboot. It is not a measured stroke. A
range the panel has already pushed still wins over it.

Last ports, which follow the USB socket and can change:

| Device | Port | How to recognise it |
| --- | --- | --- |
| Fly-Micro4 (Pico) | `/dev/cu.usbmodem11343101` | `version` answers `version 0.0.0 build 0 dirty 0` |
| Waveshare panel | `/dev/cu.usbmodem5C930881801` | USB serial `5C93088180`, bench console |
| Other | `/dev/cu.usbmodem1132401` | Answers `EPD {"ok":false,...}`. Do not send `bootsel` here. |

Baud 115200. The panel image was not rebuilt, so it does not have
`playopen`. Ordinary `play sine_60s.hbp cycle` was accepted because the
panel already had stored spans and `openrange` had set the homed bits.
Panel board uuid `937403907fcb`, board 0. `picotool` is
`/Users/jochen/.platformio/packages/tool-picotool-rp2040-earlephilhower/picotool`.
A load is `bootsel` on the Fly console, then `picotool load -v -x`.
Opening the port in the moment after `bootsel` raises `Device not configured`;
the board is already in BOOTSEL.

A 20 V, 1.0 A bench limit was recorded on 2026-11-10. Four motors at
300 mA can exceed 1 A. The motors-off image is logic current only. Do
not assume the limit is gone.

The doubled-drive rate used in the soak notes (25.46 steps/mm at
`C` = 125.7 mm) is the geometry in `doc/mechanical_analysis.md`. It is
not a taped ball travel. Do not edit steps/mm, the panel stroke, or a
scale-down from these soaks.

## 1. UART read-fault plan

The plan is `doc/uart_thermal_test.md`. The question is whether the
current wire engine stays at zero `rd_fail`, `wr_fail`, `sg_fail` and
`stoplow`, with the reply gap still in the 27 Dec band, once the
drivers step, the die warms, and CAN shares the chip. No timing
constant is retuned from a result. `otpw` is not the thermometer on
this passively cooled board. `temp` is the RP2040 internal sensor,
`analogReadTemp()`, rounded like the health frame.

`reason=mode` is not what these rows measure. They measure the counters
and, where a PIO is free, one GPIO9 capture.

### Rows that are done

All four were 10 minutes, CRC ok, reply bytes `05 FF 00 00 00 01 C4 DB`,
GCONF `0x1C4`. The raw `serial.log` files stay on this machine and are
not in git.

| Row | Image | Record | Gap | Reply vs request | `mcu_temp_c` |
| --- | --- | --- | --- | --- | --- |
| Quiet, `ENN` high | `fly_micro4_gaplog`, recorder PIO0 SM0 | `doc/bench/tmc2209/2027-01-01-uart-cold/note.md`, 600.4 s | 100.5 µs | +1.7 % | not logged |
| One axis stepping | `fly_micro4_gapstep`, recorder PIO1 SM0, axis 3, 300 mA | `2027-01-01-uart-hot/note.md`, 600.5 s | 100.3 µs | +1.4 % | not logged; `otpw` stayed 0 |
| Same, die sensor | same image and pattern | `2027-01-01-uart-mcu/note.md`, 600.8 s | 100.1 µs | +1.4 % | 42 °C just after reload, then 45 °C flat |
| Four axes stepping | same image, axes 0–3 together | `2027-01-01-uart-four/note.md`, 602.8 s from 13:35:32 | 100.5 µs | +1.6 % | 47 °C, then 50–51 °C and held |

The motion in the stepping rows was 0 to −800 steps at 400 step/s,
acceleration 2000 step/s². At the geometry rate that is about 31 mm at
16 mm/s. It is not a stroke measurement. Each completed axis pass in
those soaks had exactly 8 successful reads per verified write. All-axis
`stats` does not call `checkIfcnt`, so `mism` stays 0 and `pending`
equals `wr_ok` while `wr_ok` is under 256.

The 27 Dec cold band for the reply was about +1.4 % to +2.6 %. These
four captures sit inside it. The production image that was on the board
on the morning of 1 Jan (`v0.1.129`, build `1798736023`) had already
been showing `rd_fail` in the tens to low hundreds, mostly
`rd_stoplow`, before any of these soaks. That image is no longer
loaded. The four soaks did not reproduce that failure rate.

### Row that is open: CAN on, outputs off

`fly_micro4_canquiet` is the production `main.cpp` plus
`-DSS_BENCH_OUTPUTS_OFF=1`. CAN is started. FastAccelStepper takes
PIO0. can2040 takes PIO1. There is no free PIO, so there is no gap
capture. The record was supposed to be print-only all-axis `stats`,
`temp` once a minute, and the one-second `can rx=` line. The UART load
under test is the production poll: one `DRV_STATUS` read every 250 ms,
one axis per poll.

`setAxisEnabled(true)` is forced false, so the power stage stays off
while `timedChunk` still generates STEP. Bench `enable N 1` prints
`outputs held off`. `openrange` sets `homed_mask = 0x0F` and
`setSpanTurns(..., 1)` on axes 0–3. `playopen` in the panel source
skips the panel homing and span checks and does not write the span
store. The running panel does not contain `playopen`. It was not
needed: stored spans plus `openrange` let `play sine_60s.hbp cycle`
start.

`sine_60s.hbp` is 120 balls, 2000 windows, 30 ms, 60 s, about 121
frames per window, so about 4000 frames/s on the bus. The node keeps
the four assigned positions. The ring holds the 5 s lookahead, which
is 167 windows, and `SHOW_PENDING_RING` is 256.

What happened, in order:

1. A harness that issued `status` and `sg` on all four axes during the
   show died at about 7 s. The node reported state 5 flags `0x10`
   (underrun). UART fail counters had not moved. `can rx` was climbing
   and `err` stayed 0. That log is
   `doc/bench/tmc2209/2027-01-01-uart-canquiet/serial-abort-underrun.log`.
2. The same show with no `status` and no `sg` died the same way. Log:
   `serial-attempt2.log`. The console commands were not the cause.
3. A fault-site print on the canquiet image reported
   `where=4 code=1 axis=2 steps=2 ticks=32000 pending=167,167,167,167`.
   Code 1 is `moveTimed` QueueFull. 32000 ticks at `TICKS_PER_S` =
   16 MHz is 2 ms, which is `SHOW_CHUNK_US`. Flags `0x10`. Log:
   `serial-faultsite-code1.log`.
4. Playback now keeps that chunk and retries it on the next poll when
   the code is 1 (QueueFull) or 7 (MoveBusy). Any other non-zero code
   still faults. Host test PM7b. With that image the show ran from
   panel time 7826.182 to 7840.532, about 14 s, and then reported
   `where=3` flags `0x20` (following), pending 166, 167, 167, 167.
   Log: `serial-faultsite.log`. The 10-minute `stats` record was not
   taken.
5. Re-run on 1 Jan, session 2, as-is (no rebuild, no flash), with a
   timestamped dual-port harness: `soak-rerun-145452.log`. The show
   faulted again at panel time 10271.468, 14.36 s after the 10257.107
   play, with the same `where=3` flags `0x20`, pending 166, 167, 167,
   167, seq 55. The fault is reproducible to the second, and seq 55 is
   identical across both following runs. During the play all four axes
   stayed `rd_fail=0 rd_stoplow=0 rd_badframe=0 mism=0`, `mcu_temp_c`
   was flat at 45 °C, Fly `can err=0 drop=0`, and `can rx` climbed
   steadily at about 4000 frames/s (58419 to 114816) with no stall.
   The panel `twai_ecc`/`bus` counters did not step; `arb` ticked once
   and `txq` peaked at 33 with `txfail=0`. The wire engine stayed clean
   right up to the fault.

Fly `err` stayed 0 and `drop` did not climb during these plays. The
panel's large `bus` and `twai_ecc` counters are historical. During the
14 s play they did not step; `rec` was falling and `arb` ticked by a
few. That is not a measured UART result.

Do not send `status` or `sg` while a show is playing. A full `status`
is six register reads. A verified `sg` write is two IFCNT reads and a
write. Both run on core 0 inside the playback loop. All-axis `stats`
and `temp` only print.

### Row not started: CAN on, outputs on

Same show, power stage on, commanded motion inside a stored range, a
person watching. It does not use the 1-turn RAM span, and it does not
treat the zeroed counters as a position. It waits until the outputs-off
row has a 10-minute record with the fail counters still at zero.

### Next step on this plan

The outputs-off show has to stay up for 10 minutes. It currently stops
at about 14 s with following, flags `0x20`. The queue retry is already
in the tree. The open question is why the show tick reports following
while the ring is still at the lookahead and the Fly CAN counter is
clean. Until that is answered there is no UART number for this row.
The session-2 re-run (`soak-rerun-145452.log`) confirms the fault is
deterministic — same 14.36 s, same `where=3` flags `0x20`, same seq 55
— and that the UART counters stayed clean for the whole 14.3 s before
it. That is a measured clean sample, not the 10-minute record; the row
stays blocked until the show can stay up.

The open question is answered on the host: the fault is a show-timeline
bug in the scaled-take path, not UART/CAN. Scaling the take to the
stroke quantizes its coefficients, and the few-code speed gaps at
30 ms joins exceeded the node's ±1 code rule; the node re-referenced
its 4 s correction every window until no duration inside the limits
could reduce the accumulated delta. VC7 in `tests/test_virtual_can.cpp`
reproduces the bench signature over the virtual bus and passes with the
host fix (nearest rounding in the take scale; node join tolerance for
the coefficient quantization bound). The Fly still holds the old
canquiet image. The next step is a rebuild and flash of the fixed image
(with the user's explicit go-ahead), then the 10-minute outputs-off
record.

### 2027-01-01 after the fixed image: new fault on the bench

The fixed canquiet image was built and flashed (user go-ahead). The
10-minute outputs-off soak then aborted at 39.2 s, about 32.2 s after
play, with `where=2 flags=0x10 pending=256,256,256,256 seq=142`
(log `doc/bench/tmc2209/2027-01-01-uart-canquiet/soak-10min-164846.log`).
UART stayed clean (`rd_fail=0`, `wr_fail=0`, `stoplow=0`, `badframe=0`,
`wr_ok=0`), `mcu_temp=45`, Fly `can err=0 drop=0`; outputs stayed held
off. This is a different bug: `where=2` is `playback::on_motion`,
flags `0x10` is underrun with all four pending rings at 256.

The ring filled because activation stopped while syncs kept arriving
(`seq=142` is the current window mod 256). The signature is a forward
sync jump with no active axes: `window_start_us` advances, `last_tick_us`
stays behind, and `show_node_tick` returns 0 without advancing it, so
activation never fires again. VC7 cannot see it because it feeds every
sync without loss or stall. A host repro is now in
`tests/test_show.cpp` (`test_node_late_sync_recovers`): skips one sync
and expects the node to drop stale pending frames, re-anchor `last_tick`
and keep playing. It failed on the old code; the fix re-anchors
`last_tick` to `window_start` when no axis is still playing and drops
stale pending frames on activation. Host suite passes (740 tests). The
Fly still holds the previous fixed image without this second fix; the
image needs a rebuild and flash (explicit go-ahead required) before the
10-minute record. `openrange` was re-sent after the first flash; home is
not persisted across a reboot.

### Outputs-off row complete (2027-01-01)

The late-sync fix was flashed (user go-ahead) and the 10-minute soak ran
clean: `soak-10min-170035.log`, 600.2 s, `abort=None`. All four axes
stayed `ready=1` with `rd_fail=0 rd_nostart=0 rd_stoplow=0 rd_diag=0
rd_badframe=0 wr_fail=0 wr_ok=0`; `mcu_temp_c` 45–46 °C; Fly `can err=0
drop=0`; `can rx` rose steadily to 2,393,496 (~4000 frames/s) with no
stall; panel logged `play sine_60s.hbp` and then only the harness stop.
Outputs stayed held off. The CAN-on / outputs-off row is complete.

Next is the CAN-on / outputs-on row: power stage on, commanded motion
inside a stored range, a person watching. It does not use the 1-turn RAM
span and does not treat the zeroed counters as a position. It requires
the normal (outputs-on) Fly image and explicit go-ahead to build/flash
and move the axes; the Fly currently holds `fly_micro4_canquiet`.

When a 10-minute run is attempted again: confirm `enable 0 1` prints
`outputs held off`, send `openrange` again after any reboot, play
`sine_60s.hbp` with cycle on, and record print-only `stats` and `temp`.
Abort on `ot=1`, `s2g=1`, a driver going offline, the show faulting, or
`can rx` failing to climb. Do not abort the whole 10 minutes on a
single `rd_fail`; record the delta. Stop the show at the end. A reload
drops the balls again.

## 2. Stepper-queue retry

`moveTimed` code 1 and code 7 mean the queue cannot take the chunk yet.
Playback used to latch underrun on any non-zero code. It now holds the
chunk and retries it on the next poll. A hard rejection still faults
and records the code, the axis, the step count and the tick count.
The canquiet image prints one line, `playback fault where=...`, under
`SS_BENCH_OUTPUTS_OFF` only.

This retry is what let the show reach the following report. It is not
a result of the UART plan, and it did not produce the 10-minute record.

`command_move` and `command_run` call `playback::stop()` only when
`playback::active()` is set. An unconditional stop decelerates every
axis, which aborted the four-axis soak on the first attempt. The
recorded 602.8 s log is the run after that guard.

## 3. Span fast-move incident

Not started. No double-home on the current images has been taken
through the fast down and the fast up, and no log in this session
contains `reason=mode`.

What is already known, so the next session does not re-derive it:

- `reason=mode` is only `setSpreadCycle(false)` failing in
  `startMeasure` or `startSearch`. A failed `setSpreadCycle(true)` is
  `restore after home`, and that runs once per accepted home, with the
  axis stopped, after the settle.
- FastDown and FastUp only call `stepper_move`. They do not write the
  TMC mode. The ball at the bottom is where FastDown is designed to
  stop. Why FastUp did not run is not in a log. The firmware does not
  print those phase changes.
- The file `doc/bench/todo68_span_loop_v01129_20270101.log` is a
  harness capture from the morning of 1 Jan on `v0.1.129` build
  `1798736023`. Before any span, axis 0 already had
  `rd_ok=794 rd_att=902 rd_fail=108 rd_stoplow=105 wr_fail=0`. The
  other axes were in the same state. The harness then sent
  `span run <axis> 35` and did not see a start confirmation. The log
  has no `reason=mode` and no completed fast up. It is the
  production-image baseline, not a close-out.
- Acceptance is a serial double-home that completes the fast down and
  the fast up. If the wire fails, the failure has to be reported as a
  UART failure with the counters, rather than an unexplained
  `reason=mode` during the fast move. That run has not been done.
  The short 800-step band from the soaks is not that test. Do not
  start a full-stroke or a continuous run as a substitute.

## Images

| Env | What it is | PIO | Link |
| --- | --- | --- | --- |
| `fly_micro4_gaplog` | No steppers, no CAN, GPIO9 recorder | PIO0 SM0 | `0x10000000`, removes Katapult |
| `fly_micro4_gapstep` | CAN not started, steppers, then the recorder | PIO1 SM0 | `0x10000000` |
| `fly_micro4_canquiet` | Production sources, outputs forced off | PIO0 steppers, PIO1 CAN | `0x10000000` |

Build of canquiet: RAM 115196 B / 43.9 %, flash 157708 B / 7.5 %.
UF2: `rp2040/.pio/build/fly_micro4_canquiet/firmware.uf2`.

Host tests after the queue retry: `./tests/run.sh`, 738 passed.
