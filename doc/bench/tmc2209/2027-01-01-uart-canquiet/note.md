# CAN show, outputs held off — not a completed soak

`fly_micro4_canquiet`. CAN and the stepper engines run. An enable
request leaves the power stage off. There is no gap capture: both PIO
blocks are taken. This is not a 10-minute UART record. The show starts
and then stops, so `stats` across a soak were never taken.

## What was measured

`sine_60s.hbp`, cycle on, about 4000 frames/s. Fly `can rx` climbed
with `err=0`. The motion ring stayed at the 5 s lookahead (167 windows
per axis).

Two stops, both with the production DRV_STATUS poll as the only UART
traffic once the show was playing:

| When | Fly report | Panel |
| --- | --- | --- |
| About 7 s | `where=4` `code=1` (QueueFull) axis 2, 2 steps, 32000 ticks, flags `0x10`, pending 167 on each axis | state 5 flags `0x10` |
| About 14 s, after a full queue is retried on the next poll | `where=3` flags `0x20` (following), pending 166, 167, 167, 167 | state 5 flags `0x20` at panel time 7840.532; play had started at 7826.182 |

`where` is the playback site: 4 is the stepper chunk, 3 is the show
tick. Raw lines are `serial-faultsite-code1.log` and
`serial-faultsite.log` in this directory. Earlier attempts that died
the same way are `serial-abort-underrun.log` and `serial-attempt2.log`.

No `rd_fail` or `wr_fail` movement was recorded during these short
runs. That is not a 10-minute result.

## Re-run 2027-01-01, session 2 (as-is, no code change)

Ran the bench as it stands, no rebuild and no flash. Timestamped
dual-port capture: `soak-rerun-145452.log`. The show faulted again at
panel time 10271.468, 14.36 s after the 10257.107 play, with the same
signature as the previous following run: `where=3` flags `0x20`,
pending 166, 167, 167, 167, seq 55. The fault is reproducible to the
second; seq 55 is identical across both following runs.

During those 14.36 s the UART row's counters stayed clean:

- Fly `stats` before and after: all four axes `ready=1`,
  `rd_fail=0 rd_stoplow=0 rd_badframe=0 rd_diag=0 mism=0`, `wr_fail=0`.
  `rd_ok` rose only by the production poll (about one `DRV_STATUS` read
  per axis per second), 2450 to 2474 on axis 0.
- Fly `mcu_temp_c` flat at 45 °C before, during and after.
- Fly `can err=0 drop=0` throughout. `can rx` climbed steadily at about
  4000 frames/s, 58419 to 114816, with no stall; it kept climbing
  through the fault until the panel stopped the stream.
- Panel `twai_ecc` and `bus` counters did not step during the play
  (historical). `arb` ticked once, 4 to 5. `txq` peaked at 33 with
  `txfail=0`.

So the wire engine stayed clean right up to the fault: this is a
show-timeline following fault, not a UART or CAN failure. The 10-minute
row is still blocked because the show cannot stay up. The deterministic
seq 55 across runs points at a structural bug, not electrical noise.

Host root cause (no bench image rebuilt or flashed): the take is scaled
down to the stroke, which quantizes `v0`, `a0` and `j` independently.
The resulting few-code speed gaps at 30 ms window joins exceeded the
node's ±1 code join rule, so the node restarted its 4 s correction
every window until the accumulated delta had no duration inside the
speed limit and raised `FOLLOWING`. `tests/test_virtual_can.cpp` VC7
reproduces the fault over the virtual bus (window ~312, `where=3`
flags `0x20`, pending 166, 167, 167, 167) and passes with the host fix
(nearest rounding of scaled coefficients and join tolerance for their
quantization bound). The Fly still holds the unfixed canquiet image;
the 10-minute record needs a rebuild, flash and re-run.

## Fixed image run 2027-01-01 (user go-ahead to flash)

Rebuilt `fly_micro4_canquiet` with the scaled-take rounding fix and the
join tolerance, flashed it via `bootsel` and `picotool load -v -x`,
re-sent `openrange`, confirmed `outputs held off`, and started the
10-minute soak harness. It aborted at 39.2 s (panel play 17091.391 to
fault 17123.5, about 32.2 s after play). Log:
`soak-10min-164846.log`.

Fault line: `playback fault where=2 node=0x10 flags=0x10
pending=256,256,256,256 seq=142 code=0 axis=0 steps=0 ticks=0`.
`where=2` is `playback::on_motion`; flags `0x10` is underrun; all four
pending rings are full at 256. During the play UART stayed clean
(`rd_fail=0`, `wr_fail=0`, `rd_stoplow=0`, `rd_badframe=0`, `wr_ok=0`),
`mcu_temp_c=45`, Fly `can err=0 drop=0`; panel `txq` peaked at 33 with
`txfail=0`. Outputs stayed held off (no ball motion, as seen on the
bench).

The ring fills because activation stopped while syncs kept being
accepted (`seq=142` is current). A forward sync jump leaves
`window_start` ahead of `last_tick`; with no active axis `show_node_tick`
returns 0 without advancing `last_tick`, so it never reaches
`window_start` again and the frames pile up until `on_motion` faults.
Host repro `tests/test_show.cpp` (`test_node_late_sync_recovers`) skips
one sync and fails on the old node code. The fix re-anchors `last_tick`
to `window_start` when no axis is still playing and drops stale pending
frames on activation. Host tests pass (740). The Fly was not rebuilt or
flashed again after this fix; the 10-minute record is still open.

## Outputs-off 10-minute record (clean)

After the late-sync fix was flashed (user go-ahead), `soak-10min-170035.log`
ran the full 600.2 s with `abort=None`:

- Show: `sine_60s.hbp` with cycle on stayed playing from panel time
  17800.158 to the harness stop at 18393.0; panel logged one play and one
  stop, no pause or fault. The Fly reported no playback fault.
- UART counters: every 30 s `stats` (11 sets including baseline and final)
  showed all four axes `ready=1`, `rd_fail=0 rd_nostart=0 rd_stoplow=0
  rd_diag=0 rd_badframe=0`, `wr_fail=0`, `wr_ok=0`. `rd_ok` rose about
  600 per axis (almost all production 250 ms poll; final 633 each from 33
  each).
- Die temperature: `mcu_temp_c` 45 or 46 C at every minute, final 45 C.
- CAN: Fly `can err=0 drop=0` throughout; `can rx` climbed steadily from
  16 to 2,393,496 (about 4000 frames/s) with no stall. The panel's
  historical `twai_ecc`/`bus` counters did not step during the record;
  `txq` peaked around 32 with `txfail=0`, `rec=0`.
- Outputs stayed held off; the balls did not move.

This completes the CAN-on / outputs-off row without any `rd_fail`,
`wr_fail`, `stoplow`, `nostart` or `badframe` movement.

## Left on the bench

The Fly is on the previous fixed canquiet image (without the late-sync
re-anchor). Outputs are held off. The show is stopped. Image reloads
released the balls; the step counters read 0 and are not the physical
position. `openrange` is a 1-turn RAM span and is not a measurement.
Detail and the next step are in `work/handover.md`.
