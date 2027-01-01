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

## Left on the bench

The Fly is on this image. Outputs are held off. The show is stopped.
Image reloads released the balls; the step counters read 0 and are not
the physical position. `openrange` is a 1-turn RAM span and is not a
measurement. Detail and the next step are in `work/handover.md`.
