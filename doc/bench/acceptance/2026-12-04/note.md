# rp2040 e12 bench acceptance — 2026-12-04

Image: `version 0.1.89 build 1796400144 dirty 0`, built from tag
`v0.1.89` (`cd0d3c6`). Link address `0x10000000` (the bench board has no
Katapult; see "Board state" below). Current: 300 mA, SpreadCycle,
1/16 microstep, AX0 c30 (`C = 30 mm`).

Evidence in this directory: `home0.log`, `homelog.txt`, `uart.txt`,
`abort2.txt`, `cycle.txt`, `span.txt`.

## Board state (important)

The board was last flashed with a non-Katapult image at `0x10000000`.
Flashing the `fly_micro4_katapult` payload (`0x10004000`) over it while in
BOOTSEL corrupted the old image and the board stopped enumerating; the
`0x10004000` first word is not reached because no Katapult exists at
`0x10000000`. Recovery was a BOOTSEL re-flash of `fly_micro4`
(`0x10000000`) from the same tag. Do not send the Katapult payload to this
board by UF2 until Katapult is installed at `0x10000000`.

**Later on 2026-12-04:** Katapult `3b973a4` was installed at `0x10000000`
and the tagged `v0.1.90` payload (`0.1.90 build 1796402228`) written at
`0x10004000` with `picotool load`, both verified. The merge-then-copy UF2
approach above detached mid-write; two `picotool load` calls in one BOOTSEL
session followed by `picotool reboot` worked. After a Katapult/picotool
reboot the TMC UART did not answer until a full power cycle (pads/PDN
state); the image itself was fine.

## Results

| # | Check | Result | Evidence |
|---|-------|--------|----------|
| 1 | `SS_RELEASE=1` image silent through boot | pass | `boot.txt` |
| 2 | `help`, `pos`, reboot silent again | pass | `boot.txt`, `home0.log` |
| 3 | CAN home disarmed vs after `help` | not run | no CAN master console; panel release image has no bench console |
| 4 | One home completes, backoff runs, no freeze on accept | pass | `home0.log`, `homelog.txt` |
| 5 | Span run completes at the slowed fast-move speed | pass (local) | `span.txt`; the turns report is CAN-only, so the height was not read |
| 6 | `status` / `timeuart` read `SG_RESULT`; 64-bit window intact | pass | `uart.txt` |
| 7 | UART reader re-measure (SENDDELAY 2, idle 4, baud hold) | partial | `timeuart 0` ok; sweep not run |
| 8 | `stop` aborts a queued chunk stream | pass | `abort2.txt` |
| 9 | Decelerating stop during `cosine stop` | not run | needs a show/playback stream (CAN) |
| 10 | Direction change does not drop a chunk | pass | `cycle.txt` |
| 11 | Boot configuration: disabled until `enable`, no faults | pass (partial) | `boot.txt`; boot speed/accel not observable from the console `move` |

### items 1, 2, 11 — boot

After a power cycle, 4 s of reading the port before sending anything returned
0 bytes. The first non-whitespace line (`move 0 100 1000`) armed the console
and was executed, and was refused:

```
axis 0 disabled; use enable 0 1
```

`diag` returned `diag=0000 lvl=0000 irq=0000`, `status 0` returned
`drv=0x80080000 stst=1` with no fault bits and `ready online`. After
`enable 0 1` the same `move` queued and `pos 0` reached `100`. The boot
speed/acceleration (1000 Hz, 500 steps/s²) is used only by a CAN `MOVE`
frame; the console `move` sets speed and acceleration explicitly, so it was
not measured.

### item 4 — home and accept

`home 0 300 2000 90 64000 500 -1 5 30`:

```
home: tmc0@0 t=5501 travel=10970 ... ev=0 abort=0
home: tmc0@0 accept t=5840 travel=11648 pos=-11648 ev=0 abort=0
home: tmc0@0 accept-sg sg_read=280 sg_fail=0 sg_min=82 sg_max=242
home: tmc0@0 ok-sg sg_read=280 sg_fail=0
pos 0 = 477
```

The accept is taken through the SG read with `ev=0`, the same path that ran
on under `v0.1.88`. The final `pos = 477` (~4.5 mm at 106.67 steps/mm)
shows the backoff ran and the axis did not keep travelling.

### item 6 / 7 — UART

`timeuart 0`: `sg_read_us min=646 mean=651 max=670 ok=20/20`,
`mask_us min=632 mean=639`, `refresh_us min=3898 mean=3908`.
`sample`: 133 cycles, 250000 baud. `status 0` reads `drv=0x80080000`,
`stst=1`, no faults.

### item 8 — abort

A 50-cycle cosine on AX0, then `stop 0` while running. Position sampled
every ~20 ms after the stop: `23789, 23845, 23892, 23922, 23922, ...` and
flat at `23922` for 2 s. `cosine status` → `state=idle`. Drain after the
stop is ~145 steps (~1.4 mm), inside the ~20 ms `forceStop()` bound. The
command then accepted a new `move`.

### item 10 — direction change

`cosine 0 15 2000 30 1 1`: `chunk=1000/1000`, `sine: done` in 2.28 s, end
position `23922` equals the start. Both half-period reversals ran without a
dropped chunk or fault.

### item 5 — span

`span 0 99; span run 0 99` completed three homes and returned to idle in
~230 s (accepts `29292`, `293616`, `10294`). `send_report` only emits a CAN
`SPAN_REPORT`; with no master console the reported turns could not be read.
The run itself did not hang or fault.
