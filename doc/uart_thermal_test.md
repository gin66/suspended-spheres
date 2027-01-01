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
| Hot image: CAN off, steppers started, then the recorder. One axis enabled at the homing current, a slow move that stays inside the known stroke, the same round-robin on all four addresses. One capture after several minutes of motion. | See whether the hot die moves the reply rate or raises `stoplow`, on the production STEP pin. |
| Only while the PIO1 image does not exist. Same gaplog image, `enable` on, a small `VACTUAL`, PIO0 still recording. | Heat the power stage without the STEP pin. `raw` refuses `VACTUAL`, so the write is a dedicated bench command and is cleared to 0 before the axis is left. |

`doc/bench/tmc2209/<run_id>/note.md` holds the `stats` delta, the captures,
and `otpw`/`ot` from `status`. can2040 on core 1 is a separate run. One
motor, a person watching, and the velocity or `VACTUAL` written back to 0
before the axis is left.

Cold row, 2027-01-01: `doc/bench/tmc2209/2027-01-01-uart-cold/note.md`.
600.4 s, `rd_fail=0`, `wr_fail=0`, `sg_fail=0`, `otpw=0`. One GCONF capture
matches the 27 Dec gap (100.5 µs, reply +1.7 % versus the request).

Hot row, 2027-01-01: `doc/bench/tmc2209/2027-01-01-uart-hot/note.md`.
`fly_micro4_gapstep`, recorder on PIO1 SM0. Axis 3 at 300 mA, 600.5 s,
`rd_fail=0`, `wr_fail=0`, `sg_fail=0`, `otpw=0`. The capture during the
pattern is gap 100.3 µs, reply +1.4 % versus the request. `otpw` never
rose, so the die did not report a thermal shift. Axis 3 was left enabled,
in standstill. The Fly is on the gapstep image. Katapult was already
removed by the earlier debug load.
