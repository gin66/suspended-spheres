# Bench TODO

## Console / firmware visibility

- [ ] Show the current microsteps in `status` from the firmware shadow
  (`tmc2209::microsteps(axis)`), e.g. `micro=4`. CHOPCONF reads fail ~7/8 on
  this rig and the `read` table does not decode MRES.
- [ ] Decode MRES in `read <axis>`:
  `microsteps = 256 >> ((CHOPCONF >> 24) & 0xF)` (4 = 16 µstep, 6 = 4 µstep).
- [ ] Optional: echo the resulting setting in the `micro` command reply.

## Motion / chopper

- [ ] Fleet idle > 1 s: if every stepper has been at standstill for more than
  1 s, switch the chopper to StealthChop for the quiet hold; switch back to
  SpreadCycle before the next move. Needs a shared idle timer and a mode
  policy; never switch while an axis is moving.
- [x] Non-stealth motion: 32 µstep runs after the chunk fix. c80 32 µstep:
  6.0–3.0 s pass, 2.5 s fails at the same 2.09 m/s as 16 µstep. The 200 k
  step/s ceiling still caps the fastest points (c80 2.0 s; c50 2.5 s and
  below).

## Homing

- [ ] Home geometry: retract `r` before the search and pull back `b` from the
  endstop; require `b > 2r` so a reversed (double-home) search cannot press
  into the endstop during its pre-down. Today `r = b = 30 mm`.
- [x] Homing speed: the tool now uses 125 full-step/s and 4000 full-step/s²,
  scaled by microsteps (500/2000/4000 µstep/s; 16 000/64 000/128 000
  µstep/s²). This fixed the AX2 32 µstep false top: the reference reached the
  real top at 31,685 steps = 396 mm, start home 4,793 steps. The firmware and
  panel defaults are still 2000/64 000 at 16 µstep; re-check homes at 16/32
  after any default change.
- [x] 32 µstep cosine: the last partial chunk is merged when it would be
  below 200 µs. c80 32 µstep: 6.0–3.0 s pass, 2.5 s fails at the same
  2.09 m/s as 16 µstep (motor/voltage).
- [ ] Reduce the endstop hold from 10 s to 1 s: `HOME_SETTLE_MS` in
  `tools/bench_cosine_test.py`, the `settle_ms` argument the bench scripts pass
  to `home`, and the `homing::Config::settle_ms` default in
  `rp2040/src/homing.h`. The 10 s hold was for pendulum settle; re-check homing
  repeatability at 1 s and update `doc/bring_up_test_spec.md` if accepted.

## Firmware / bootloader

- [ ] CAN Katapult: not installed. The local PlatformIO toolchain has no
  `libc_nano`/LTO and no `katapult.uf2` is present. Obtain a stock
  `arm-none-eabi-gcc` (newlib-nano) or a prebuilt `katapult.uf2` (CAN, RX
  GPIO 4, TX GPIO 5, 1 Mbit/s, `GENERIC_03H CLKDIV 4`, no deployment); flash
  it at `0x10000000`, then the `fly_micro4_katapult` app at `0x10004000`.
