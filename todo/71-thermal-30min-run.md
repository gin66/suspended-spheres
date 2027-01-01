# 71 — Thermal soak: 30-minute motor run with end temperature

Status: open. Bench observation 2027-01-01, production v0.1.132.

Group: thermal (Fly + TMC2209 + motors)

## Observed

- During the 600.5 s outputs-on soak the Fly die sensor climbed
  51 → 52 °C (`mcu_temp_c`), roughly flat.
- After the run, with the drivers still enabled and the board at rest
  for a few minutes, a thermal camera read the Fly at **~57 °C** —
  higher than the die sensor reading taken during the run. The
  board keeps dissipating after motion stops; the die sensor during
  run is not the worst-case surface temperature.

## Plan

1. Run the show (or sine) continuously ~30 minutes, motors on, bench
   power within the recorded 20 V / 1.0 A limit (four motors at 300 mA
   can exceed 1 A — record the actual supply setting).
2. Measure at the end, immediately and after a few minutes' rest:
   Fly die sensor (`temp`), Fly surface with the thermal camera, each
   TMC2209 package, each motor case if reachable.
3. Record the row in doc/bench/tmc2209/ and the steady-state values in
   doc/uart_thermal_test.md context; note ambient.

## Acceptance

A recorded table of temperatures at t=0, t=30 min run, and after rest,
with the supply setting and ambient noted. No pass/fail threshold yet —
this is the baseline the installation thermal budget needs.