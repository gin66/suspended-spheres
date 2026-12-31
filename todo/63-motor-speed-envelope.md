# 63 — Physical motor speed/acceleration envelope and margin

Status: open (split from 45 / 62, 2026-12-31).

Group: motion-precaution (physical limits)

## Rule (operator, 2026-12-31)

Only physical limits are hard and the system must stay inside them at all
means. The measured motor capability is the basis; we stay comfortably
below it. Besides the motor, the physical limits include gravity (thread
tension), the maximum thread force, and bouncing balls.

## Known measurements (reference, do not invent numbers)

- Unloaded M0 full NEMA-17, SpreadCycle, 300 mA, 1/16: `f_stall` ≈
  74 kstep/s (76 k lost), `doc/bench/tmc2209/2026-11-10-M0-SP-300-16-01/`.
  Existing margin rule `f_op ≤ 0.7 × f_stall` = 51.8 kstep/s. StealthChop
  M0 is only 18 kstep/s; StealthChop is for StallGuard homing, not motion.
- Unloaded M2 pancake, SpreadCycle: ≥ 94 kstep/s (stopped for mechanical
  noise, not a stall).
- Loaded (pancake, 40 mm spool, free hang, design 50 g, SpreadCycle, 1/16,
  300/500/800 mA): 0.5–2.0 m/s and 0.25 g / 0.5 g accel pairs were ok; at
  0.5 g the 2.0 m/s setpoint was reached, `doc/tmc2209_characterization.md`
  "Measured results (2026-11-15 ...)".
- 2 ms playback chunk ceiling: 64 kstep/s (128 steps / 2 ms).

## Work

1. Define the motor-class `max_steps/s` default and the operating margin
   from these measurements (unloaded and loaded 50 g), identical for all
   axes. State whether acceleration has a motor bound or only the
   downward `g` floor plus the configured `a_max`.
2. Measure/quantify the missing physical parts: loaded 50 g at the chosen
   margin (lift and lower, bouncing/oscillation), thread maximum operating
   force (`IR-MECH-002 ≥ 10 × F_home`, ≥ 5 N), and the downward tension
   floor (`a_down < g`, `FR-MOT-012`).
3. Record the numbers and derivation in `doc/mechanical_analysis.md` and
   `doc/tmc2209_characterization.md`; no derivation in code comments.
4. Provide the default table/constant used by 45 when the panel has not
   sent a `max_steps/s` / `v_max` / `a_max`.

## Acceptance

- A written, measured physical envelope with margin covering speed,
  acceleration, gravity/tension, thread force and bouncing.
- Host tests assert the derived limits from the default/measured values
  and that a request above them is clamped/reported, never executed.
- No unloaded failure speed is used as a capability without the margin.

## References

- `doc/tmc2209_characterization.md`, `doc/bench/tmc2209/`
- `doc/mechanical_analysis.md` §2, §3, §4, §5, §8
- `doc/system_requirements.md` ASM-015, FR-MOT-003, FR-MOT-012, IR-MECH-002.
