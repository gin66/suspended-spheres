# 64 — Panel motion configuration and removal of Fly hardcoded values

Status: host implemented and PNG-reviewed 2026-12-31 (725 tests, pio fly +
esp32usb build, host PNG layout clean, operator approved after margin fix);
HW/bench verification pending.

Group: configuration (panel → Fly)

## Fields the panel must own (operator, 2026-12-31)

- Drum circumference or diameter as a numeric entry, for all axes or
  dedicated per motor.
- `a_max` (default 1.5 m/s²; may be raised, e.g. 2 m/s²).
- `v_max` (the decided value; configurable so it can be raised a bit).
- `max_steps/s` (measured motor class, identical for all motors).
- Homing pre-down / crawl distance + speed / post-down, and the distance of
  position 0 from the endstop.
- Other installation/arbitrary constants that make sense from the 38
  inventory (jog margin, default jog distance/speed, move-to duration).

## Work

1. Extend the panel config record (v3 currently holds
   `drum_circumference_0p1mm` and a per-position override) with the fields
   above, documented defaults, and validation ranges. Reuse
   `cfg->test_speed_mm_s` or make it one of these; no duplicate speed.
2. Send them to the node beside/with the DRUM frame (existing PARAM
   framing or a new param frame), applying all of them atomically per axis
   so a drum change cannot leave old limits behind.
3. Node: use the received values per axis; remove compile-time motion/
   homing constants when a value is known (45, 38). A value with no frame
   behind it falls back explicitly and says so.
4. Show the derived limits (`steps/mm`, max speed, max acceleration, max
   stroke) in the commissioning readout so the operator can check them.
5. Host tests: frame packing/unpacking, panel save/load/migration, node
   apply-on-change, and fallback when missing.

## Acceptance

- No duplicate speed/accel/drum/homing constant on the Fly while the panel
  value is known; fallback explicit.
- Changing a field on the panel changes the node's derived values without
  a firmware edit and is visible in the readout.
- `./tests/run.sh`, `pio run` (rp2040), `pio run -d esp32gui -e esp32usb`
  compile; config migration test.

## References

- `todo/38-magic-constants-to-panel-config.md` (inventory)
- `todo/45-drum-derived-motion-limits.md`
- `esp32gui/include/config_store.h`, `esp32gui/src/commission.cpp`
- `doc/system_requirements.md` FR-MOT-017, FR-MOT-018.
