# 66 — Numeric entry keypad for panel configuration fields

Status: open (operator, 2026-12-31).

Group: panel UI / configuration

## Observed

On the MOTION screen the drum field stepped from 125.7 to 125.6/80.7-style
values with the +/- buttons; there is no way to type the exact value
(e.g. 80.0).  The existing +/- controls keep a fractional offset and are
too slow for wide ranges (drums, max steps/s, durations).

## Work

- Add a small numeric entry keypad (reuse the existing full-screen keypad
  pattern from the Wi-Fi password screen) for the panel configuration
  fields: drum circumference, v_max, a_max, max steps/s, homing distances
  and crawl speed, jog margin/distance/speed, move duration, test drop/
  speed/gap (and any other numeric value currently only +/- or presets).
- Tapping the value (or an EDIT button) opens the keypad; DONE validates
  against the field range and applies the value, CANCEL leaves it unchanged.
- Keep the +/- steppers and presets for quick adjustments.
- Host PNG run covers the keypad in both languages; layout audit clean.
- Host tests for keypad input/validation and field apply.

## Acceptance

- Exact entry of 80.0 mm drum is possible from the panel and reaches the
  node; invalid/out-of-range input is refused without changing the value.
- All numeric configuration fields have a consistent entry path.
- `./tests/run.sh`, host PNGs, and `pio run -d esp32gui -e esp32usb` pass.
