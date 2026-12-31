# 67 — Bench serial command to simulate a touch at (x, y) for t ms

Status: open (operator, 2026-12-31).

Group: panel bench tooling

## Request

Add a panel bench-console command (SS_BENCH_CONSOLE only) that simulates a
touch/pointer press at screen coordinate `x y` for `t` milliseconds, so the
host can drive the real UI screens over serial (e.g. MOTION fields, preset
buttons, SAVE, screen navigation) and run the configuration tests without
manual tapping.

## Shape

- Command like `touch <x> <y> <ms>` (plus `touch release` / `touch cancel`
  for a stuck press), coordinates in the 800x480 panel space.
- Feeds the same LVGL input path as `panel_touch_read_cb` (pressed state,
  x/y, then release after `t` ms), not a second UI action path.
- Logs coordinate, duration, and action latency; bench-only, absent from
  release-gated builds (`SS_RELEASE`).
- Works together with the existing `press <name>` hook; no behavior change
  in production firmware.

## Acceptance

- From serial: `touch` navigates screens, taps presets/+/−/SAVE/EDIT
  controls, and opens the numeric keypad once available; release always
  fires (or `touch cancel` recovers a missed release).
- Host tests cover the command parser and the simulated press/release
  state machine; the real panel drives a full config sequence over serial.
- `./tests/run.sh`, host PNGs, `pio run -d esp32gui -e esp32usb` pass.
