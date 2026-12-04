# Panel upgrade validation — 2026-12-04

Host-side validation after the panel platform/board upgrade
(`doc/todo/panel-upgrade-1-platform.md` onward). The baseline is
`doc/bench/panel/2026-12-04-sdk-baseline/note.md`.

## Builds (pioarduino 61.04.00, Arduino 4.0.0 / ESP-IDF 6.1.1)

| env | RAM | Flash | image bytes |
|-----|-----|-------|-------------|
| `esp32can` (release) | 41.5 % (135940 / 327680 B) | 30.4 % (1915122 / 6291456 B) | 1941088 |
| `esp32usb` (bench)   | 42.0 % (137540 / 327680 B) | 30.8 % (1939654 / 6291456 B) | 1966080 |
| `esp32can_bench`     | 42.0 % (137540 / 327680 B) | 30.8 % (1939910 / 6291456 B) | 1966336 |

All three envs build clean. The flash/RAM increase over the baseline
(`esp32can` 1881952 -> 1941088 B) is the larger Arduino 4.0 / IDF 6.1
toolchain, not a regression in this project's code.

## Host tests

`./tests/run.sh` — **all 594 tests passed**.

## Host screen preview

`esp32gui/host/build/esp32gui_host` — **layout audit: clean**; every
screen PNG renders at 800x480 with no overlapping widgets.

## Hardware validation (pending the physical panel)

Not run here; requires the house panel. Checklist for the bench:

- boot log, panel init/reset, touch
- CH422G USB/CAN readback, SD mount
- 1 Mbit/s CAN, GitHub HTTPS update, panel OTA
- no stripes / tearing on the 800x480 scanout