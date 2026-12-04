# Panel SDK baseline — 2026-12-04 (commit 62401f3)

Baseline taken before the panel platform/board upgrade
(`doc/todo/panel-upgrade-1-platform.md` onward). The decision that chose the
upgrade path was recorded in the now-dropped
`doc/todo/panel-upgrade-0-sdk-path.md`.

Build: pioarduino `55.03.312-1` (Arduino 3.3.12 on ESP-IDF 5.5.5), board
`esp32-s3-devkitc-1`, `CONFIG_LCD_RGB_RESTART_IN_VSYNC=n`.

| env | RAM | Flash | image bytes |
|-----|-----|-------|-------------|
| `esp32can` (release) | 41.1 % (134584 / 327680 B) | 29.5 % (1856311 / 6291456 B) | 1881952 |
| `esp32usb` (bench)   | 41.6 % (136176 / 327680 B) | 29.9 % (1880683 / 6291456 B) | 1906784 |
| `esp32can_bench`     | 41.6 % (136176 / 327680 B) | 29.9 % (1880939 / 6291456 B) | 1907040 |

All three envs build clean. Panel behaviour at baseline: stable 800x480
scanout, 16 MHz PCLK with falling-edge sampling. `esp32can` links without the
bench console and without an embedded Fly image.

This is the reference the `panel-upgrade-4-validate.md` step compares against.