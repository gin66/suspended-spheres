# Panel flags the board JSON now supplies

After `panel-upgrade-1-platform.md`.

- [ ] Remove `board_build.f_cpu` (`esp32gui/platformio.ini:23`); the board JSON sets 240 MHz.
- [ ] Remove `board_build.extra_flags` (`:32`); the board supplies the variant/core flags.
- [ ] Keep `build_unflags = -DARDUINO_USB_MODE=1` (`:60`): the new board JSON again defines `ARDUINO_USB_MODE=1`, and this project needs `0`.
- [ ] Keep `-DARDUINO_USB_MODE=0` and `-DARDUINO_USB_CDC_ON_BOOT=0` (`:45-46`).
- [ ] Keep the 16 MB overrides (`:24-25,28`): the board JSON advertises 8 MB and a different partition table.
- [ ] Keep `qio_opi`, `filesystem = spiffs`, and `partitions_16m.csv`.
- [ ] Replace `-D IS_WAVESHARE_LCD7` (`:47`) with the board-provided `ARDUINO_WAVESHARE_ESP32_S3_TOUCH_LCD_7` guard; update `include/board_ws7.h:7` and `src/board_ws7.cpp:6`.
- [ ] Alias the duplicated pin numbers in `include/board_ws7.h` to the new variant macros: `WS_LCD_VSYNC/HSYNC/DE/PCLK`, `WS_LCD_B3..R7`, `WS_TP_SDA/SCL`, `WS_CAN_RXD/TXD`. Keep `BOARD_WS7_IO_*` (CH422G bits) and the SD SPI pins 11/12/13, which the variant does not define.
- [ ] Use `WS_CAN_TXD/RXD` as defaults in `src/can_transport_twai.cpp:5-10`.
- [ ] After aliasing, remove redundant flags that equal header defaults: `BOARD_WS7_PCLK_HZ`, `BOARD_WS7_PCLK_ACTIVE_NEG`, `BOARD_WS7_FULL_FRAME`, `BOARD_WS7_BOUNCE_LINES`. Keep touch offsets and `BOARD_WS7_DRAW_LINES`.
- [ ] Keep `BOARD_HAS_PSRAM` / `CONFIG_SPIRAM_CACHE_WORKAROUND` until a build/heap test proves `memory_type = qio_opi` supplies them.
