# Panel SDK path

`esp32gui` moves off the pioarduino ZIP. This file is the decision. The
later `panel-upgrade-*.md` files assume the path chosen here.

- [ ] Confirm whether the panel still requires `CONFIG_LCD_RGB_RESTART_IN_VSYNC=n` (`esp32gui/platformio.ini:62-66`). Official `espressif32@9.0.0` is Arduino 4.0.0 / IDF 6.1.1 with precompiled Arduino libs and no pioarduino `custom_sdkconfig` hook. The Arduino S3 libs are built with `CONFIG_LCD_RGB_RESTART_IN_VSYNC=y`.
- [ ] Pick one:
  - [ ] Official `9.0.0`, drop `custom_sdkconfig`, then prove the panel has no GDMA-restart stripes. If it does, this path is out.
  - [ ] pioarduino `61.04.00` (Arduino 4.0.0) + copy the official `waveshare_esp32_s3_touch_lcd_7.json` board locally, keeping `custom_sdkconfig`.
  - [ ] ESP-IDF framework with `sdkconfig.defaults`, if Arduino-as-component is acceptable.
- [ ] Baseline the current panel image (`pio run -d esp32gui -e esp32can`) and record size/heap/panel behaviour for comparison.
