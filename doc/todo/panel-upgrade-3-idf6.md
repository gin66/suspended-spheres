# Arduino 4.0 / IDF 6.1 source fixes

After `panel-upgrade-2-board-flags.md`.

- [ ] `src/board_ws7.cpp:358-377`: RGB panel GPIO fields are now `gpio_num_t`; cast or use `GPIO_NUM_*`. Set `disp_gpio_num = GPIO_NUM_NC`.
- [ ] Set `panel_config.in_color_format = LCD_COLOR_FMT_RGB565` and `out_color_format`; `bits_per_pixel` is gone in IDF 6.
- [ ] Verify `data_gpio_nums[]` is `gpio_num_t[16]`.
- [ ] Add explicit FreeRTOS includes where driver headers previously pulled them in.
- [ ] `driver/twai.h` is deprecated in IDF 6; suppress the warning for now and add a follow-up to migrate to `esp_twai.h`.
- [ ] Recheck `esp_http_client` + cert bundle, `WebServer` 4.0 request/state behaviour, `SPIFFS`, `Preferences`, SDSPI, and USB/Serial routing.
- [ ] Confirm `ARDUINO_USB_MODE=0` still leaves GPIO 19/20 free for CAN.
