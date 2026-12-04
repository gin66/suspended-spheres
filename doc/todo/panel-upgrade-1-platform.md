# Panel platform and board switch

Start from the path chosen in `panel-upgrade-0-sdk-path.md`. The steps below
are the official `espressif32@9.0.0` path. A different choice in that file
replaces the URL and the board line before these boxes are checked.

- [ ] `esp32gui/platformio.ini:19`: replace the pioarduino ZIP URL with `platformio/espressif32@~9.0.0`.
- [ ] `esp32gui/platformio.ini:20`: `board = waveshare_esp32_s3_touch_lcd_7`.
- [ ] Remove the empty `platform_packages =` (`:34`).
- [ ] `.github/workflows/release.yml:91`: install the official platform instead of the pioarduino ZIP.
- [ ] Remove the pioarduino `espidf.py` sed patch (`release.yml:92-96`) and likely `pin_python.py`; they are hybrid-build workarounds.
- [ ] Test whether `drop_optional_components.py` is still needed (`release.yml:119-124`); remove it and `AGENTS.md` platform text if Arduino 4.0 precompiled libs no longer pull RainMaker/Zigbee.
- [ ] Update `esp32cantx/platformio.ini` too if the repo should stay on one platform version.
