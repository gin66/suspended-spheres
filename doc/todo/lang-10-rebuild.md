# lang-10: Host + firmware rebuild

- Rebuild the host harness and the esp32gui bench images
  (`pio run -d esp32gui -e esp32usb`); confirm no regressions.
- Verify Preferences persistence and boot path on the panel (bench) if available.
