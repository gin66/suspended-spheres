# lang-08: Host PNG snapshots + layout audit

- Extend the host harness (esp32gui/host) to support a language mode (--lang /
  env var) and regenerate the per-screen PNGs for both English and Italian.
- Run `cmake --build esp32gui/host/build` and the harness; confirm
  "layout audit: clean" in both languages.
