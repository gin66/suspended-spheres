# lang-01: Add language key map and lookup helper

- Add `esp32gui/ui/lang.h` / `lang.cpp`: `lang_t { lang_en = 0, lang_it = 1 }`,
  `const char *tr(const char *key)` returning EN or IT for the current language.
- Key map must cover every translatable literal in `ui/ui.cpp` (titles, buttons,
  hints, hub card titles/descriptions, Settings keys & preset texts, status-strip
  words, overlays, WiFi modal labels). Keep language-independent strings
  (numbers, IDs, CAN hex, symbols, log lines) untranslated.
- Keep lookup cheap and allocation-free (integer key or hashed string compare,
  no strdup). See doc/esp32gui_language_support.md for the full inventory.
