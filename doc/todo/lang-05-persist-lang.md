# lang-05: Persist selection in Preferences

- In `esp32gui/src/main.cpp` (existing "ssui" namespace): add `getString("lang",
  "en")` at boot and `putString("lang", selected)` on change.
- Default to English when the key is absent. Persist only on user change.
