# lang-04: Latin-1-capable font

- Embed a font covering Latin-1 accents (e.g. Montserrat unicode variant or
  DejaVu) — the bundled Montserrat fonts cover only BMP 32..126, so Italian
  accents (à è é ò ù â î ô û ñ) have no glyphs today.
- Keep one shared font or fall back cleanly between English and Italian.
- Re-check glyph coverage and confirm no layout/overlay regressions in the host
  PNG snapshot.
