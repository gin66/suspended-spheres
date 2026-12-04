# lang-06: Settings screen LANGUAGE selector

- Add a LANGUAGE entry + EN/IT selector in build_settings(); wire to the
  preference from lang-05.
- On change: set current lang, re-apply visible screen labels only (see lang-07),
  and re-assert the selector label. Do not rebuild the screen.
