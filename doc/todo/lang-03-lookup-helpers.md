# lang-03: Route widget creation through the lookup helper

- Replace `make_label`/`make_button`/`make_kv` call sites with lookup-bearing
  variants (or a new `make_label_tr`) so English and Italian coexist.
- State-dependent labels (e.g. "HIDE"/"SHOW", status strip, toggle buttons)
  must be re-set from the lookup on language change.
- Keep the factories allocation-free and allocation stable; no new LVGL API.
