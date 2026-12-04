# lang-07: Apply language switch visible-only

- Implement `lang_apply_visible()`: re-apply translatable labels on the visible
  screen only (no full rebuild), reading the active `lang` struct fields.
- Refresh only the visible screen via the existing ui_update() path; respect the
  partial-render constraint (BOARD_WS7_FULL_FRAME=0) and
  doc/UI-performance.md.
