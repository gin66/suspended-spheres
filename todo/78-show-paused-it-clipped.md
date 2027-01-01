# 78 — SHOW PAUSED_IT: status bar and library clipping

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_show_paused_it.png`: same three defects as
todo/77 — `12/120 po` truncated status bar, clipped `non valido` library
row, untranslated "SD library ready". Kept as its own item because the
audit is per PNG.

## Suggested fix

Fix once per todo/77; this PNG verifies the paused state.

## Acceptance

Same as todo/77, checked against `output_show_paused_it.png`.