# 78 — SHOW PAUSED_IT: status bar and library clipping

Status: resolved 2027-01-01 — host-verified: the paused it render shows the
same fixes as todo/77 (complete status bar, unclipped library rows,
"Libreria SD pronta"); `output_show_paused_it.png` clean, layout audit clean.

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