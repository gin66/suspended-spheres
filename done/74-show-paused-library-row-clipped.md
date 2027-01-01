# 74 — SHOW PAUSED: library row clipped at card bottom border

Status: resolved 2027-01-01 — host-verified: the paused-state render shows
the same fixed library card as todo/73 (four full rows, no sliced row);
`output_show_paused.png` clean, layout audit clean.

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_show_paused.png`: paused state of the SHOW screen
keeps the LIBRARY card, and the same overflow as todo/73 is visible — the
last row (`wave_test.hbp`) is sliced by the panel's bottom border and the
wrapped "2048 KB" label makes rows uneven. Same root cause and same fix as
todo/73; kept as its own item because the audit is per PNG.

## Suggested fix

Fix once in the SHOW library card (todo/73); this PNG verifies the paused
state renders the same card without clipping.

## Acceptance

Same as todo/73, checked against `output_show_paused.png`.