# 85 — WIFI OFF_IT: hint truncated at card edge, second line untranslated

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_wifi_off_it.png`: the hint block reads
"WiFi spento. Collega per i download o avvia AP per caricar" — the first
line (`lang.hint_wifi_off_2`, `lib/lang_core/src/lang_core.cpp:410`) is cut
at the card right edge — and the second line is English ("WiFi is off;
nothing starts until you choose a mode.", `lang.hint_wifi_off`,
`lib/lang_core/src/lang_core.cpp:141`): the it table has no override for
that key, so it falls back to en.

## Suggested fix

Add an it entry for `hint_wifi_off` and let `hint_wifi_off_2` wrap to two
lines inside the card (or shorten it) so nothing is cut at the edge.

## Acceptance

`output_wifi_off_it.png`: both hint lines complete, fully translated,
inside the card; host layout audit clean (lang=it).