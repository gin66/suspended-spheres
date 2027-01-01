# 77 — SHOW_IT: status bar "posizioni" truncated, library row clipped

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_show_it.png` (same in
`output_show_paused_it.png`, todo/78):

1. The bottom status bar reads `CAN in esecuzione MOCK | 4/4 schede |
   12/120 po` — "posizioni" is truncated at the LINGUA block
   (`lang.fmt_can_status_2`, `lib/lang_core/src/lang_core.cpp:490`,
   label set at `esp32gui/ui/ui.cpp:4206`).
2. The library `wave_test.hbp` row wraps "non valido" to two lines and the
   second line is clipped at the card bottom border (todo/73/74 defect,
   worse in it).
3. The library summary shows English "SD library ready" on an it screen —
   untranslated string.

## Suggested fix

Widen the status label or shorten the it status format so "posizioni"
fits beside LINGUA; fix the library card per todo/73; add an it entry for
the "SD library ready" string.

## Acceptance

`output_show_it.png` and `output_show_paused_it.png`: status bar complete,
no clipped library row, no English strings on an it screen; host layout
audit clean (lang=it).