# 80 — MOTION_IT: reset-defaults button cut at right screen edge

Status: resolved 2027-01-01 — host-verified: the jog row re-laid out (SAVE at
300 w=150, RESET at 456 w=212) so "RIPRISTINA PREDEFINITI" renders fully
readable inside the card in `output_motion_it.png`; layout audit clean
(lang=it, en).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_motion_it.png`: the DERIVED card's second button
reads "RIPRISTINA PREDEFINI" — the button
(`lang.reset_defaults`, `lib/lang_core/src/lang_core.cpp:354`; built at
`esp32gui/ui/ui.cpp:2924` with a fixed 176 px width) is cut at the right
screen edge: the it label does not fit the fixed button width/position.
The en render (`RESET DEFAULTS`) fits; only it breaks.

## Suggested fix

Widen the button (and its card slot) for the it label, or shorten the it
string, so the full label renders inside the card with margin.

## Acceptance

`output_motion_it.png`: "RIPRISTINA PREDEFINITI" fully readable inside the
card; host layout audit clean (lang=it).