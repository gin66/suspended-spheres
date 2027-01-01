# 79 — MOTOR_IT: reset-defaults button cut at screen edge, grid sliced

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_motor_it.png`:

1. The REVERT button label "RIPRISTINA PREDEFINITI"
   (`lang.reset_defaults`, `lib/lang_core/src/lang_core.cpp:354`) overflows
   its button and is cut at the right screen edge (the button row extends
   past the card/screen boundary).
2. The ASSIGN TO GRID POSITION mini-grid is sliced at the bottom exactly as
   in the en render (todo/75), and the v scroll button is half off the
   screen bottom.

## Suggested fix

Size the button to the it label or wrap it to two lines inside the button;
fix the mini-grid overflow per todo/75.

## Acceptance

`output_motor_it.png`: no text or button cut at any screen/card edge, all
visible tiles inside the card; host layout audit clean (lang=it).