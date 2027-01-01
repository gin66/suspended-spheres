# 75 — MOTOR: assign mini-grid sliced at card bottom, scroll arrows at screen edge

Status: resolved 2027-01-01 — host-verified: the grid viewport is 142 px
(five full tile rows, ends on a row boundary), the scroll buttons sit at
y=176 fully inside the card and the card border clears the screen edge.
No tile sliced, no control on the edge. Host PNG (en + it) clean, layout
audit clean.

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_motor.png`: the ASSIGN TO GRID POSITION mini-grid
(bottom-left card) overflows its container — the last visible row (tiles
50–57) is sliced mid-tile at the card bottom, tiles 50–55 lose their bottom
borders — and the ^/v scroll buttons sit at the very bottom of the screen,
half outside the card. Same defect in `output_motor_it.png` (todo/79).

## Suggested fix

Fit the mini-grid viewport inside the card: either reduce the tile rows
shown, move the scroll buttons inside the card boundary, or grow the card
within the screen. The grid may scroll, but no tile may be sliced at a
border and no control may sit on the screen edge.

## Acceptance

All visible tiles fully inside the card border and both scroll buttons
fully on-screen in `output_motor.png` (and `output_motor_it.png`, todo/79);
host layout audit clean.