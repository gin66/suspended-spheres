# 76 — FIRMWARE: bottom tile row sliced at screen bottom

Status: resolved 2027-01-01 — host-verified: tile height 44→42 and the tile
container 242→226, so the last row ends ~20 px above the screen bottom with
its border fully visible in `output_upgrade.png`; layout audit clean.

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_upgrade.png`: the 30-tile fleet grid ends with a
row (tiles 24–29, "queued") that is sliced at the screen bottom — tiles
have no visible bottom border and the text sits on the edge. Same defect in
`output_upgrade_it.png` (todo/82, which adds two more truncations).

## Suggested fix

Make the tile grid fit the available height: either scroll the grid inside
a bordered viewport (scrollbar or fade as a scroll affordance), or reduce
the tile height / gap so all rows end above the screen bottom with margin.

## Acceptance

No tile sliced or sitting on the screen bottom in `output_upgrade.png`
(and `output_upgrade_it.png`, todo/82); host layout audit clean.