# 73 — SHOW: library card overflows its bottom border (wave_test row clipped)

Status: resolved 2027-01-01 — host-verified: size/flag labels are single-line
(60 px, CLIP) so rows stay uniform, and the list viewport is 140 px so four
full rows render and the fifth scrolls fully hidden; no row sliced at the card
border. Host PNG (en + it) clean, layout audit clean.

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_show.png` (same defect in `output_show_paused.png`,
todo/74): the LIBRARY panel is a fixed 344×192 card
(`esp32gui/ui/ui.cpp:2118`, `make_panel(s, 356, 212, 344, 192)`); its row
list (`ui.cpp:2130-2139`, 274×130, 4 px row gap) shows five entries. The
`spiral.hbp` size label "2048 KB" wraps to two lines inside the row width,
making that row taller than its neighbours (uneven rows, misaligned +/−
buttons), and the last visible row (`wave_test.hbp` / "invalid") sits flush
against — and is sliced by — the panel's bottom border: the row's bottom
edge and rounded corners are lost.

## Suggested fix

Keep rows uniform so five fit inside the card: constrain the size label to
one line (fixed width + `LV_LABEL_LONG_CLIP`/ellipsis, or shorter format),
and/or give the panel/list enough height for five single-line rows. The
list is scrollable (`LV_DIR_VER`, scrollbar off, scroll arrows), so a
fully hidden last row is acceptable; a half-sliced row at the border is not.

## Acceptance

All library rows fully inside the panel border (no sliced row, no border
crossing) in `output_show.png` and `output_show_paused.png`, both
languages; host layout audit clean.