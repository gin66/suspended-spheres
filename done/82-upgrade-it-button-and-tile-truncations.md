# 82 — UPGRADE_IT: upgrade-all button, tile label and bottom row truncated

Status: resolved 2027-01-01 — host-verified: upgrade-all button widened to
224 px (row re-spaced), tile phase label at font 10 so "nessuna versione"
fits the tile, and the bottom row clears the screen per todo/76;
`output_upgrade_it.png` clean, layout audit clean (lang=it, en).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_upgrade_it.png`:

1. "AGGIORNA TUTTI OBSOLETI"
   (`lang.upgrade_all_outdated`, `lib/lang_core/src/lang_core.cpp:347`;
   fixed 200 px button at `esp32gui/ui/ui.cpp:3043`) cuts its label at the
   button edge.
2. Tile 25's "nessuna versione"
   (`lang.no_version`, `lib/lang_core/src/lang_core.cpp:460`) is wider
   than the tile and is cut at the tile's right edge.
3. The bottom tile row (24–29) is sliced at the screen bottom, as in the
   en render (todo/76).

## Suggested fix

Size the upgrade-all button to the it label; shrink the tile sub-label
font or wrap/clip it inside the tile; fix the grid height per todo/76.

## Acceptance

`output_upgrade_it.png`: button and tile labels fully readable, no tile
sliced at the screen bottom; host layout audit clean (lang=it).