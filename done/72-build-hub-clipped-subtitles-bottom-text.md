# 72 — BUILD hub: entry subtitles clipped, oversized bottom hint text

Status: resolved 2027-01-01 — host-verified: foot panel and `lang.hint_build_flow` removed from the BUILD hub (en + it tables); rows re-balanced (row_h 46, step 50) so every description renders inside the row. Host PNG (en + it) clean, layout audit clean, 740 host tests pass.

Group: panel UI / layout

## Observed

On the BUILD hub screen (`build_setup_hub`, `esp32gui/ui/ui.cpp:3630`):

1. The **second line of each menu entry** (the muted description under the
   title) is not readable anymore.
2. The **large text block at the bottom** — "Boards, then grid, then
   motors, then test.  Tap BUILD again to return." (`lang.hint_build_flow`,
   `lib/lang_core/src/lang_core.cpp:124`) — is unnecessary and too large.

Confirmed visually in `esp32gui/host/png/output_setup.png` (rendered
2026-12-31 18:06, after d4d6fe7): every description line is cut through
the middle of the glyphs by the 38 px row edge.

## Root cause (code)

- Commit d4d6fe7 added the POSE entry and shrank the rows to fit seven:
  `row_h 46 → 38`, `step 50 → 42` (`ui.cpp:3656-3657`). The description
  label is still placed at y=26 with font 12
  (`ui.cpp:3682-3684`); the label is ~15 px tall, so it runs past the
  38 px row height and is clipped at the row edge. The title (font 20 at
  y=0) still fits, which is why only the second line broke.
- The foot panel is 92 px tall (`ui.cpp:3691-3698`) holding one wrapped
  14 px sentence. With seven rows at step 42 the last row ends at
  y=346; the foot starts at y=356. Removing or shrinking the foot frees
  vertical space that could instead be given back to the rows.

## Suggested fix

- Remove the foot panel and `lang.hint_build_flow` from the hub (all
  three languages), or reduce it to one short line.
- Re-balance the row geometry so the description fits: either restore a
  taller row/step (7 rows × step ~46 still fit above y=448 with no foot)
  or move the description up / shrink to font 12 with the row padding
  adjusted. Check against the host harness audit and the PNG output
  (`esp32gui/host/build/esp32gui_host esp32gui/host/png`).

## Acceptance

- Every entry's second line fully readable on the PNG output.
- No large text block at the bottom of the BUILD hub.
- Host layout audit clean (`layout audit: clean`).