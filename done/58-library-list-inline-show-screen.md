# 58 — Library must be a visible list on the SHOW screen, not a subscreen

Status: host-verified 2026-12-30 — implemented: the library is an inline
list on SHOW (rows select, +/− queues/retires, REFRESH rescans in place;
invalid files shown but not queueable), the UI_SCREEN_ANIMATIONS subscreen
and its summary card are removed, and the precaution STOP still takes the
library slot while the show runs. Host PNG harness audits clean in idle,
paused and playing states (en + it); 708 host tests pass; esp32can_bench
builds. HW-verified 2026-12-31 on the bench (v0.1.121, operator-confirmed;
todo/42 and todo/43 now land on this inline SHOW layout). Closed.

Group: esp32gui-ui (SHOW / animation library)

## Observed

- `build_show()` (`esp32gui/ui/ui.cpp:1737-1753`) makes the right-hand
  `library` panel a single clickable label (`LIBRARY` + count/arrow) that
  navigates to `UI_SCREEN_ANIMATIONS`.
- The actual `/sdcard/animations/*.hbp` list lives only in
  `build_animations()` (`ui.cpp:1809-1845`), on a subscreen with its own
  Refresh / Load Selected panel and a Back button.
- The operator has to leave SHOW to see which animations exist and to
  add/remove a playlist entry. The design text already says "Library is
  part of SHOW" (`doc/esp32gui_ui_design.md` §SHOW); the summary-card
  detour contradicts the anticipated direct list.

## Requirement

- The animation library list (`/sdcard/animations/*.hbp`: name, duration,
  valid/size summary as already available) is visible directly on the
  SHOW screen, scrollable in place, alongside the playlist and transport.
- The operator can select an animation, add/remove it from the playlist,
  and start or load it from SHOW without navigating to a subscreen. The
  separate `UI_SCREEN_ANIMATIONS` summary-card/back detour is removed or
  reduced to a secondary management view, not the only way to see the
  list.
- Keep the show precaution surface: while a take is playing, a large,
  immediate **STOP** stays available and the selected playlist/animation
  remains identifiable (decide whether the inline library is hidden in
  place or STOP takes its slot, and ensure the list is not the only way
  to stop).
- Bilingual labels (EN/IT), host PNG harness layout audit clean in idle,
  paused and playing states; no overlap/clipping in the 800×480 layout.
- Coordinate with todo/42 (effective max range on SHOW) and todo/43
  (ALL UP/DOWN and POSE on the show/animation surface) so those controls
  land on the inline SHOW layout instead of the removed subscreen.

## Acceptance

- On the panel (host PNGs first, then HW) SHOW shows the actual library
  list without a tap-through; tapping an item selects it and the
  add/remove action updates the playlist.
- A file that fails HBP validation is still excluded/flagged as before;
  SD refresh updates the visible list in place.
- While playing, STOP remains prominent and reachable in one tap; the
  screen does not jump to a different subscreen.
- Host layout audit clean and both language PNGs reviewed.
