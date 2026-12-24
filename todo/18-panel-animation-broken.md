# Panel animation playback is completely broken

Status: open (trace 24 Dec; panel repro required)
Group: panel-animation (esp32gui SHOW / SD animation library)

## Observed (reported by user, 22 Dec; no webapp is involved)

- Animation playback does not work at all and ends with an error.
- Files are now on another page and not in the library: SD `.hbp`
  files do not appear where expected.
- Loading is super slow.
- Cannot add several files to be played as a playlist.

## Next step

Trace the panel path end-to-end: `animation_store_refresh()` (SD scan,
`read_meta`), UI library/playlist state in `esp32gui/ui/ui.cpp`,
`action_animation_add/remove/load()` and the show player
(`show_player_start`). Confirm on hardware/serial log: is loading refused,
does the SD scan find files, and does playlist state survive a refresh?

## Trace (24 Dec session)

- Library: `animation_store` scans `/sdcard/animations` for `*.hbp`, skips
  hidden/AppleDouble entries, validates the HBP3 header ("HBP" + 0x03) and
  reads duration; HBP2 files are listed but invalid by design after the HBP3
  switch. The library lives on the ANIMATIONS screen; the SHOW screen carries
  the playlist - the "files on another page" report matches that split, not a
  scan failure.
- Playlist: the queue is a module (`esp32gui/src/playlist.cpp`, PL1-PL6 host
  tests); add/remove/cycle are wired (`action_animation_add/remove`,
  `in_playlist` flags feed the UI), so "cannot add several files" is fixed by
  the todo/20 Phase D rework.
- Loading: `load_file` reads the whole take into PSRAM once and validates
  grid + span before playback; the 2.2 s blind wait and per-position MOVE_TO
  are gone (Phase D). "Super slow" has no remaining code path I can identify
  without the panel; the boundary settle at playlist changes is the recorded
  Phase D deviation.
- Playback error: the current failure surfaces are the explicit `set_error`
  strings ("window plan failed", "CAN TX queue stalled", "node fault during
  show") plus load_file's messages; the 22 Dec error predates the Phase C/D
  rework. Reproduce on the panel with the serial log and read which error
  fires before changing code.
