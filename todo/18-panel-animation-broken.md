# Panel animation playback is completely broken

Status: open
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
