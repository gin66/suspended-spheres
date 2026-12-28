# Direction buttons in ALIGN MOTORS are not usable

Status: resolved (code + host audit 24 Dec; real-panel HW verification 28 Dec
via todo/17 — all four axes × both directions jog)
Group: panel-ui (esp32gui UI)

## Observed / reported by user

The direction buttons on the ALIGN MOTORS screen are not usable.

## Next step

1. Build and render the esp32gui host PNGs
   (`cmake -S esp32gui/host ...; ./esp32gui_host png`) and inspect the
   ALIGN MOTORS screen yourself before changing anything.
2. Identify why the buttons do not respond: missing/wrong event
   callbacks, disabled state, wrong axis mapping, or the action handler.
3. Fix and re-render; verify with host tests / `press <name>` on hardware
   if available.

## Resolution (24 Dec session)

- Cause: layout, not wiring. The axis/jog panels were 132 tall at y=80 (bottom
  212 content px) while the assign panel started at y=200 and the DIR buttons
  sat at y=94 inside the axis panel: the assign panel (created later, so on
  top) covered the DIR row and ate the taps. Callbacks were always wired
  (`on_axis_dir` -> `motor_action` 5/6 -> config store up_sign).
- Fix: axis/jog panels 128 tall, DIR row at y=90, assign panel at y=216 with
  height 236 and the ASSIGN/UNASSIGN buttons pulled up to 134/178.
- Verification: `esp32gui_host` PNG audit is now `layout audit: clean` (the
  motor-screen violation that todo/20 Phase F3 tolerated is gone); the DIR
  buttons render fully under each axis card.
- HW verification (28 Dec, via todo/17): the user tapped FWD/BACK on all four
  axes × both directions on the real panel; every combination jogs. The layout
  fix is confirmed end-to-end on hardware, closing the loop todo/17 tracked.
