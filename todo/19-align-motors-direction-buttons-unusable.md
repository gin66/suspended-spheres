# Direction buttons in ALIGN MOTORS are not usable

Status: open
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
