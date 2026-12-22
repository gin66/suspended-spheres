# HOME ALL from ESP32: AX0 homes, tmc 2 cancelled immediately

Status: open
Group: home-all (HOME ALL queue / cancel)

## Observed

Panel "Home all" run:

- `tmc0@0 pre_down … measure=1146 settle=1059` — AX0 runs.
- "accept t=3268 travel=5536 pos=-5536 ev/abort/diag 0", ok-sg, then
- `tmc2@2 pre_down steps=1273 …` followed instantly by "cancelled".
- AX1 never appears.

## Questions

Why did startNext skip from axis 0 to axis 2, not 1? What cancelled AX2
immediately after its pre_down start — a STOP/CANCEL frame from the panel,
a duplicate HOME ALL, or homing::cancel being invoked while pending_mask
still had axis 2 queued? Also confirm whether AX1 was rejected at start (not ready / running) and silently dropped from pending_mask.

## Next step

Trace the handleHome → homing::start path for a multi-axis mask:
pending_mask handling in startNext, whether beginAxis failure silently
drops an axis or should fault the whole queue.
