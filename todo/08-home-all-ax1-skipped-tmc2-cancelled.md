# HOME ALL from ESP32: AX0 homes, tmc 2 cancelled immediately

Status: open (analysis 24 Dec; HW repro pending)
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

## Analysis (24 Dec session)

- The node no longer homes a mask at all: HOME ALL is panel-orchestrated per
  axis (`esp32gui/src/commission.cpp` "Panel-orchestrated HOME ALL": one
  single-axis HOME per online board per axis, wait for idle+homed or fault,
  then the next axis). The observed "startNext skipped 0 -> 2" cannot occur
  in the current design; the fly-side queue now holds at most one axis and
  logs every skip ("skipped (driver not ready)" / "(stepper running)") and
  every cancel with the axis number.
- The plausible source of the observed immediate "cancelled" on tmc2 is the
  panel's own failure handling: `commission_home_all_poll` sends
  `send_stop_board()` when a board is judged offline/faulted/deadlined, which
  lands as `homing::cancel` mid-move. A duplicate HOME ALL is guarded
  (`commission_home_all_start` refuses while active); `homing::start` refuses
  a second queue while busy and now names the gate.
- Remaining: reproduce HOME ALL on the panel/bench and read the per-axis log
  lines to confirm the queue and the cancel source on current firmware.
