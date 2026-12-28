# HOME ALL from ESP32: AX0 homes, tmc 2 cancelled immediately

Status: resolved (analysis 24 Dec; panel HOME ALL repro 28 Dec on current
firmware)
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

## HW verification 2026-12-28 (panel HOME ALL, Fly v0.1.105 build 1798450108)

Panel "HOME ALL" (mode 0) with both serials captured
tools/home_all_capture.py -> doc/bench/todo08_home_all_panel_20261228.log:

- Panel-orchestrated sequence confirmed: "ALL start mode 0", then one
  single-axis HOME per axis (fly: "home: start (mask=0x01/0x02/0x04/0x08
  turns=N)" — never a multi-axis mask); the panel waits for each
  "ALL board 0 axis N done" before sending the next, then "ALL complete"
  (~77 s for four axes).
- Strict 0 -> 1 -> 2 -> 3 order, no skip, no cancel: zero
  "cancelled/skipped/rejected" lines in the whole capture. Every axis
  reached accept + ok (home_steps +1528/-1528/-1528/+1528, consistent with
  kAxisUpSign). The fly-side queue held one axis at a time, as designed.
- Stored-span axes used their span (axis 0: 25 turns, done span=2494;
  axis 2: 24 turns, done span=2344); axes 1/3 logged "no stored span,
  default search cap" and homed with turns=0.
- The original symptom (startNext 0 -> 2, tmc2 cancelled right after
  pre_down, AX1 never appearing) cannot occur in this design: cancels come
  only from the panel's failure handling (send_stop_board on
  offline/fault/deadline, commission.cpp) or an explicit stop — neither
  fired in a clean run. Exercising the cancel path would require inducing
  a genuine board failure; not done here.
- The panel build demonstrably carries the panel-orchestrated design
  (>= v0.1.100, 90cf09d); its exact version string was not queried (the
  panel console does not expose it).
- User on the bench: all four axes homed fine, status green. Host tests
  656/656 pass on this tree.
