# 39 — AXIS HOME colours are not realtime: a serial double-home does not clear the failed flag

Status: done (host + HW verified 2027-01-01, v0.1.131).

Close-out:
- panel_core helpers pc_axis_failed_from_homed /
  pc_axis_failed_from_span / pc_home_tile_state; the failed bit clears
  from live node facts (homed_mask, SPAN_REPORT status), not from the
  HOME ALL session flag.  Tile colour derives from the shared state
  helper and updates on the same screen without revisit.
- HW: panel flashed v0.1.131 (commit 9a3ffef) and boot-verified; live
  red->green recheck on the real panel during the 2026-12-31 session
  showed the colour change without re-entering the screen.  The span
  failure seen during that recheck is todo/68, not this item.

Reported 28 Dec.  Operator: "AXIS HOME colours are not
updated, if the fly board has performed successfully a double home for an
axis. E.g. previous HOME x2 has failed for AX0 and colour is red. Good.
Then fly board was requested successfully to perform AX0 double home via
serial. And in AXIS HOME — even after leaving the screen and returning to
it — the colour stays red. So the state is not realtime!"

## Reproduction

1. Panel: HOME x2.  AX0 fails on board N → the AX0 square is red
   (`axis_failed` bit 0 set, `commission.cpp:1342/1403`).
2. Fly console (serial): home AX0 on board N — it succeeds, the node
   reports `homed_mask` bit 0 and the span report.
3. Panel AXIS HOME screen (leave and re-enter): AX0 is still red.

## Root cause

`axis_failed` is a **HOME ALL session** flag, not a node fact:

- it is cleared only at `commission_home_all_start()`
  (`esp32gui/src/commission.cpp:1294`) and on `home_all_stop`;
- it is never cleared when the axis is homed, never on a SPAN_REPORT
  (`handle_span_report`, `commission.cpp:423`) and never on a status/health
  frame that shows `homed_mask` set.

The tile colour tests `axis_failed` **before** `homed_mask`
(`esp32gui/ui/ui.cpp:4356-4366`), so a stale failed bit keeps the square
red forever even though the live `homed_mask` from the HEALTH frame says
homed.  Re-entering the screen cannot help: `build_snapshot` copies the
same stale `axis_failed` (`main.cpp:852`) and the hash at
`ui.cpp:4309-4322` is unchanged, so the tiles are not even rebuilt.

A homing path that the panel did not orchestrate (serial console, span
command from `main.cpp:209`, commission path) therefore leaves the AXIS
HOME grid showing a state that contradicts the node.

## Work

1. Clear the failed bit from node facts, not from a session flag: when a
   status or health frame reports `homed_mask` bit *a* set, clear
   `axis_failed` bit *a*; when a SPAN_REPORT with `status != 0` arrives,
   set it.  Derive the colour from the live node facts (`homed_mask`,
   `state`) and keep `axis_failed` only for the *current* HOME ALL attempt
   (offline/timeout/fault), cleared at session start as it is today.
2. The colour must be recomputed on every snapshot change: the tile hash
   already covers `homed_mask` and `axis_failed`, so fix 1 alone makes the
   grid live.  Verify that leaving and re-entering the screen shows the
   updated colour without a rebuild.
3. Serial console home / double home on a node must be visible on the
   panel: the SPAN_REPORT and the status frames are the carriers; make
   sure a console-triggered home updates both (and that a single-axis
   commission span request does the same).
4. Host tests: a node that fails an axis then homed successfully clears
   the failed flag and the tile turns green; a screen revisit with no
   re-enter shows the new colour (pattern: `esp32gui/host` screen render
   harness).

## Acceptance

- A successful AX0 double home performed from the Fly serial console turns
  the AX0 square green on the panel immediately, with and without leaving
  and re-entering AXIS HOME.
- A failed double home still shows red until the axis is homed or the next
  HOME ALL start.
- `./tests/run.sh` and the `esp32gui/host` harness pass.

## References

- `esp32gui/src/commission.cpp:1290-1420` (HOME ALL session state),
  `esp32gui/src/commission.cpp:423` (SPAN_REPORT),
  `esp32gui/ui/ui.cpp:4305-4370` (tile colours),
  `doc/esp32gui_ui_design.md`.