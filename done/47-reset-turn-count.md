# 47 — Button to clear one motor's stored turn count

Status: resolved (30 Dec 2026) — HW-confirmed on v0.1.113. CLEAR on AX0
retired the stored count (panel store + node RAM span); the node then
held the axis at no range until a new double home (sine refuses). See
the close-out below. (Host-verified 29 Dec: PARAM/SPAN_CLEAR,
`pc_axis_range_0p1mm`, CLEAR button; suite 677 green, screen audit
clean.)

## Use case

Thread exchange (`NFR-MAINT-002`, requirements v5.8). The thread on one
motor is replaced. The panel's stored turn count, and the stroke derived
from it, were measured on the thread that came off.

A longer replacement sits past that count. A home or a double home still
capped by it stops at the cap, faults before the endstop, and the new
length is never stored. A shorter replacement leaves a stroke longer than
the new thread, so show motion is commanded through the new turnaround.

The operator clears that motor's count, then runs a double home on the new
thread. Until that measurement, the motor has no range (`FR-MOT-017`).

## Work

1. Panel: a button on the selected motor clears that board/axis turn count
   in the span store and persists the clear. It clears that axis only.
   The global span length and the other axes stay.
   Implemented 29 Dec as a CLEAR button in the JOG/HOME panel, which became
   two rows of three: CLEAR / HOME / HOME x2 above UP / DOWN / STOP.  The
   button acts on the selected axis; the jog buttons are labelled UP/DOWN
   (the weight direction), not FWD/BACK.
2. The clear has to arrive at the node. The node keeps its own turn count
   in RAM and uses it as the serial-home search cap. A panel-only delete
   leaves that cap in place until the node reboots.
3. After the clear this axis has no range. Geometry for this axis is no
   range. The push that substitutes the global span when the usable length
   is zero (`commission_send_geometry`) would turn the clear into a 2000 mm
   stroke. That is the stroke a shorter thread must not keep.
4. This task clears the old count. It does not choose a new search cap for
   a motor that has none.

## Acceptance

- A motor with a stored count: the button removes it, a reboot of the panel
  still shows it gone, and the other axes on that board still have theirs.
- The node no longer caps a home at the retired count, and show motion that
  would move this motor is refused until a new double home.
- The geometry pushed for this axis is no range, including the case where
  the usable length is zero.
- Host repro fails on a tree that deletes the panel number and then pushes
  the global span as this axis's stroke.

## References

- `doc/system_requirements.md` `NFR-MAINT-002`, `FR-MOT-017`, `FR-MOT-018`,
  `T-MAINT-001`.

## Close-out (30 Dec 2026)

- HW on v0.1.113 (fly build 1798627866 dirty 0): MOTOR screen — the
  button sits beside HOME (action 6) — select AX0 (which held the
  in-session 25.28-turn range), press CLEAR. Panel log: `SPAN_CLEAR
  board 0 axis 0` then `axis 0 turn count cleared (board 0)` — the
  stored count is gone from the panel store and the retire frame reached
  the node.
- Node side: fly console `cosine 0 5 3000 123 1` -> `sine: no stored
  range; run HOME x2 first / cosine: rejected`. AX0 held 26 turns in RAM
  before the clear, so the refusal proves the RAM span retired: the node
  no longer caps a home at the retired count and the axis has no range
  until a new double home (FR-MOT-017, NFR-MAINT-002).
- Reboot persistence: `span_store_set` commits the `n` key to NVS
  immediately — the clear survives a panel reboot (the same mechanism
  that carried the old 24.80 value across reboots before it was
  replaced). Per-axis isolation: the setter zeroes only the selected
  axis; the other axes keep theirs.
- The homing position (zero) is kept — the clear retires the turn count,
  not the zero; the DISENGAGE request (todo/54) goes further. Operator:
  "CLEAR: stroke is deleted, homing position is kept" / "homing
  positino kept makes sense !".
- Acceptance met: the button removes the count (and it stays removed);
  the node no longer caps at the retired count and show motion is
  refused until a new double home; the pushed geometry is no range
  (todo/49 close-out); the host repro is red against the tree before the
  fix (29 Dec).
