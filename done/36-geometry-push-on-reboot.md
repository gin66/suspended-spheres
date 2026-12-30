# 36 — Panel keeps the stateless fly updated

Status: resolved — panel now pushes `commission_send_geometry` on
ASSIGN/reconnect, pre-play posmap sync and posmap sync; node power-on
`l_axis` is 0 (no range) until that frame arrives. Host tests M8/CC15;
HW-verified on v0.1.117 after a Fly re-flash (play used stored L_min=500
scaled, then 1:1 after `press span 2000`; no nominal-stroke motion).

## Problem

The Fly carries no persistent memory by design; the panel is the only
persistent store (span NVS via `span_store`, config v2).  But the panel
pushes geometry/posmap to the node only on **assign** and **span-change**
events (`commission_send_geometry` callers: `main.cpp` assign path, span
bench command, post-span-measurement).  A node that reboots or is re-flashed
starts on `can_core` defaults — nominal 2000 mm stroke — until something
happens to re-trigger a push.  That stale-copy window is exactly what let
incident #2 (todo/18) run the axes past the real endstop: the stored spans
were never lost, they were never carried to the enforcing layer.

## Work

1. Panel: send `commission_send_geometry_all()` (or per-board, from the
   commission state) whenever the Fly is recognized by a CAN message —
   not only on assign/span-change.  The trigger is the Fly being recognized
   by a CAN message (presence/heartbeat), not a periodic timer: on each
   Fly-present/recognition, the panel re-sends the stored geometry/posmap
   before any playback frame.  The node must never play on defaults while a
   stored truth exists (`FR-MOT-018`).
2. The fly-present message must carry the measured/stored range (span /
   endstop-referenced range per axis) so the panel can verify the node is
   carrying the stored truth, not the nominal 2000 mm.
3. Node: treat the range as unknown until a geometry frame has arrived after
   boot; refuse playback instead of playing on the 2000 mm authoring scale.
   The panel refuse when any motor has no range, and scale-down of a
   too-large take, are todo/40 and todo/41.
4. Host tests: a panel-side test for the push-on-fly-present triggers,
   and a node-side test that playback is refused before the first geometry
   frame after a reset (pattern: `tests/test_show_endstop.cpp` SE1).

## Acceptance

- After a Fly reboot with the panel already commissioned, `press play`
  either plays with the stored spans (geometry re-sent on fly-present) or
  is refused with a clear message — never plays on the nominal 2000 mm.
- HW: re-flash the Fly mid-session, immediately `press play`: no nominal
  stroke motion, no endstop contact.

## References

- `doc/system_requirements.md` FR-MOT-017/FR-MOT-018, T-MOTION-001.
- `doc/RISK.md` #22; `todo/18-panel-animation-broken.md` lessons section.
