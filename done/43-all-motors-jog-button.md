# 40 — All-motors UP/DOWN button (beside the single-motor jog)

Status: resolved 2027-01-01 — HW-verified: ALL UP / ALL DOWN moves every
motor of the selected board together and STOP works (operator check 1 Jan).
The POSE amendment ran on the HW as well; its open issues (slow invisible
start, ALL ZERO at −10, MID/END not at one height, peak points up) are
tracked in todo/87 and the POSE acceptance below stays there.  Operator: "In e.g. animations should have a
button to UP/DOWN _all_ motors at the same time. Similar to the single
motor UP/DOWN."

## Current state

- MOTOR screen (`esp32gui/ui/ui.cpp:2157`, panel at 2209-2226): one
  press-and-hold pair UP (`lang.fwd`) / DOWN (`lang.back`) plus HOME,
  HOME x2, STOP for the **selected axis** (`s_selected_axis`).  The
  handlers `on_jog` (ui.cpp:559) and `on_motor` (ui.cpp:547) call
  `s_actions.motor_action(dir, s_jog_axis)`.
- `action_motor` (`esp32gui/src/main.cpp:157`) resolves the action to
  `commission_test_motor(uuid, axis, …)` for **one** board and **one**
  axis; there is no all-motors variant.
- ANIMATIONS screen (`build_animations`, `esp32gui/ui/ui.cpp:1460`,
  build ~1640-1730) has only the transport controls — no jog at all.

## Work

1. Add a jog action for **all motors of the selected board** (every axis
   that is used/online), and a matching UI control:
   - new `motor_action` codes (e.g. `10` UP all, `11` DOWN all) or a
     separate `jog_all(dir)` action, dispatched the same way as the
     single-axis jog;
   - press-and-hold semantics identical to the single axis: press starts
     the long finite move, release/press-lost sends STOP (ui.cpp:573);
   - per-axis direction (`up_sign`) and per-axis span limits are respected,
     so "up" on one axis is not "down" on another.
2. Placement: an **ALL UP / ALL DOWN** pair next to the existing UP/DOWN on
   the MOTOR screen, and on the ANIMATIONS screen the same pair (plus
   STOP) so a pattern can be nudged while it is loaded without leaving the
   screen.  Keep the layout inside the existing panels; the host harness
   layout audit must stay clean.
3. Precaution: refuse all-motors motion while any axis is homing, in fault, or
   `wait driver`; no motion when any motor has no stored range
   (FR-MOT-017/FR-MOT-018). All-motors is not the single-motor exception.
   With a range, the fly keeps each motor inside its stroke. STOP must
   remain available for the all-motors action at all times.
4. Tests: a host test that the all-motors action reaches every axis of the
   selected board and that release stops all of them; a node-side/panel
   test that the all-motors jog is refused when a stored span is missing.

## Amendment (29 Dec) — pattern poses for all weights

Beyond the two jog buttons, add a **POSE** screen that drives **all** weights
into a predefined pattern within a bounded time (default 4 s) using the normal
animation path. No new motion path: the panel streams absolute target
positions and the fly's gap closing does the approach — each motor reduces the
difference between its position and the animation's with a time constant of
about 4 s (`doc/motion_streaming_whitepaper.md` §4.2). The pattern is reached
by the same tracker that plays a take; there is no "move all to X" primitive.

Patterns are selectable from a list. Each is a **static position field** over
the grid — a function of (col, row) and its parameters only, not of time:

| # | Name | Field |
|---|------|-------|
| 1 | ALL ZERO | every ball at pos 0 (homed zero) |
| 2 | ALL MID | every ball at ½ of its stored stroke |
| 3 | ALL END | every ball at the end of its stored stroke |
| 4 | TILTED PLANE | the corner at col 0 / row 0 at the end of stroke, the opposite corner (col 9, row 11 on a 10 × 12 grid) at pos 0, every other ball on the plane through those two corners, i.e. a flat surface that is not parallel to the ground |
| 5 | CENTRE PEAK | every ball at pos 0 except a circular peak around the grid centre, `A · exp(−r²/(2σ²))` downward with `A = 0.20 m` and `σ` in cells (default 2), `r` the distance from the centre |
| 6 | SINE XY | one period across the grid in x and one in y (see the open point below) |

Open point for #6: "period one in x and y" can be read as one 2D wave
(`A·sin(2π(x/X + y/Y))`, diagonal ridges) or as two orthogonal one-period
sines (`A·(sin(2πx/X) + sin(2πy/Y))`, egg-crate). Decide before implementing
and record the choice with the derivation in `doc/`; the default is the
diagonal wave.

Work:

1. Put the field in the shared core, not in the UI: a static-field layer in
   `lib/pattern_core` (`layer_offset` gains a time-independent op), so
   `pattern_check`, the panel, the webapp and the tests all evaluate one
   definition. The existing ops are all time-varying; a pose is a pose layer
   with no period.
2. Panel: POSE screen with the pattern list, a RUN control, the transition
   time, and STOP always available. Selecting a pattern bakes it through the
   production planner and streams it like any other take.
3. Geometry: a pose is expressed in millimetres of the **stored stroke**, so
   "end of stroke" and "mid" are per-motor, and a pose that exceeds a stroke is
   scaled down exactly as a take is (FR-MOT-017/018). Same refusal rules as
   all-motors: no motion when any motor has no range, none while an axis is
   homing, in fault or `wait driver`.
4. Host tests — every pattern is a transition test for all motors:
   - field values for a 10 × 12 grid against hand-checked numbers, in
     millimetres (millimetre precision is enough for the visual effect);
   - the plane case: all 120 values satisfy the plane equation defined by the
     two corners, and the two corners are exactly at the two ends;
   - the peak and sine cases: peak depth and location, zero outside the
     centre group, one period per axis;
   - `pattern_check` reports no violation for a baked pose.
5. E2E on virtual CAN with **30 simulated Fly boards** (120 motors): extend
   the `tests/test_virtual_can.cpp` / `test_e2e_stroke.cpp` harness from one
   node to a fleet on the same queue. Run each pattern end to end through the
   production planner and the production node loop, and require that every
   motor reaches its commanded position within the transition time plus the
   gap-closing bound, with no playback fault and nothing outside the stroke.
6. The simulated boards must emit **real-life data**, not just asserted
   numbers, so a person can watch the result: the sim publishes each ball's
   *actual reported* position (the node's state, not the commanded target),
   together with node facts (homed, range, fault), on a channel the webapp
   consumes — a local WebSocket from a host tool, or a JSON-lines file the
   viewer watches, as the existing live-reload path already does. The webapp
   gains a "simulated installation" mode that renders the fleet from that
   stream instead of from a file, so the tilted plane and the centre peak can
   be judged by eye before any board is moved.

## Acceptance

- On the ANIMATIONS screen, holding ALL UP moves every motor of the
  selected board up together; releasing stops all of them; same for ALL
  DOWN.
- The single-motor UP/DOWN keeps working unchanged.
- The POSE screen lists the patterns above; selecting one moves all weights
  into it within the configured transition time; STOP works at any time.
- Every pattern has a host test of its position field, and the 30-board
  virtual-CAN e2e runs all of them over 120 motors without a fault.
- The webapp renders the simulated fleet's actual positions, so a pattern can
  be verified visually without hardware.
- `./tests/run.sh` and the `esp32gui/host` screen harness pass.

## References

- `esp32gui/ui/ui.cpp:547-580` (jog handlers), `2157-2230` (MOTOR screen),
  `1460/1640-1730` (ANIMATIONS screen).
- `esp32gui/src/main.cpp:157-226` (`action_motor`).
- `lib/pattern_core/src/bake.cpp` (`layer_offset`, `evaluate`).
- `tests/test_virtual_can.cpp`, `tests/test_e2e_stroke.cpp` (single-node
  virtual-CAN harness), `webapp/src/main.js` (viewer).
- `doc/motion_streaming_whitepaper.md` §4.2 (gap closing), §6.9 (pattern
  schema), `doc/esp32gui_ui_design.md`, `doc/system_requirements.md`
  FR-MOT-017/018.