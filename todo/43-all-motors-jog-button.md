# 40 — All-motors UP/DOWN button (beside the single-motor jog)

Status: open. Reported 28 Dec.  Operator: "In e.g. animations should have a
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
3. Safety: refuse all-motors motion while any axis is homing, in fault, or
   `wait driver`; no motion when any motor has no stored range
   (FR-MOT-017/FR-MOT-018). All-motors is not the single-motor exception.
   With a range, the fly keeps each motor inside its stroke. STOP must
   remain available for the all-motors action at all times.
4. Tests: a host test that the all-motors action reaches every axis of the
   selected board and that release stops all of them; a node-side/panel
   test that the all-motors jog is refused when a stored span is missing.

## Acceptance

- On the ANIMATIONS screen, holding ALL UP moves every motor of the
  selected board up together; releasing stops all of them; same for ALL
  DOWN.
- The single-motor UP/DOWN keeps working unchanged.
- `./tests/run.sh` and the `esp32gui/host` screen harness pass.

## References

- `esp32gui/ui/ui.cpp:547-580` (jog handlers), `2157-2230` (MOTOR screen),
  `1460/1640-1730` (ANIMATIONS screen).
- `esp32gui/src/main.cpp:157-226` (`action_motor`).
- `doc/esp32gui_ui_design.md`, `doc/system_requirements.md` FR-MOT-017/018.