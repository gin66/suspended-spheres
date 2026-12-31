# 54 — ALIGN MOTORS needs a DISENGAGE button

Status: host-verified 2026-12-30 — implemented: the DISENGAGE button
(action 7) de-energises the selected axis alone (MC_CMD_MOTOR_DISABLE with a
single-axis mask — the fly's DisableAxes effect already honoured it, FT3 now
pins that) and retires the stored zero behind it (span store 0 + SPAN_CLEAR
+ no-range geometry, exactly the CLEAR chain), so the axis has no range
until a new HOME / HOME x2 (FR-MOT-017). The axis row shows OFF (red) while
disengaged; a re-energising command (HOME, HOME x2, jog, move-to, board
PWR ON) clears the record. Host tests (PS5 wiring, FT3 single-axis, lang
key), PNG harness + layout audit clean in both languages, ./tests/run.sh
green, esp32can_bench build clean. HW-verified 2026-12-31 on the bench
(v0.1.121); the placement tweak — DISENGAGE as a full-height third column
beside the 3x2 jog grid — is v0.1.122, operator-confirmed. Closed.

Group: esp32gui-ui (ALIGN MOTORS / commissioning screen)

## Requirement

- The ALIGN MOTORS screen (MOTOR screen, `build_motor`,
  `esp32gui/ui/ui.cpp:2159`) lets the operator jog one axis (UP/DOWN),
  HOME, HOME x2, STOP and CLEAR the stored turn count — but there is no
  way to de-energise the selected axis, so the drum/sphere cannot be
  turned by hand while aligning the grid.
- Add a **DISENGAGE** button that de-energises the motors of the selected
  board/axis (TMC2209 hold current off), so the operator can move the
  spheres manually.
- **DISENGAGE must clear the HOME position**: after turning the motor by
  hand the stored turn count/zero no longer matches the physical position.
  The axis must therefore end up with no stored range until a new
  HOME / HOME x2 (FR-MOT-017: with no range, multi-motor motion is
  refused).

## Current state

- Jog panel (`esp32gui/ui/ui.cpp:2209-2237`, 344×128, two rows of three
  100×46 buttons): CLEAR (action 6), HOME (0), HOME x2 (4), UP/DOWN
  (press-and-hold, actions 1/2), STOP (3). Buttons dispatch through
  `s_actions.motor_action(action, s_selected_axis)`.
- `action_motor` (`esp32gui/src/main.cpp:157`) switches on the action
  code; codes 6 and above are free.
- Stored turn count is cleared by case 6 (`esp32gui/src/main.cpp:229-241`):
  `span_store_set(board_id, axis, 0)`, `commission_clear_span`,
  `commission_send_geometry` — the node then holds no range until a new
  double home. This is exactly the HOME-position clear DISENGAGE needs;
  it must be part of the disengage path, not a separate operator step.
- Motor de-energise exists today only at board/field granularity:
  `commission_motor_power(enable, board_id)`
  (`esp32gui/src/commission.cpp:1227`) sends `MC_CMD_MOTOR_DISABLE` (7,
  `lib/motion_core/include/motion_core.h:268`, axis_mask field 0…29 or
  31 = all) with `MC_AXIS_MASK_ALL`, driven by the PWR ON/PWR OFF buttons
  on the board overview (`esp32gui/ui/ui.cpp:2690`). There is no
  per-axis disable yet.

## Work

1. **Per-axis disable (production code).** New commission helper that
   sends `MC_CMD_MOTOR_DISABLE` with a single-axis `axis_mask` for the
   selected board. Verify the fly's command handler honours a
   single-axis mask; if it does not, fix it in the shared core with a
   host repro that fails against the previous code.
2. **New action code in `action_motor`** (e.g. 7): stop any motion on the
   axis, send the per-axis disable, then clear the axis's stored HOME
   position exactly as CLEAR (case 6) does — `span_store_set` 0,
   `commission_clear_span`, `commission_send_geometry` — so the axis has
   no range until a new HOME / HOME x2.
3. **UI.** DISENGAGE button on the ALIGN MOTORS jog panel. The panel
   currently holds exactly two rows of three buttons; extend it (third
   row or resize) so the host harness layout audit stays clean. New
   language string in `lib/lang_core` for every locale.
4. **Precaution/UX.** Refuse or STOP first while the axis is homing; after
   disengage the axis has no range, so animations and all-motor moves are
   refused until a double home (FR-MOT-017). Re-energising stays with PWR
   ON (board level) or the next HOME command. Show the disengaged state
   on the axis row/tile so the operator can see it.
5. **Tests first.** Host test covering "disengage clears the stored turn
   count and pushes no-range geometry" against the production dispatch
   path; rebuild the host PNG screens and check the layout audit before
   treating the change as done. No flashing without an explicit request.