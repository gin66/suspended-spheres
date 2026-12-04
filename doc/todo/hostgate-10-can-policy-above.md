# CAN identity is policy; the controller is the driver

`rp2040/src/hw_untested/can_node.cpp` mixes the controller with the board
id, the position map, geometry, and re-identify. The map and the id decide
which frames move a motor. That decision is above the BSP.

- [ ] Move `assigned_board_id`, `owns_motion_field`, `motor_for_field`,
      `position_for_axis`, `geometry`, and `take_reidentify_request` into
      `lib/`. State is explicit.
- [ ] Below the API, the driver begins the controller, polls one frame
      out, and sends one frame. No id check in that file.
- [ ] Host tests already in `tests/test_can_core.cpp` and
      `tests/test_identifiers.cpp` call the moved functions. Point them
      at the new names. Do not copy the tests.

Done when a frame for a field the board does not own produces no
`stepper_start`, asserted on `iterate`, and the driver file has no
`board_id` variable.
