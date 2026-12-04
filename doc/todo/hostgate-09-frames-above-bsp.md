# Frame handling lives above the BSP

`handle_frame`, `handle_home`, `handle_jog`, and `handle_move_to` are in
`main.cpp`. `fly_loop::frame_effects` returns a list the firmware then
applies by calling `homing::start` and the steppers. The apply step is
untested.

- [ ] Move the apply step into the same `iterate` as `hostgate-07`. A
      decoded HOME frame starts homing with the plan's config. A STOP
      cancels span and homing and stops axes. MOTOR_DISABLE disables.
      ENTER_BOOTLOADER sets the pending flag and does not home.
- [ ] Jog and move-to use the axis facts the caller passed in. `iterate`
      does not call `stepper_position` itself to invent them.
- [ ] Host test: one HOME frame in, one `homing::start` recorded on the
      stub, mask and speed taken from the plan. A second HOME while
      `homing::busy` does not start another axis.

Done when `main.cpp` does not mention `homing::` or `span_measure::`.
