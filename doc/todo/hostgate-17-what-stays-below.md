# What remains under the BSP

After hostgate-04 through hostgate-15, `rp2040/src/hw_untested/` is only
the driver. This list is the check, not a second design.

Stays below, because it touches the chip and has no decision:

- `bsp_rp2040.cpp` / `bsp_rp2040.h` — cycle waits and GPIO
- `fly_bsp_hw.cpp` — fills `Ops` with one call each (`hostgate-12`)
- `stepper_axes.cpp` — FastAccelStepper objects, pins, PIO start
- `katapult_enter.cpp` — the reset `request_bootloader_reset` performs
- the CAN controller begin/poll/send (`hostgate-10`)
- USB byte read/write for the console (`hostgate-15`)
- `status_led` GPIO
- `setup()` and `loop1()` in `main.cpp`
- `loop()`, reduced to `iterate` plus the delay (`hostgate-07`)

Does not stay, because it decides:

- `homing.cpp` phase, accept, backoff, span store
- `main.cpp` `handle_frame` and the effect switch
- `can_node` board id, position map, geometry
- `span_measure_bsp.cpp` numeric policy
- `op_stepper_abort`'s choice of FastAccelStepper call
- `fly_hw_diag_level` as a side channel

- [ ] After the moves, list the functions left in `hw_untested/` in this
      file, one per line, each a chip call. A function that branches on
      homing phase, frame type, or DIAG level is not done.

Done when every decision named above is a symbol in `motion_core_tests`
and is absent from `rp2040/src/hw_untested/`.
