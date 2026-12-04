# Move homing above the BSP

`rp2040/src/hw_untested/homing.cpp` is the homing policy: phase, accept,
backoff, span store, SG log, current restore. `tests/CMakeLists.txt` does
not compile it. The host tests call `homing_core::stepPhase` and
`evaluate`, which is why a green run survived the run-on.

- [ ] Move that policy into `lib/` (`homing_core` or a `lib/homing` that
      `homing_core` already feeds). State is a struct the loop owns. No
      file-scope static the host cannot reset.
- [ ] `homing::poll`, `start`, `cancel`, `abort`, `applyResult` take
      `const fly_bsp::Ops&`. They do not call `tmc2209::`, `stepper_axes::`,
      `millis`, or `Serial`.
- [ ] The firmware file that remains includes only the driver calls that
      fill `Ops`, or it disappears and `fly_bsp_hw.cpp` is the only filler.
- [ ] `tests/CMakeLists.txt` links the moved source into `motion_core_tests`.

Done when `homing::poll` is a symbol in `motion_core_tests` and
`rp2040/src/hw_untested/homing.cpp` no longer contains a phase decision.
