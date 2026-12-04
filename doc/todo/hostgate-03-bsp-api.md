# The BSP API holds no variables

`lib/fly_bsp/include/fly_bsp.h` is already function pointers plus `ctx`.
Keep it that way. The violations are beside the struct.

- [ ] `fly_hw_diag_level` in `rp2040/src/hw_untested/fly_bsp_hw.cpp` is a side
      channel. Add `bool (*diag_level)(void* ctx, uint8_t axis)` to `Ops`.
      Delete `fly_hw_diag_level`. Policy reads the level only through `Ops`.
- [ ] `op_stepper_abort` chooses `forceStop` plus `resumeCommands`, and
      `op_stepper_set_position` chooses `setCurrentPosition`, with comments
      that `forceStopAndNewPosition` drops the backoff. That choice is
      policy. Remove it from the driver file in `hostgate-12`.
- [ ] No new field on `Ops` that stores a latch, a position, a mask, or a
      counter. `ctx` points at driver-private data. The host stub's private
      data is not part of the header.
- [ ] A test that needs a pin level, an edge, or a queue entry sets it
      through the stub's driver-private model and reads it back through
      `Ops`. It does not assign a field of `Ops`.

Done when `fly_bsp.h` has no data member except `ctx` and function
pointers, and no firmware header reachable from `lib/` declares a homing
or loop variable.
