# Stepper ops are one driver call each

`fly_bsp_hw.cpp` `op_stepper_abort` calls `stepper_core::stop_generator`,
which calls `forceStop` and `resumeCommands`. `op_stepper_set_position`
calls `rebase_position`. The policy of which call follows which is hidden
in the driver, and `SC7` tested a double of it.

The PC build of FastAccelStepper does not execute this. Its
`extras/tests/pc_based/StepperISR_test.cpp` defines
`StepperQueue::forceStop()` as an empty body, and
`FastAccelStepper::forceStop()` does not call the queue `forceStop`.
The Pico queue stop is `pd_pico/pico_queue.cpp`, which needs the Pico
SDK. Do not add that PC target. Do not cite the header's 20 ms line.

- [ ] Split the ops into single calls: stop-now, resume-commands,
      set-position, start, stop-decel, position, stopped. Each firmware
      function is one FastAccelStepper call. No `if` that picks a
      different call.
- [ ] `homing::poll` is the only place that orders stop-now, then
      set-position 0, then resume-commands, then the backoff start.
      `hostgate-06` asserts that order.
- [ ] Delete `ContractDouble` once `hostgate-06` is in the suite.

Done when `fly_bsp_hw.cpp` has no comment and no branch about
`forceStopAndNewPosition`, and the accept order is asserted on
`homing::poll`.
