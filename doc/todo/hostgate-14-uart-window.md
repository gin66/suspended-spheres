# The UART window test must be able to fail

`tmc_wire::read_reply` uses one 64-bit-time window for both bytes
(`lib/tmc_wire/src/tmc_wire.cpp`). The comment above it describes a
two-bit window. `tests/uart_sim.cpp` starts the reply on a clean edge, so
TW1–TW7 pass under either window. `sim_wait_start` in
`tests/test_uart_sim.cpp` is a private copy of the reader.

This is host-testable. The bit timing below the BSP stays in the driver.
The window length is the policy in `tmc_wire`.

- [ ] Start the simulated reply at the edge, about 3 bits late, 63 bits
      late, 65 bits late, and on a slow reply.
- [ ] The production `tmc_wire::wait_start` is the function under test.
      Delete the copy.
- [ ] Assert the 64-bit window. Do not narrow it in this change.
- [ ] Correct the comment so it describes the window the code uses.

Done when changing the window to two bits fails `./tests/run.sh`.
