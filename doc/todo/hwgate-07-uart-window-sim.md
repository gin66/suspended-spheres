# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Make the UART sim distinguish the reply-start windows

Gap: `doc/rp2040_audit.md` §4.6. `tmc_wire::read_reply` uses a 64-bit-time
window for both bytes (`lib/tmc_wire/src/tmc_wire.cpp:160-162`), while the
comment above it describes a two-bit window for a later byte.
`tests/uart_sim.cpp` starts the reply on a clean falling edge, so TW1–TW7
decode under either window, and `sim_wait_start` in `tests/test_uart_sim.cpp`
is a private copy of the reader.

- [ ] Start the simulated reply at offsets that separate the windows: at the
      edge, about 3 bits late, 63 bits late, 65 bits late, and on a slow or
      aborted reply.
- [ ] Assert the measured 64-bit contract (the recorded 0.95-baud replay) and
      make the production `tmc_wire::wait_start` the unit under test, not the
      copy in the sim.
- [ ] Correct the comment to describe the window the code uses. Do not narrow
      the window without a bench capture.

Done when a change to a two-bit window fails `./tests/run.sh`.
