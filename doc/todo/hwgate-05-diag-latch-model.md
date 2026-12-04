# WITHDRAWN

Do not execute this file. The work order is `doc/todo/hostgate-00-rules.md`
and the `hostgate-*.md` files. This item either asks for a new bench capture
or treats a stub as the stop that failed.

# Model the RP2040 DIAG latch on the host

Gap: `doc/host_testing_lessons.md` §2.3. `tests/fly_bsp_stub.cpp` drives
`Axis::latch` as a boolean the test sets and clears. OVR1, OVR3 and OVR8
therefore cannot see the IO-bank rising-edge latch, the sticky bit, the
read-and-ack order, or a sustained level after the window-open clear.

- [ ] In the stub, model the hardware boundary that `bsp_rp2040.cpp` provides:
      level input, rising-edge capture, sticky bit, `diag_take` acknowledgement,
      and the one-shot clear.
- [ ] Rewrite OVR1, OVR3 and OVR8 to drive that model instead of planting
      `latch = true`; include a level held across the clear and a level that
      re-rises after it.
- [ ] Show each rewritten test failing when the production window clear in
      `homing.cpp` or the ack order is removed.
- [ ] Keep the model at the register boundary; do not move application policy
      into the stub.

Done when no DIAG test's oracle is a boolean it owns, and the production
arm/poll/take path is exercised against the modelled edge.
