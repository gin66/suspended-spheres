# The bench console splits on the API

`bench_core` already parses lines and is host-tested. `bench_console.cpp`
reads USB bytes and then starts homes, moves, and register writes.

- [ ] Byte read and byte write stay in `hw_untested`. That file calls
      `bench_core` for the parse and calls `iterate` or the lib command
      functions for the effect.
- [ ] A parsed `home` line reaches `homing::start` with the axis mask from
      the parser. Assert that on the host with the stub. No serial.
- [ ] Arming (`logs_enabled`) stays a flag the console owns below the API,
      because it is the USB session. Policy functions do not read `Serial`.

Done when the command effects are host tests and `bench_console.cpp` has
no phase or speed decision.
