# The main loop lives above the BSP

`fly_loop::poll` returns an effect list. `rp2040/src/hw_untested/main.cpp`
`loop()` is the program: it gathers facts, applies the effects, retries
TMC bring-up, and paces the delay. The host binary does not compile
`main.cpp`.

- [ ] Move `loop()` into `lib/` as one function, `iterate`, that takes
      `const fly_bsp::Ops&`, the CAN frames already pulled, and explicit
      state. It calls `homing::poll`, span, playback, and the TMC poll
      through `Ops` or through the lib modules that themselves take `Ops`.
- [ ] `main.cpp` `loop()` calls `iterate` and then `delay` or
      `delayMicroseconds` from the pace `iterate` returns. No other
      decision.
- [ ] `setup()` stays in `main.cpp`. Pin, clock, and driver init stay
      below the API.
- [ ] `loop1()` stays. It is the other core's idle.
- [ ] Link `iterate` into `motion_core_tests`.

Done when the only calls in `loop()` are `iterate` and the delay, and a
host test runs one iteration without Arduino.
