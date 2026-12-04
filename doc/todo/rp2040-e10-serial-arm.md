# One Fly image, bench code armed over USB

Contract: `doc/motion_streaming_whitepaper.md` §5.6.1.
Why: `doc/rp2040_audit.md` §6.

Scope is the Fly. The panel gate is unchanged.

Today `SS_RELEASE` deletes the console. `bench_console.cpp` is wrapped in
`#if !defined(SS_RELEASE)`, the header supplies empty stubs, and `main.cpp` /
`playback_bsp.cpp` stub the sine stimulus the same way. `logs_enabled()` is
`!s_quiet`, and `begin()` sets `s_quiet = false`, so a local image prints
immediately. Boot lines, the TMC retry lines, `homing.cpp`,
`span_measure_bsp.cpp`, `sine_bsp.cpp`, and `tmc_log_line` call `Serial`
directly. `rp2040/src/hw_untested/release_gate.h` errors if `SS_RELEASE` and
`SS_BENCH_CONSOLE` are both set. `rp2040/stamp_flags.py` injects `SS_RELEASE`.

Arming rule, implemented in `lib/bench_core` beside `LineReader`: a completed
line (`feed` returns true, which already rejects an empty line and an
over-long line) arms the console. A whitespace-only line stays disarmed.
The first real line arms and is then parsed and executed, so `help` as the
first command both enables and answers. Arming lasts until reboot.
`quiet on|off` still only suppresses periodic logs after arming. It does not
disarm commands.

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] Host tests next to `BC16`: no line leaves the console disarmed; `"\n"` and a whitespace-only line stay disarmed; `"help\n"` arms and is executed; the next line executes; `quiet` does not clear armed; an over-long discarded line does not arm.
- [ ] `logs_enabled()` is armed and not quiet. `begin()` does not print `bench console: type help`. `poll()` still drains at most 64 bytes while disarmed, and it sets armed before execute so the command's own reply is visible.
- [ ] Delete the `#if SS_RELEASE` stubs in `bench_console.cpp`, `bench_console.h`, `main.cpp`, and `playback_bsp.cpp`. One loop, sine included. `fly_loop` stop-sine from `rp2040-e03-frame-fanout.md` is applied on every image. `SS_RELEASE` remains a version stamp in `stamp_flags.py`. It stops selecting a different program.
- [ ] Remove the Fly `#error` in `rp2040/src/hw_untested/release_gate.h`. Leave `esp32gui/include/release_gate.h` and `R7-S5` alone.
- [ ] Route every Fly `Serial.print` through one function that checks `logs_enabled()`. Call sites: `setup()` (`Fly boot: …`), the TMC retry and "driver power ready" lines, the reinit line, `tmc_log_line`, `homing.cpp`, `span_measure_bsp.cpp`, `sine_bsp.cpp`. A missed call site prints on a disarmed field node.
- [ ] Axes stay disabled until `enable`. Arming does not enable them. `blocked_by_homing` and `allowed_during_sine` stay in force.
- [ ] Update the `SS_RELEASE` sentence in `AGENTS.md`, and the Fly sentences in `doc/firmware_release_whitepaper.md` and `doc/motion_streaming_whitepaper.md`, so they describe a silent console inside the field image. `tests/test_workflow.cpp` may keep asserting that the workflow passes `SS_RELEASE`.
