## Summary

The new policy units do the arithmetic the spec asks for: `evaluate` is 8 parameters, the SG ring and deadband match tests 1–13 (including test 11’s three direct decisions and the 3-attempt dropped write), the stub is a register file with no pin level and no `tmc_uart_bits`, and `guard_on_diag` / `bootloader_step` / `write_gconf` are pure and covered. The firmware that actually moves a motor does not meet the same contract. The homing phase machine is still in `hw_untested`, a successful `SGTHRS` write still accepts a DIAG edge that was latched under the old threshold, the current/chopper formulas the chip is programmed with are ungated copies, and `tests/fly_coverage.sh` will not fail the build when the spec’s gated files are short of 100%.

## Issues

### Issue 1 -- Severity: bug
- File: rp2040/src/hw_untested/homing.cpp:28
- Description: The homing phase machine that `doc/todo.md` §1 requires in `lib/homing_core` is still the live sequencer, so the coverage gate cannot see decisions that start motion, change current, or decide when DIAG may accept. `Phase` and `poll` (line 652, switch at line 669) still own PreDown, Search, RaiseWait, StopWait, Backoff, FaultWait, and CancelWait. `startSearch` (line 241) still derives the travel cap and timeout from span turns. `params` (line 416) still computes `accel_blank_ms`, `settle_steps`, and `decel_zone_steps`, which are the only inputs `evaluate` uses to ignore or accept a DIAG edge. RaiseWait (line 680) still adds `step_ma`, rewrites current, resets the ring, and starts another finite move. `doc/host_test_coverage.md` line 41 says those decisions already live in `homing_core`. They do not. `evaluate`, the ring, and the deadband did move; the phase around them did not. The 30–40 mm calibration window and `digitalRead` of DIAG are gone.
- Suggestion: Move the phase, the blanking-interval calculation, the span travel cap, and the current-raise restart into `homing_core` as pure results the host tests can drive. Leave `hw_untested/homing.cpp` as the BSP calls that apply those results.
- Status: open

### Issue 2 -- Severity: bug
- File: rp2040/src/hw_untested/homing.cpp:444
- Description: A DIAG edge latched under the old `SGTHRS` still accepts a home in the same poll that replaces the threshold. `pollSearch` calls `diag_take` first and stores the result in `diag_latched`. Only afterwards, on a successful `write_verified` of `SGTHRS` (line 455), does it `diag_clear` (line 460) “so edges from the old threshold do not accept.” That clear cannot undo the local bool. Line 496 sets `diag = diag_latched || sg_aborted`, and line 538 passes it to `evaluate`. After the acceleration blank (~1 s) a later deadband write therefore accepts a stale edge. The first write is also past the point where blanking can be relied on to hide it.
- Suggestion: Sample the latch only after the roll/decision/write. On a successful write, clear the latch and do not pass the pre-write edge to `evaluate`. An edge that arrives during the following `sg_read` is still `DiagAbort`.
- Status: open

### Issue 3 -- Severity: bug
- File: rp2040/src/hw_untested/tmc2209.cpp:520
- Description: The register formulas that program the drivers were copied into `tmc_regs` but the firmware still executes its own copies, so the gate does not see the values that are written. `csFor` (line 520), `currentScale` (line 529), `iholdFor` (line 543), `chopconfValue` (line 551), and `mresFor` (line 560) are duplicates. `setCurrents` (line 1032) and `setMicrosteps` (line 1092) call the local ones. `configureDriver` builds `GCONF` with local `initGconfValue` (line 71) rather than `tmc_regs::initGconf`. `stallArmed` (line 1320) repeats the pure predicate instead of calling `tmc_regs::stallArmed`. `setSpreadCycle` and `write_gconf` do use `tmc_regs`. A later edit to the tested formula does not change motor current, microstepping, or the bring-up `GCONF` word.
- Suggestion: Delete the local formulas and call `tmc_regs` from `setCurrents`, `setMicrosteps`, `configureDriver`, `printRegisters`, and `stallArmed`. Keep only the UART/GPIO engine in this file.
- Status: open

### Issue 4 -- Severity: bug
- File: tests/fly_coverage.sh:53
- Description: The coverage script does not fail the build unless every file `doc/todo.md` §2 lists is at 100% lines and 100% branches. `motion_core.cpp`, `tmc_uart_bits.cpp`, and the three `show_core` units are in `advisory` (lines 53–59) and are only printed (lines 87–95). `doc/host_test_coverage.md` lines 59–64 records them below 100% (motion_core branches 78.46%, show_hbp branches 56.56%, show_miss branches 71.15%, show_node branches 73.28%, tmc_uart_bits branches 91.67%) and excuses them as pre-existing. There is no line-level exception. A required path that is absent from the profile is also treated as success: lines 77–79 `continue` on “no instrumented regions” without setting `failed`. `hw_untested` is correctly absent, and `sine.cpp` / `span_measure.cpp` are named as deferred policy.
- Suggestion: Fail unless every gated path in §2 is present and reports 100.0 for both lines and branches. Do not downgrade a short file to advisory. A missing profile entry must fail the script.
- Status: open

### Issue 5 -- Severity: suggestion
- File: rp2040/src/hw_untested/tmc2209.cpp:146
- Description: The moving-read abort comment still says a DIAG edge or a pin level aborts the datagram. `diagWatchTripped` (line 153) no longer calls `gpio_get` on the DIAG pin, which is correct, but it treats any bit in `gpio_get_irq_event_mask` as a stall. `pollDiagLatched` (line 139) accepts only `GPIO_IRQ_EDGE_RISE`. Today only the rise event is enabled (line 774), so a steady high pin does not abort. Enabling the fall event later would abort and accept a home on the falling edge, and the comment invites that reading.
- Suggestion: Mask `GPIO_IRQ_EDGE_RISE` in `diagWatchTripped` the same way `pollDiagLatched` does, and drop the “or level” sentence.
- Status: open

### Issue 6 -- Severity: suggestion
- File: rp2040/src/hw_untested/homing.h:51
- Description: Config comments still describe the deleted 30–40 mm calibration window as the reason for the 50 mm pre-down and the 40 mm DIAG-free distance (“the 30..40 mm calibration window”, “after the calibration the first usable DIAG edge is the stop”). `homing_core.h` lines 56–61 still say `adaptive_sgthrs_free_mean` is picked from the mean “measured over the calibration window.” The window fields and the sample gate are gone; every successful search sample enters the ring. The comments now describe a decision the code no longer makes. The c30/c80 note next to `kBucketMs` is the comment the spec asked for and should stay. The `78 mm/s` note on `speed_hz` (line 43) is the pre-move text, not a new ring comment.
- Suggestion: Rewrite those comments to match the ring: SG is sampled for the whole search, and pre-down / settle blanking are not a calibration window.
- Status: open
