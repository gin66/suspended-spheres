# Fly node — implementation spec

This file is the order of work for the Fly-Micro4 image (`rp2040/`). A wrong
image can drive a sphere into the stop. The work stops when the host coverage
gate is green. Do not flash, upload, or reset a board as part of this work.

The panel (`esp32gui/`), the web viewer, `lib/panel_core`, `lib/net_core`,
`lib/fleet_core`, `lib/pattern_core`, `lib/release_core`, `tools/`, and `wasm/`
are other programs. Leave them untouched.

## Status

Not done. The first pass landed the SG ring, `write_verified`, `write_gconf`,
the register-file stub, `guard_on_diag`, and `bootloader_step`. The host suite
passes. The coverage gate is not green for the Fly image, and the code that
starts motion, writes `SGTHRS` at the start of a search, and restores the
driver afterwards is still in `hw_untested`. Sections 0–8 are the contract.
Section "Remaining work" is what is left. R8 is specified and not started:
host tests of how a bit-bang read fails. It is not part of the coverage gate.
Do not treat a passing `motion_core_tests` as the end of this file.

## Remaining work

Do R1–R7 in order. R8 does not wait on them and can land first. Each item
ends with `./build/motion_core_tests` exiting 0. After item 5,
`tests/fly_coverage.sh` must exit 0 as well. Do not flash.

### R1. Homing phase moves into `homing_core`

`rp2040/src/hw_untested/homing.cpp` still owns `Phase` and `poll` (PreDown,
Search, RaiseWait, StopWait, Backoff, FaultWait, CancelWait). `startSearch`
still derives the travel cap. `params` still computes `accel_blank_ms`,
`settle_steps`, and `decel_zone_steps`. RaiseWait still adds `step_ma`,
rewrites current, resets the ring, and starts another move. Accept still
aborts the axis and zeroes the position.

Move that sequencer into `lib/homing_core` as pure results the host tests
drive. `hw_untested/homing.cpp` only applies those results through the BSP:
start, stop, abort, set position, enable. `doc/host_test_coverage.md` must
stop saying the phase decisions already live in `homing_core`.

Tests, at least: pre-down then search; accept aborts and zeroes once;
RaiseCurrent stops, raises current, resets the ring, and starts one more
search; travel, timeout, and no-progress faults do not start a backoff;
backoff runs only after restore succeeds.

### R2. A stale DIAG edge must not accept after an `SGTHRS` write

`pollSearch` calls `diag_take` before the roll. On a successful
`SGTHRS` write it then `diag_clear`. The clear does not undo the bool already
stored, and that bool is what `evaluate` sees. A home can accept an edge
latched under the old threshold.

Sample the latch after the roll, the decision, and the write. On a successful
write, clear the latch and do not pass the pre-write edge to `evaluate`. An
edge that arrives during the following `sg_read` is still `DiagAbort`. Add a
host test that sets the latch, rolls a bucket that writes a new `SGTHRS`, and
asserts `evaluate` does not Accept on that poll.

### R3. TMC2209 stub on the BSP, and the retry helpers become tested

`setStallGuardRetry`, `setTcoolthrsRetry`, `setCurrentsRetry`,
`setSpreadCycleRetry`, and `restoreNormal` live in
`hw_untested/homing.cpp`. Stall-guard, tcoolthrs, and spread-cycle each try
the matching `tmc2209::` call three times. Current tries ten times. Keep
those counts. `restoreNormal` calls currents, stall guard, tcoolthrs, then
spread-cycle on, and clears `s_saved` only when every one succeeded. A
failed `GCONF` readback must leave `s_saved` set so the next poll can retry.
`startSearch` calls them in a different order: spread-cycle off, currents,
stall guard, then `TCOOLTHRS = 0xFFFFF`. Any of those four failing faults
the search (`mode`, `current`, `sgthrs`, `tcoolthrs`). No host test calls
them, because `tmc2209::` is the wire engine.

The BSP grows one TMC2209 device stub, not a second register file. It is the
same `tests/fly_bsp_stub.cpp` chip, with these operations on `fly_bsp::Ops`
next to `reg_read` / `reg_write`:

| Operation | Contract |
|-----------|----------|
| `set_stall_guard(axis, sgthrs)` | One verified `SGTHRS` write. Updates the shadow only on success. |
| `set_tcoolthrs(axis, value)` | One verified write of `value & 0xFFFFF`. Updates the shadow only on success. |
| `set_currents(axis, run_ma, hold_ma)` | Uses the `tmc_regs` current formula. Verified write. |
| `set_spread_cycle(axis, enable)` | `tmc_regs::write_gconf`. Failure leaves the previous mode. |

Hardware `fly_bsp_hw.cpp` performs each one. The stub uses the existing fault
injection: a dropped write fails that call and does not change the shadow; a
read fault fails `set_spread_cycle` through `write_gconf`. There is still no
pin-level setter and no call into `tmc_uart_bits`.

Move the four retry loops and `restoreNormal` into `lib/homing_core`. They
call the BSP operations above, not `tmc2209::`. Tests:

1. First two `set_stall_guard` calls fail, the third stores `sgthrs`. The retry returns true. Call count is 3.
2. All three `set_tcoolthrs` calls fail. The retry returns false. The shadow is unchanged. `0xFFFFF` is the value the search writes; a test uses that value.
3. The first nine `set_currents` calls fail, the tenth stores the scale. The retry returns true. Call count is 10. An eleventh is not issued.
4. `restoreNormal` with all four succeeding calls them in order: currents, stall guard, tcoolthrs, spread-cycle on. It returns true and clears the saved flag.
5. Spread-cycle fails on every attempt. The first three succeed. `restoreNormal` returns false, the saved flag stays set, and a second call tries all four again.
6. Calling restore when nothing was saved returns false and issues no BSP call.
7. `startSearch` order is spread-cycle off, currents, stall guard, `TCOOLTHRS = 0xFFFFF`. A failure at each step faults with `mode`, `current`, `sgthrs`, or `tcoolthrs` and does not call the later operations.

`startSearch` and the stop, fault, and cancel paths call these lib functions.
A failed restore still waits until `kRestoreGiveUpMs` (5000 ms) and then
faults without spinning. Outputs stay enabled during that wait.

### R4. One copy of the register formulas

`rp2040/src/hw_untested/tmc2209.cpp` still has its own `csFor`,
`currentScale`, `iholdFor`, `chopconfValue`, `mresFor`, `initGconfValue`,
and `stallArmed`. `setCurrents` and `setMicrosteps` call the local copies.
`configureDriver` builds `GCONF` with the local helper. The gated
`tmc_regs` functions are not what the chip receives.

Delete the local formulas. `setCurrents`, `setMicrosteps`, `configureDriver`,
`printRegisters`, and `stallArmed` call `tmc_regs`. The BSP operations in R3
call `tmc_regs` as well. After this, a change to the tested formula is the
value that is written.

### R5. The coverage gate fails closed

`tests/fly_coverage.sh` treats `motion_core.cpp`, `tmc_uart_bits.cpp`, and
the three `show_core` units as advisory, and a required file with no
instrumented regions as success. `doc/host_test_coverage.md` records those
libraries below 100% branches and excuses the whole file.

Put every file from §2 on the required list, including the three libraries
above. The script exits non-zero when a required file is missing from the
profile or when either percentage is under 100.0. Do not keep an advisory
list. A line that cannot be covered gets one entry in
`doc/host_test_coverage.md`: file, line, condition, and why. "Pre-existing"
is not a reason. `hw_untested` stays off the gate. `sine.cpp` and
`span_measure.cpp` stay listed as deferred policy.

Run the script. Commit nothing. Leave `build/fly_coverage.txt` as the
evidence of the run; do not hand-write the percentages into the doc.

### R6. DIAG abort checks the rising edge only

`diagWatchTripped` treats any bit in `gpio_get_irq_event_mask` as a stall.
`pollDiagLatched` accepts only `GPIO_IRQ_EDGE_RISE`. The comment above the
watch still says a pin level aborts the datagram. Only the rise event is
enabled today, so a steady high pin does not abort. Mask
`GPIO_IRQ_EDGE_RISE` in `diagWatchTripped` the same way, and delete the
level sentence.

### R7. Comments that still describe the calibration window

`homing.h` still says the 50 mm pre-down and the 40 mm DIAG-free distance
exist so the 30–40 mm calibration window stays clear of the stop.
`homing_core.h` still says `adaptive_sgthrs_free_mean` is the mean measured
over that window. The window is gone. SG is sampled for the whole search.
Rewrite those comments. Keep the c30/c80 note next to `kBucketMs`. Do not
put 78 mm/s into a new comment.

### R8. Bit-bang read errors, as host tests

Independent of R1–R7. The homing stub stays a register file. It keeps
`fail_read_every` and `corrupt_next_read`, and it still does not call
`tmc_uart_bits`. A dropped write stays the rare test in §0.4. R8 does not
edit `bb_tx_read`, `kSamplesPerBit`, `s_sample_cycles`, or `CaptureTracker`,
and it does not build a timed TMC2209 behind `reg_read`. The wire engine
stays §7. Each step is one new host test. Do not flash.

The read errors belong to a test-local painter of 8N1 samples. That painter
is the timing model. It is not a second chip and not a BSP operation.

#### What is already measured

The bench logs count misses. They do not say which miss.

`readTransact` counts one `read_failures` when three attempts all fail. A
failure is `decode_reply` returning false, a frame whose register byte is
not the requested one, or a DIAG abort. One counter covers all three.
`bbprobe` can print `crc BAD`. No file under `doc/bench/tmc2209/` contains
that string.

| Record | What it actually is |
|--------|---------------------|
| `2026-11-10-M0-uart-02` | 133 cycles/sample, 250 kBaud, 4 samples/bit: 1.18 attempts per read. 100 cycles/sample is 4 samples/bit at 332.5 kBaud and 17 % of reads fail. 80 cycles/sample slips the grid. |
| `2026-11-10-M0-uart-06` | At 90 cycles the probe buffer is 512 zeros and `no reply`. At 80 cycles the capture is 15 µs long and the CRC still matches. |
| `2026-11-10-M0-uart-08`, `-09` | Failed probes are zeros and `no reply`. |
| `2026-11-10-M0-valid-01` | Last line `rd_ok=18170 rd_att=27421 rd_fail=1931`. |
| `2026-11-10-M0-SC-300-16-04` | `rd_ok=88952 rd_att=112164 rd_fail=3578`. |
| Whitepaper, `CHOPCONF` ~7 of 8 | A rate. No failed capture is filed with it. |

Do not read a CRC rate, a silence rate, or a wrong-register rate out of
these counters. The tests below build the capture they classify.

#### The vote, as a concept

The image samples at 1 µs, 4 samples per bit, 250 kBaud. A 1 µs sample at
500 kBaud is 2 samples per bit. That rate is an integer on both clocks and
uses the same 133-cycle sample budget as today. It has not been run. Two
samples cannot vote.

Three samples at the centres of a 3× grid fall near 16 %, 50 %, and 86 % of
the bit. Those percentages are the picture. They are not constants in the
first test.

| Three levels | Class |
|--------------|-------|
| 16 % equals 50 %, and 86 % differs | Slow. The late sample has entered the next bit. |
| 16 % differs, and 50 % equals 86 % | Fast. The early sample is still in the previous bit. |
| All three equal | That level is the bit. |
| The centre differs from both ends | A glitch. Not a bit and not a timing class. |

The other picture leaves the wait alone. Five even samples, one fixed rate,
majority of the five. Nothing in the sample loop retimes the next deadline.

The reply does not have to sit on the request's bit grid. The TMC answers
at about 0.95–0.98 of the request bit, and that ratio holds for the whole
frame. Apply it once, as a constant. The vote takes the residual. This is
the normal reply, not a fault.

The small form of the vote is a shift register fed at that fixed rate. A
run of 3, 4, or 5 equal samples is one UART bit. A run of 3 is the fast
case, a run of 5 the slow case. That is the host stand-in for
`CaptureTracker`. Deleting `CaptureTracker` is not this item.

#### Which rates are integers

`f_cpu` is 133 MHz. The TMC clock is 12 MHz. The datasheet cap is
`fCLK/16` = 750 kBaud, and it recommends up to about 500 kBaud on the
internal clock. The capture loop's measured floor is about 85 cycles per
sample; at 80 cycles the grid slips (`uart-02`, and the +15 µs line in
`uart-06`).

| Baud | Samples | Sample | Cycles/sample | TMC clocks/bit | Note |
|-----:|--------:|-------:|--------------:|---------------:|------|
| 250 k | 4 | 1.00 µs | 133 | 48 | The image. 1.18 attempts/read. |
| 200 k | 5 | 1.00 µs | 133 | 60 | Integer. Five even samples on today's sample budget. |
| 333.333 k | 3 | 1.00 µs | 133 | 36 | Integer. Three centres. This is not the 100-cycle 4× point that failed 17 %. |
| 500 k | 2 | 1.00 µs | 133 | 24 | Integer. The 1 µs / 500 k case. Untested. No three-point vote. |
| 500 k | 3 | 0.667 µs | 88.67 | 24 only at exactly 500 k | 266 cycles/bit is not divisible by 3. Sits on the 85-cycle floor. |
| 500 k | 5 | 0.400 µs | 53.2 | 24 only at exactly 500 k | Below the slip. |

0.667 µs is not a deadline for this loop. The two votes that land on an
integer grid are 333.333 kBaud at 3 × 1 µs, and 200 kBaud at 5 × 1 µs. R8
does not switch the firmware to either.

#### `CaptureTracker` is built too late

`bb_tx_read` masks interrupts, transmits, releases GPIO9, and only then
constructs `tmc_uart_bits::CaptureTracker`. `feed()` is the large method
in `tmc_uart_bits.h`. Two suspects, neither proved:

1. The object is born after the pad is an input. `prev_` starts true, so
   the tracker invents an idle-high it never saw. Sample 0 already low,
   from the board pull-down, is taken as the start bit.
2. If the compiler leaves `feed()` in flash, the first call while
   interrupts are masked is an XIP fetch. The whitepaper already records
   that class of slip for a bit-bang that ran from flash.

Moving the constructor would edit the wire engine. Do not. The shift
register in step 3 is the test of the simpler reader. A later item can
place that function in the RAM loop after these tests are green.

#### Steps

1. **Three levels.** One pure function. `1,1,0` is slow. `0,1,1` is fast.
   `1,1,1` and `0,0,0` are that bit. `1,0,1` and `0,1,0` are neither.
   No 16, 50, or 86 in the source. The table above is why there are three
   inputs.

2. **Five levels, fixed rate.** Three or more of one level are the bit.
   A split that has no majority is not a bit. Paint a reply at 5
   samples/bit, scale the bit by 0.96, and take the majority of each five.
   The bytes come back unchanged. The 0.96 is the normal reply ratio.

3. **Run-length shifter.** One sample in, one bit out when the current run
   reaches 3, 4, or 5. A run of 6 is a fault for this test: the drift has
   left the window, and the shifter does not emit two bits from it. Feed a
   painted `05 FF …` frame whose bits alternate runs of 4 and 5. The bytes
   come back. `CaptureTracker` stays.

4. **Paint the miss.** The painter writes 8N1 into a sample buffer. Four
   assertions:
   - 4 samples/bit, samples on the bit centres: `decode_reply` returns the painted bytes.
   - Start edge removed, buffer otherwise idle-low: `decode_reply` is false. This is the all-zero probe.
   - One sample inside the CRC byte flipped: `decode_reply` is false, and it does not return a different value.
   - The same frame shifted by one sample: false, or the same bytes. A CRC match on any other bytes fails the test. That result is a decoder bug. Do not widen the period search to hide it.

5. **Stop.** Baud, `bb_tx_read`, and the stub are unchanged. The coverage
   script is unchanged. R1–R7 remain the gate.

## 0. Facts the code must keep

### 0.1 What 10 ms and 1 s are

Homing runs at `speed_hz = 2000` µstep/s and 16 µstep (200 full steps per
revolution). One full step is 16 µsteps and takes 8 ms. Ten milliseconds is:

| Quantity | Value |
|----------|------:|
| Microsteps | 20 |
| Full steps | 1.25 |
| Full-step periods | 1.25 (the ripple repeats every 8 ms) |

Thread length uses `steps/mm = 200 × microsteps / C`. At 2000 µstep/s and
16 µstep that is `0.625 × C` mm/s, so 10 ms moves `0.00625 × C` millimetres.

| Spool | C (mm) | Speed | Distance in 10 ms | Distance of one full step |
|-------|-------:|------:|------------------:|--------------------------:|
| AX0, the small spool (c30) | 30 | 18.75 mm/s | 0.1875 mm | 0.15 mm |
| Target spool (c80) | 80 | 50 mm/s | 0.50 mm | 0.40 mm |

`homing.h` says `78 mm/s`. That figure is `0.625 × 124.8 mm`, the old 40 mm
diameter drum. AX0 is the c30 spool. The largest spool this ring is sized for
is the c80. Do not put 78, 125.7, or π×40 into the ring, the tests, or a
comment you add.

A 10 ms bucket does not smooth the 8 ms full-step ripple. The deadband in
§5 does that. Do not widen the bucket to “fix” the ripple.

### 0.2 The ring is 1 s, the bucket is 10 ms

`10 × 100 = 1000`. One hundred buckets of 10 ms are one second.

- `kBucketMs = 10`
- `kRingBuckets = 100`
- A static assert checks `kBucketMs * kRingBuckets == 1000`
- The open bucket collects samples for 10 ms, stores one average, then advances
- The threshold reads the completed bucket that is 1 s old
- The open bucket and the newest completed buckets are not the threshold

### 0.3 DIAG is the latched rising edge

StallGuard pulses DIAG. A level sample misses the pulse, and a pin that stays
high is not a new stall.

The only legal observation is the RP2040 IO bank rising-edge latch
(`gpio_get_irq_event_mask`, bit `GPIO_IRQ_EDGE_RISE`), or the sticky flag the
firmware stores when it accepts that latch. `gpio_get` and `digitalRead` of a
DIAG pin are forbidden in every file, including logs, the health frame, the
bench `diag` command, and `printDriver`.

Today these calls break that rule and must disappear:

| File | What it does |
|------|----------------|
| `rp2040/src/tmc2209.cpp` `diagWatchTripped` | Aborts the UART read on a latched edge **or** on `gpio_get` high |
| `rp2040/src/homing.cpp` `pollSearch` | ORs `digitalRead(diag)` into the accept decision |
| `rp2040/src/main.cpp` `send_health` | Fills `diag_mask` from `digitalRead` |
| `rp2040/src/bench_console.cpp` `command_diag` | Prints `digitalRead` |
| `rp2040/src/tmc2209.cpp` `printDriver` | Prints `digitalRead` |

`takeDiagEvents()` already takes the rising-edge latch and sets the sticky
`diag_event` bit. Homing and the runtime endstop guard are the consumers.
`send_health` and the bench print read the sticky bit. They must not call
`takeDiagEvents` (that would steal the edge) and must not read the pin.

A high pin with no latched rising edge does not abort a transfer and does not
accept a home. A latch that is set aborts even after the pin has gone low.

### 0.4 Writes are the lower risk, reads are the higher risk

A TMC write has no reply. `IFCNT` advancing by 1 means the driver accepted one
write. It does not mean the bits are the bits we sent. `GCONF` is readable,
so those bits are checked with mask `0x1C7`. `CHOPCONF` reads fail about 7 of
8 times while the motor steps, and SG reads fail a large fraction of the time
while stepping. A failed or corrupt read is the common fault. A dropped write
is the uncommon one.

Consequences, all tested:

- A failed read is not `SG_RESULT = 0`, not a stall, and not a reason to write the register again
- A read that fails does not enter the SG bucket
- `SGTHRS` is not rewritten because its readback failed
- The stub’s normal fault tests drop or corrupt reads. A dropped write is a separate, rare test. Do not make a 50 % write-failure rate the world the homing tests run in

### 0.5 The tree does not compile

`lib/homing_core/include/homing_core.h` declares `evaluate` with 8 parameters.
`lib/homing_core/src/homing_core.cpp` defines it with 10 (`sg`, `sg_valid`).
Every caller (`tests/test_homing_core.cpp`, `tests/test_homing_repeatability.cpp`,
`rp2040/src/homing.cpp`) uses the 8-parameter declaration. Building
`homing_core.cpp` fails: the out-of-line definition matches no declaration.
That is a compile error, not a link error.

The 10-parameter body compares one older SG sample through `sgThreshold`.
That is not the ring in §5. Delete those two parameters and that comparison.
Do not “fix” the header by adding `sg` and `sg_valid`.

`homing_core::step` occurs only as prose in
`doc/motion_streaming_whitepaper.md` (the sentence that names the decision
function). The function in code is `evaluate`. Change that one sentence to
`evaluate`. There is nothing to rename in `.cpp` or `.h`.

### 0.6 Behaviour that already exists — do not write it again

- `adaptive_sgthrs_free_mean`: DIAG fires at `SG_RESULT <= 2 × SGTHRS`. The
  register value is `(free_mean + 2) / 4`, clamped to 0…255, and 0 when
  `free_mean < 4`. Tests HC22 pin 226→57, 180→45, 103→26, 4→1, 3→0, 0→0.
  The ring uses this function. Do not invent a second scale factor.
- `setSpreadCycle` writes `GCONF` and reads it back with mask `0x1C7`.
  Homing already selects StealthChop for the search and SpreadCycle afterwards.
- `writeAddressRegVerified` tries 3 times. Each try reads `IFCNT`, writes,
  reads `IFCNT`, and succeeds only when the unsigned 8-bit delta is 1.
- `applyConfig` in `homing_core` is unused by the firmware and by the tests.
  Delete it, or make it call the one verify function in §4. Do not leave two
  verify paths.
- The moving SG read already aborts when DIAG trips (`stop_on_diag`,
  `takeDiagAborted`). Keep that contract. Remove the pin-level half of it (§0.3).
  Init and every read that is not the moving SG read pass `stop_on_diag = false`
  and run to completion.
- Bootstrap `SGTHRS` is 90, from `homing.h`, until the ring has a 1 s sample
  and §5 writes a replacement. 90 stays as that initial value. It is not
  rewritten at the start of the search.

## 1. Two board packages, one interface

Policy includes one header and nothing from the Pico SDK, Arduino,
FastAccelStepper, or `hardware/gpio.h`.

```
lib/fly_bsp/include/fly_bsp.h     the struct of operations below
lib/tmc_regs/                     register formulas and write_verified; on the coverage gate
lib/fly_safety/                   guard_on_diag and bootloader_step; on the coverage gate
lib/bench_core/                  bench line parser; on the coverage gate
tests/fly_bsp_stub.cpp            host implementation, covered by the gate
rp2040/src/hw_untested/           every remaining Fly source, absent from the gate
    fly_bsp_hw.cpp                GPIO, SIO, UART1 RX if used, systick, PIO, CAN, USB, watchdog
    main.cpp                      thin wiring only: construct the hardware BSP and call lib
```

There is no `rp2040/src/app_tested/`. After this work, no `.cpp` under
`rp2040/src/` sits outside `hw_untested/`. The thin `main` lives inside
`hw_untested/` and is listed in `doc/host_test_coverage.md`. §2 is the rule
that decides this. A branch that decides motion, current, a register value,
or a phase stays in a lib.

`tmc_uart_bits` stays the datagram codec (CRC, encode, sample decode). Do not
add register formulas to it. Those formulas move to a new gated lib,
`lib/tmc_regs`: `mresFor`, `csFor`, `currentScale`, `iholdFor`,
`chopconfValue`, the `GCONF` mask `0x1C7` and the pure `GCONF` bit checks,
and `stallArmed` as a pure function of the status fields it already reads
(`drv_status`, `sgthrs`, `tstep`, `tcoolthrs`). The live status shadow stays
beside the chip code. `homing_core` does not take these either.

`fly_bsp.h` is a plain struct of function pointers plus a `void* ctx`. No
virtual classes, no templates. The stub and the hardware file each fill one
struct. The BSP moves one register transaction. It does not move UART bytes.
The 3-attempt `IFCNT` loop is not a BSP operation. §4 owns it.

`enum class SgRead : uint8_t { Ok, ReadFail, DiagAbort }` lives in `fly_bsp.h`.
`sg_read` returns `SgRead`. `reg_read` and `reg_write` return `bool`.

| Operation | Contract |
|-----------|----------|
| `diag_pending(axis)` | 1 when the rising-edge latch for that axis is set. Does not clear it. No pin level exists in this API. |
| `diag_take(axis)` | Returns and clears that latch into the sticky bit. |
| `diag_sticky(axis)` | The sticky bit. Health and the bench print use only this. |
| `diag_clear(axis)` | Drops latch and sticky. Used after a threshold write, as the firmware does today. |
| `sg_read(axis, stop_on_diag, uint16_t* sg)` | Returns `SgRead`. See §3. |
| `reg_write(axis, reg, value)` | One register write. No retry, no `IFCNT` read, no byte buffer. Returns false when the stub drops it. |
| `reg_read(axis, reg, uint32_t* value)` | One register read. Returns false and leaves `*value` unchanged on failure. |
| `stepper_start / stepper_stop / stepper_abort / stepper_stopped` | The homing phases call these. The hardware side is FastAccelStepper. The stub records the calls and advances a scripted position. |
| `drivers_enable(bool)` | One bank call, the same shape as `stepper_axes::setEnabled`. Not per axis. The bootloader test counts this single call. |
| `request_bootloader_reset()` | The stub records the call and does not reset the process. Hardware calls `katapult_enter::request`. |
| `now_ms()` | The ring and the phases take time from here. The stub advances it. Hardware passes `millis()`. |

Add an operation only when a moved branch needs it. Do not copy
`tmc2209.h` into the struct.

### Where each current file ends

| Source | Destination |
|--------|-------------|
| `homing.cpp` phase, blanking, current escalation, travel cap, SG ring, accept | `lib/homing_core`. Already partly there (`evaluate`). Extend that, do not start a second state machine. |
| `homing.cpp` `digitalRead`, `stepper_axes::*`, `tmc2209::*` | Calls through `fly_bsp`. |
| `tmc2209.cpp` `mresFor`, current scale, `stallArmed`, `GCONF` mask and bit checks | `lib/tmc_regs`. Covered. |
| `tmc2209.cpp` 3-attempt `IFCNT` loop and delta check | `lib/tmc_regs` `write_verified`. Covered. Calls `reg_write` / `reg_read`. |
| `tmc2209.cpp` post-write `GCONF` readback, mask `0x1C7` | `tmc_regs::write_gconf`. Calls `write_verified`, then one `reg_read`. |
| `tmc2209.cpp` SIO bit loop, systick, pad setup, IRQ-mask programming, one raw datagram | `hw_untested/fly_bsp_hw.cpp`. |
| `main.cpp` `guard_endstop`, bootloader order | `lib/fly_safety` (`guard_on_diag`, `bootloader_step`). Covered. |
| `main.cpp` `setup` / `loop` wiring | `hw_untested/main.cpp`. Listed in the coverage doc. |
| `bench_console.cpp` line parse and the checks on the parsed fields | `lib/bench_core`. Covered. Returns a command struct. No `Serial`, no GPIO, no boot ROM. |
| `bench_console.cpp` USB read, prints, `reset_usb_boot`, and the code that performs a parsed command | `hw_untested/bench_console.cpp`. |
| `katapult_enter.cpp` “stop, wait until stopped, disable, then reset” | `lib/fly_safety` `bootloader_step`. The watchdog register write is `hw_untested`. |
| `can_node.cpp`, `stepper_axes.cpp`, `status_led.cpp` | `hw_untested`. Frame encode/decode stays in `motion_core` / `show_core`. |
| `sine.cpp`, `span_measure.cpp` | Deferred. Move the files under `hw_untested/` and list both in `doc/host_test_coverage.md` as deferred policy, not as pads. Do not create `lib/motion_plan`. Do not convert the sine `float` math to integer. Do not fold the span sequencer into `homing_core`. This change may edit them only so they still compile. |
| `playback.cpp` | `hw_untested`. Show decisions already live in `show_core`. This file is the stepper and CAN binding. |
| `board_pins.h` | Pin numbers. No functions, so it has no coverage line. It may be included from `hw_untested` only. |

`hw_untested/` is allowed to contain the wire engine, the register writes
that touch the chip, the thin wiring, and the two deferred files
`sine.cpp` and `span_measure.cpp`. It is not allowed to contain the SG ring,
the deadband, the homing phase, the endstop decision, the bootloader order,
or the bench parser. A new decision added to `sine.cpp` or `span_measure.cpp`
in this change is a review failure.

## 2. Coverage gate (Fly image only)

The gate measures every translation unit compiled into the host test binary
from this list:

- `lib/motion_core/src/motion_core.cpp`
- `lib/homing_core/src/homing_core.cpp`
- `lib/tmc_uart_bits/src/tmc_uart_bits.cpp`
- `lib/tmc_regs/src/tmc_regs.cpp`
- `lib/fly_safety/src/fly_safety.cpp`
- `lib/bench_core/src/bench_core.cpp`
- `lib/show_core/src/show_hbp.cpp`
- `lib/show_core/src/show_miss.cpp`
- `lib/show_core/src/show_node.cpp`
- `lib/fly_bsp` sources, if any code lives there beyond the header
- `tests/fly_bsp_stub.cpp`
- every new policy `.cpp` this work adds under `lib/`

`rp2040/src/hw_untested/**` is the only Fly source that is absent from that
binary. `doc/host_test_coverage.md` lists each of those files on one line:
path, and the reason it touches a pad, PIO, the USB peripheral, or the
watchdog. A file whose reason is “Arduino” or “too hard to test” is a review
failure. Move the branch out.

Tooling on this Mac is Clang source-based coverage (`-fprofile-instr-generate
-fcoverage-mapping`), then `llvm-profdata merge` and `llvm-cov report`.
`tests/fly_coverage.sh` builds with that flag, runs `motion_core_tests`, and
exits non-zero unless every gated file reports 100.0 for lines and 100.0 for
branches. The script writes `build/fly_coverage.txt`. Do not commit a
hand-written report.

A line or a branch below 100 has an entry in `doc/host_test_coverage.md`:
file, line, the condition, and why no test can reach it. “Defensive” and
“hardware” are not reasons for code that sits in `lib/`. There is no such
entry today, and the expected result of this work is an empty exception list.

Run the gate after every step below. `./build/motion_core_tests` exiting 0 is
necessary and is not the coverage evidence.

## 3. TMC stub

`tests/fly_bsp_stub.cpp` is a register file for the four TMC2209 UART node
addresses (one per axis, 0..3), plus the DIAG latches. "Four addresses" means
those four nodes, not four registers. Each node holds the registers listed
below.

The stub is a plain register file. It does not call `tmc_uart_bits`. The
codec stays covered by its own host tests. The only code that turns a
register operation into UART bytes is `hw_untested`, which calls
`tmc_uart_bits` on the way to the pin. `write_verified` calls `reg_read` and
`reg_write` directly. A test observes the stub by counting those calls and by
reading the stored register. There is no byte buffer at this boundary.

Registers the tests need: `GCONF`, `IFCNT`, `IHOLD_IRUN`, `TCOOLTHRS`,
`SGTHRS`, `CHOPCONF`, `SG_RESULT`, `DRV_STATUS`. `IFCNT` is an 8-bit counter
that wraps. `SG_RESULT` is scripted by the test (a sequence or a constant),
not computed from a motor model.

`sg_read(axis, stop_on_diag, &sg)`:

| Condition | Result |
|-----------|--------|
| Test armed a read fault for this call | `ReadFail`. `*sg` unchanged. Latch unchanged. |
| Test armed a corrupt read | `Ok` and a wrong value. Counts as a successful sample only if the test asked for that; the homing tests use faults that return `ReadFail`, so a corrupt value cannot silently become a bucket sample unless a test asks for it. |
| `stop_on_diag` is true and that axis’s rising-edge latch is set at entry or becomes set before the scripted reply completes | `DiagAbort`. `*sg` unchanged. The latch stays pending so `diag_take` still reports it. |
| `stop_on_diag` is false | The latch is ignored. The read completes. |
| Otherwise | `Ok` and the scripted `SG_RESULT`. |

`reg_write` is one register transaction. The stub applies the fault to that one call.
`tmc_regs::write_verified` is what the tests call. It performs the 3-attempt
loop: `reg_read(IFCNT)`, `reg_write`, `reg_read(IFCNT)`, success only when the
unsigned 8-bit delta is 1.

| One raw `reg_write` | What the stub does | What `write_verified` sees |
|---------------------|--------------------|----------------------------|
| Dropped write (rare test) | `IFCNT` unchanged, call returns false | 3 attempts, then false |
| Corrupt write (rare test) | `IFCNT` advances by 1, stored bits differ | the following `GCONF` readback fails the mask |
| Normal | `IFCNT` advances by 1, stored bits match | true on the first attempt |

Read faults are the default injection (`fail_read_every = 2` in the fault
test). Write faults default to off. One test drops a single write and expects
3 attempts then failure. One test corrupts a `GCONF` write, expects the
readback mask `0x1C7` to fail, and expects no fourth algorithm to “fix” it by
writing a different register.

The stub has no function that sets a pin level. Adding one is a review failure.

The tests set the latch through `stub_diag_edge(axis)`. That sets the
rising-edge latch only. It does not create a pin level, and there is still no
getter for one.

`sg_read` supports the latch becoming set during the call. `stub_diag_edge`
before the call covers "set at entry". `stub_arm_diag_during_sg_read(axis)`
arms the next `sg_read`: the latch is clear when the call starts, and the stub
sets it after the request is accepted and before `*sg` would be stored. With
`stop_on_diag` true that call returns `DiagAbort` and leaves `*sg` unchanged.
With `stop_on_diag` false the same arm leaves the latch pending and the read
still returns `Ok`. The hardware bit loop polls the latch between bits; the
stub has no bits, and this arm is the whole of "becomes set before the reply
completes".

## 4. One verify path

The host-tested write is `tmc_regs::write_verified`, the 3-attempt `IFCNT`
sequence now in `writeAddressRegVerified`. The loop, the delta check, and the
counters live in that function. `hw_untested` performs one register transaction when `reg_write` or `reg_read`
is called, and that is where the bytes are encoded. §3's fault tests call
`write_verified` and count the stub's `reg_read` / `reg_write` calls.
`reg_write_verified` is not a BSP operation.

`tmc_regs::write_gconf` is the post-write readback. It calls `write_verified`,
then one `reg_read` of `GCONF`, and compares mask `0x1C7`. A failed readback
is `ReadFailed`. It does not issue another write beyond the attempts inside
`write_verified`. `CHOPCONF` is not read back while the axis is moving; the
shadow written by the verified write remains the record, which is what
`configureDriver` does today.

`SGTHRS` uses the same verified write. §5 decides whether to call it.

## 5. SG ring and the one threshold write

New code in `lib/homing_core`, with its own types. Do not add parameters to
`evaluate`.

```
kBucketMs      = 10
kRingBuckets   = 100
kSgthrsDeadband = 4          // absolute difference of the SGTHRS byte
```

`SgRing` holds 100 completed-bucket averages, the open-bucket sum and count,
the open-bucket start time, the head index, and how many buckets have been
completed (saturates at 100).

`sg_ring_sample(ring, sg, now_ms)` records one successful read into the open
bucket. Callers do not call it on `ReadFail` or `DiagAbort`.

`sg_ring_roll(ring, now_ms)` closes the open bucket when
`now_ms - start >= 10`. The stored value is the integer average
`(sum + count/2) / count`. A bucket with zero samples copies the previous
average (hold) once a bucket has already been completed. One call closes
every bucket whose window has ended, including a
time jump of several buckets. A jumped bucket with no samples holds. The
return value is how many buckets were stored (0 when nothing closed).

There is no open bucket until the first `sg_ring_sample`. The constructor
does not set a start time of 0. Roll before that first sample returns 0 and
stores nothing. The first sample sets `bucket_start_ms` to that sample's
`now_ms` and counts as one sample in a 10 ms window that starts then. A late
first sample does not join a window that began at 0, and it does not backfill
the gap. After at least one bucket has been completed, an empty window holds
the previous average and does advance. "The first empty bucket stores nothing
and does not advance" means only this not-yet-started state.

The search poll orders the calls like this:

1. `closed = sg_ring_roll(now_ms)`
2. If `closed > 0` and `sg_ring_delayed` returns a value, call `sgthrs_decision` once. A roll that closes several buckets still makes one decision, against the delayed value after the roll.
3. If this poll has an `SgRead::Ok` sample, `sg_ring_sample`.

`sg_ring_delayed` staying true across the polls inside one bucket is not a reason to decide again. A Write candidate therefore cannot fire on every pass. Test 2 depends on roll-before-sample: the sample at t = 10 is rolled into bucket 1, not averaged into bucket 0.

`sg_ring_delayed(ring, &sg)` returns false until 100 buckets have been
completed. It then returns the bucket at `(head - 100) mod 100`. That is the
oldest completed bucket. With a 10 ms bucket it started 1000 ms before the
newest completed bucket ended, and it ended 990 ms before that newest bucket.
Implement the formula. The older sentence "ended 1000 ms before" was loose.
It does not return the open bucket.

`sgthrs_decision(written, delayed_sg)`:

1. `candidate = adaptive_sgthrs_free_mean(delayed_sg)`
2. If `candidate == 0`, return Hold (the existing function’s “mean too small” result). Do not write 0 over the bootstrap.
3. If `abs(candidate - written) <= 4`, return Hold.
4. Otherwise return Write(candidate).

`<= 4` covers a change of 1, 2, or 4. A change of 5 writes. The comparison is
on the `SGTHRS` byte, not on the raw `SG_RESULT`. Because the byte is
`mean/4`, four counts of `SGTHRS` are sixteen counts of `SG_RESULT`.

The search calls `tmc_regs::write_verified` only when that once-per-roll
decision returns Write. After a successful write it sets `written` to the
candidate and clears the DIAG latch (the firmware already does this so edges
from the old threshold do not accept). A failed write leaves `written`
unchanged. The next poll inside the same bucket does not try again. The next
roll decides again from whatever `sg_ring_delayed` returns then. A failed
readback does not change `written`.

Expected shape of a home: zero `SGTHRS` writes until the ring has 1 s of
buckets, then one write when the candidate first differs from 90 by more than
4, then no further writes while the delayed average stays inside the deadband.
That is the “ideally once”. A second write is legal only for a move larger
than 4 and must have a test that shows the move.

The 30…40 mm one-shot calibration window is removed. Delete
`cal_start_steps`, `cal_end_steps`, and `monitor_sg` from `homing::Config`.
Delete the bench `home` `[mon]` argument. Do not keep those knobs as no-ops.

`SG_RESULT` is read for the whole search so the ring stays full. Every
successful sample also goes into the existing diagnostic trace (`pushSgLog`,
`kSgLogSize` 10000, already a wrapping buffer). Do not grow that buffer and
do not change `kSgSampleMs`. A 10 ms bucket with no sample holds. The accept
is still the DIAG latch (or `DiagAbort` of the SG read, which is the same
latch). The software compare does not accept a home by itself. `evaluate`
keeps the blanking rules it has today (acceleration ramp, deceleration tail,
minimum travel).

`MC_HOME_FLAG_MONITOR_SG` stays in `motion_core` and the panel keeps sending
it. The node ignores the bit. Do not edit `esp32gui/`, `test_payloads.cpp`,
or the flag's pack/unpack. `span_measure` stops setting `monitor_sg` because
the field is gone. The trace is always recorded.

### Tests that must exist, with these numbers

Time is the stub’s `now_ms`. Speed and spool do not appear inside the ring;
§0.1 is why the constants are 10 and 100, and a comment next to the constants
cites the c30 and c80 rows.

1. `kBucketMs * kRingBuckets == 1000`.
2. Samples at t = 0 (SG 220) and t = 9 (SG 200) average to 210 in bucket 0. A sample at t = 10 starts bucket 1.
3. One hundred completed buckets of 220. `sg_ring_delayed` returns 220. `adaptive_sgthrs_free_mean(220)` is 55. `written` is 90. Decision is Write(55). One verified write. The next fifty buckets of 220 produce Hold. Write count stays 1.
4. From written 55, candidates 57, 59, and 51 are Hold. Candidate 50 is Write(50).
5. After the ring is full of 220, the open bucket receives SG 2. `sg_ring_delayed` stays 220. No write.
6. A `ReadFail` between two samples does not change the sum or the count.
7. A `DiagAbort` does not change the sum or the count. `diag_take` on that axis still returns the edge. The phase accepts, subject to the blanking `evaluate` already implements.
8. An empty 10 ms bucket copies the previous average. It does not store 0.
9. At 99 completed buckets, `sg_ring_delayed` is false and the write count is 0. `written` is still 90.
10. A scripted read fault on every second SG read still fills the ring from the successful reads. It does not write `SGTHRS` early and does not write it twice.
11. Three direct `sgthrs_decision` calls, not three consecutive 10 ms buckets. The delayed value does not change on the next bucket; it changes when the test supplies a new `delayed_sg`. Start with `written = 90`. First call, `delayed_sg = 220`, candidate `(220+2)/4 = 55`, Write. The stub drops every `reg_write` (`IFCNT` unchanged), `write_verified` returns false after 3 attempts, `written` stays 90. Second call, `delayed_sg = 358`, candidate `(358+2)/4 = 90`, `abs(90-90) = 0`, Hold, and the `reg_write` count stays 3. Third call, `delayed_sg = 200`, candidate `(200+2)/4 = 50`, `abs(50-90) = 40`, Write, and one more 3-attempt sequence runs.
12. `stop_on_diag == false` with the latch set completes the read and does not return `DiagAbort`.
13. `stop_on_diag == true` with the latch set returns `DiagAbort` and does not report a numeric SG.

`test_homing_repeatability.cpp` keeps calling the 8-parameter `evaluate`.
Do not thread the ring through those trace replays in this change; the ring
has the tests above. The trace replay stays a DIAG-accept test.

## 6. DIAG abort is hardware-untested and stub-tested

The bit loop (or the UART RX path in §7) lives in `hw_untested`. Between units
of work it polls `diag_pending` for the armed axis. On a rising-edge latch it
stops the transfer and returns `DiagAbort`. It does not read the pin.

The host never runs that loop. The stub’s `sg_read` implements the same return
codes, and tests 7, 12, and 13 are the evidence. `doc/host_test_coverage.md`
names the hardware file and says the cycle timing cannot run on the host; the
abort contract is the stub.

## 7. Wire engine — do not change it in this work

GPIO9 is the single half-duplex `PDN_UART` wire for all four drivers. It is
UART1 RX. It is not a UART TX pin. The RP2040 UART has no single-wire mode.
Both PIO blocks are already allocated (CAN and four step generators). The
request bytes therefore cannot be handed to the UART peripheral on GPIO9.

What is possible later, inside `hw_untested` only, with no policy change and
no pin change:

- Drive the request with SIO, as today
- Switch GPIO9 to UART1 RX and let the UART peripheral take the reply
- On `DiagAbort`, disable that UART and drop the partial reply

PWM on GPIO9 (PWM slice 4, channel B) produces a repeating pulse. It does not
produce a UART frame and it does not decode one. Do not implement a PWM UART.

Do not move the wire to GPIO8 (status LED, UART1 TX), GPIO4 (CAN RX), or
GPIO20 (heater).

The stub has no baud, no pin function, and no PWM. Switching the hardware
receiver is a later change that must pass the same §3 tests.

## 8. Endstop guard and bootloader (same gate)

`guard_endstop` today stops playback, sine, and span measure, invalidates
home, and sets `FAULTED`. It does not stop the steppers. `loop` calls it only
when `homing::busy()` is false, so homing keeps the latch.

`fly_safety::guard_on_diag` is a pure function. It is not a set of callbacks
and it does not grow the BSP with playback, sine, or span operations. Inputs
are the latch mask and the mask of axes that are running. It returns:

| Field | Meaning |
|-------|---------|
| `abort_mask` | Running axes whose latch is set. The wiring calls `stepper_abort` for each bit. Position stays where the stub left it. |
| `invalidate_mask` | Same axes. The wiring clears those homed bits. |
| `stop_generators` | True when `abort_mask` is non-zero. The wiring then calls `playback::stop`, `sine::stop`, and `span_measure::cancel`. |
| `fault` | True in that same case. The wiring sets `MC_STATUS_FAULT`. |

An event on an axis that is not running produces an empty action. The host
test checks the struct. It does not link playback or sine. The wiring that
applies the struct is the straight-line code in `hw_untested/main.cpp`.

`bootloader_step` is also pure. The BSP operations it is written against are
`stepper_stop`, `stepper_stopped`, `drivers_enable`, and
`request_bootloader_reset`. One poll:

1. If any axis is not stopped, call `stepper_stop` for those still moving. Do not call `drivers_enable` or `request_bootloader_reset`.
2. If every axis reports stopped, call `drivers_enable(false)` and then `request_bootloader_reset()` in that same poll. Hardware does not come back from the reset, so the two calls cannot be split across polls. The stub returns from both, and the test checks that enable was recorded before the reset.

The test feeds `stepper_stopped == false` for several polls and sees no
disable and no reset. The watchdog write stays inside the hardware
`request_bootloader_reset`. The host never resets.

## 9. Order of work

These are review checkpoints on the working tree, not permission to commit.
Commit only when the user asks. Do not run `pio run -t upload`, `picotool`,
or any flash or reset.

`pio run -d rp2040` with no upload target is allowed from step 1 onward. It
is a compile check of the firmware link, including `homing_core`. It is not
evidence of coverage.

Each step builds `./build/motion_core_tests` to exit 0 before the next step.
Step 5 is the first step that adds the coverage script; from then on the script
is the bar.

1. Make `evaluate`’s declaration and definition the same 8-parameter function. Delete `SgState`, `sgReset`, `sgPush`, `sgThreshold`, `State::sg`, and `Params::sg_ref_delay_steps` / `sg_factor_q8`. No test calls them. Fix the whitepaper sentence. Do not change homing behaviour.
2. Add `lib/fly_bsp/include/fly_bsp.h` and `tests/fly_bsp_stub.cpp` with the fault model. Tests §3 and the write/read cases. No firmware change yet.
3. Add the SG ring and `sgthrs_decision` plus the tests in §5. No firmware change yet.
4. Move the homing phase, the guard, and the bootloader order onto the BSP. Delete the five DIAG pin reads in §0.3. `hw_untested` holds the current bit-bang, now polling the latch only. The guard and the bootloader step landed. The homing phase did not: that is R1. The DIAG pin reads are gone.
5. Add `tests/fly_coverage.sh` and `doc/host_test_coverage.md`. Close every miss on the gated files, or record a line-level justification that survives review. The script exists and does not yet fail closed: that is R5.
6. Stop only when R1–R7 are done. The evidence is the script’s exit code and `build/fly_coverage.txt`. R8 is not one of these steps. It can land before them. It does not turn the gate green.

## 10. Review failures

A review rejects the change when any of these are true:

- A DIAG pin is read with `gpio_get` or `digitalRead`
- `evaluate` gained `sg` or `sg_valid` parameters
- `SgState`, `sgReset`, `sgPush`, or `sgThreshold` remain
- `cal_start_steps`, `cal_end_steps`, `monitor_sg`, or the bench `home` `[mon]` argument remain
- `MC_HOME_FLAG_MONITOR_SG` or the panel pack path was edited
- A `lib/motion_plan` was added, or sine `float` math was rewritten
- The bench parser lives in `hw_untested`, or `lib/bench_core` calls `Serial` or the boot ROM
- `guard_on_diag` takes callbacks, or playback/sine/span were added to the BSP
- `drivers_enable` is per axis, or the bootloader disables before every axis reports stopped
- A second threshold formula sits beside `adaptive_sgthrs_free_mean`
- `SGTHRS` is written from the open bucket, from a bucket younger than 1 s, or for a byte change of 1, 2, or 4
- A failed SG read becomes 0 in the ring
- The stub can set a pin level (`stub_diag_edge` and `stub_arm_diag_during_sg_read` are the latch API and stay)
- The BSP exposes a verified write, or the 3-attempt loop lives in `hw_untested`
- The stub calls `tmc_uart_bits` or exposes a byte buffer
- `sgthrs_decision` runs more than once for a single `sg_ring_roll` call
- Guard or bootloader policy lives outside `lib/fly_safety`
- The `GCONF` mask readback lives outside `tmc_regs::write_gconf`
- `applyConfig` and `write_verified` both still decide retries
- Register formulas were added to `tmc_uart_bits`
- A `.cpp` remains directly under `rp2040/src/` rather than under `hw_untested/`
- Policy code includes Arduino, the Pico SDK, or FastAccelStepper
- A decision branch lives in `hw_untested`
- The coverage script is missing, or a gated file is under 100 % with no line-level entry
- The panel, the web app, or a non-Fly lib was edited
- A board was flashed
- The ring comment or a test uses 78 mm/s or a 125.7 mm circumference
- A PWM UART, or a UART transmitter on GPIO9, was added
- R8 changed the baud, edited `bb_tx_read`, or taught the stub to paint samples

## 11. Not this change

Recorded so they are not mistaken for part of the gate and not deleted as
forgotten:

- `HOME_SETTLE_MS` and `settle_ms` are still 10 s. The 1 s SG delay is a different constant.
- Retract geometry in the firmware comments is still r = 50 mm, b = 60 mm.
- The bootloader and guard fixes of §8 are in this change. Cosmetic bench text is not, except removing the DIAG pin reads.
- `printDriver` / `command_status` do not print the microstep shadow. `microsteps()` already tracks it. A later bench change can print it.
- `mc_bus_load_percent_with_overhead` still adds the fixed SYNC/ACK/stuffing estimate. The per-group miss report is not in that formula yet (`motion_core.h` says so).
- There is no CAL frame. Drum circumference is `MC_PARAM_DRUM`. Span is the span report. Do not invent a CAL frame.
- Panel UI, fleet home buttons, and the stress script stay as they are.
