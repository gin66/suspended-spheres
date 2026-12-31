# Motion streaming — host TDD plan

> Test-first work that needs no Fly-Micro4, motor, transceiver, CAN adapter,
> or logic analyser. The contracts are `motion_streaming_whitepaper.md` and
> `Fly_Micro4_addressing.md`. Bench work stays in the whitepaper §5.9 and
> roadmap W0, W2–W4.
>
> Write one failing test, then the smallest code that makes it pass. Do not
> implement a phase ahead of its tests. Numbers below are the assertions;
> the derivations stay in the whitepaper.
>
> **Read first:** `motion_streaming_whitepaper.md` and `Fly_Micro4_addressing.md`.
> This file is the test list. Those two are the protocol. The decisions in §0.1
> are closed; do not reopen them in the host implementation.

---

## 0.1 Closed decisions

**Language and build.** C++17. The host harness is CMake (3.16 or newer) and
produces one executable, `motion_core_tests`. Firmware later uses PlatformIO
on the same sources. No Bazel, no fetched test framework.

**Assertions.** One `ASSERT(cond)` macro in the test directory. A failure
prints the file, the line, and the expression, then returns a non-zero status
from `main`. Catch2 and GoogleTest are not dependencies.

**WASM.** Emscripten, as in the whitepaper §6.8 (`emcc -std=c++17`). Phase 12
compiles the same sources and compares bytes with the native binary. Node
runs the WASM side. This phase is last.

**Clock.** Tests never sleep and never read the operating-system clock. The
node clock is production code: `show_node_sync` measures the master offset
from a sync frame and `mc_sync_time_unwrap` rebuilds the 64-bit timeline.
A test passes `local_us` (the node's free-running 1 MHz clock) explicitly and
reads `show_node_master_us`. There is no test clock type:

```cpp
int  show_node_sync(show_node_t *node, const mc_sync_t *sync, int64_t local_us);
int64_t show_node_master_us(const show_node_t *node, int64_t local_us);
```

A test that models a crystal offset computes
`local_us = master_us + master_us · ppm / 1 000 000` before calling the node.
The sync timeout is
`SHOW_SYNC_TIMEOUT_US`, enforced inside `show_node_tick`; a test checks it by
advancing `local_us`, not by modelling a clock. The former
`tests/playback_clock.h` reimplemented this and only tested itself, so it is
gone.

The file watcher does not own a clock. Its calls take `now_us` from the
test: `on_change(now_us, bytes)` and `poll(now_us)`. The debounce interval
is 50 ms.

**Layouts.** Assert the tables that already exist. Do not restate them here.

- Sync frame, 1 Hz status frame, and the version-1 `.anim.json` schema,
  including `patterns/golden_sine.anim.json`: whitepaper §4.5 and §6.9.
- `ASK`, `DISC`, and `ASSIGN`: `Fly_Micro4_addressing.md` §3. The board ID
  is volatile. The host map `(uuid, axis) → position` is not on the wire.
  The checks below lock the 6-byte UUID and the motor field
  `board_id × 4 + axis` with field 63 skipped for Katapult.
- The other clean cadences and the violation case are built in the test from
  that golden, as §6.9 describes.
- `tests/fixtures/write_sine.py` is the generator in A8. The checker never
  runs it.

## 0.2 First implementation slice

As of 2026-11-03 the first session (harness + units) has been started in the
repository: the shared core lives in `lib/motion_core/`, the host harness in
`tests/`, and the firmware-only scaffold in `rp2040/` carries a PlatformIO
`[env:rpipico]`. The `patterns/golden_sine.anim.json` file and the Python
fixture are now in the tree; the fifth-slice note below records the current
state. Leave `boards/`, `LICENSE`, and the EasyEDA project unchanged.

This plan is ready to implement. The first session covers §1 and §2 only,
in that order:

1. Read `motion_streaming_whitepaper.md` and `Fly_Micro4_addressing.md`.
2. Add the shared core `lib/motion_core/` (with `include/` and `src/`), the
   C++17 CMake target `motion_core_tests` in `tests/`, and the `ASSERT` macro
   from §0.1. `rp2040/` stays firmware-only and gets the PlatformIO target later.
3. Write H1–H4, then U1–U8. One failing test, then the code that passes it.

That session stops there. It does not add the node playback tests, the
identifier tests (§3), the frame codecs beyond the endian check in U7, the
golden file, the Python fixture, or the WASM build.

**Progress note (2026-11-03, sixth slice).** §1–§12 are implemented and
passing. The identifier rules match the volatile board-ID model:
motor fields 0–119, board IDs 0–29, board 31 for all boards, and `ASK` /
`DISC` / `ASSIGN`. P4–P8 lock the sync, status and discovery payloads.
The node playback tests in `tests/test_node.cpp` drive the production
`show_core` / `motion_core` code for N1–N14, and `tests/test_commission.cpp`
drives the production `panel_core` config/allocator and `can_core` classifier
for M1–M7. Pattern parse, bake, limits, report, `.hbp` export and live
file state live in `lib/pattern_core/` and are exercised by
`tests/test_pattern.cpp` and `tests/test_live.cpp`. Native/WASM parity (§12)
also passes with Emscripten 6.0.13: `tests/wasm_parity.sh` compares the
native and Node/WASM transcripts byte for byte. The browser viewer imports
the generated module, so built-in shows and loaded files both evaluate
through `pc::evaluate`.

Later byte layouts are the Markdown tables in the whitepaper §4.5 and in
`Fly_Micro4_addressing.md` §3. There is no separate schema file. A test
copies those offsets.

The node's clock correction is production code. `show_node_sync` derives the
master offset and rate correction from the sync arrival; it follows the
integer rules in the whitepaper §4.9. A test supplies the node's `local_us`
explicitly (a +35 ppm crystal is `local_us = master_us + master_us · 35 /
1 000 000`) and reads `show_node_master_us`. There is no test clock type;
`tests/test_node.cpp` (N6, N7), `tests/test_show.cpp` (S9, S11, S19) and
`tests/test_system.cpp` (SYS1) exercise the production path.

---

## 0. Rules for this list

- The shared core is C++ with the integer types in the whitepaper §5.4.
  Host tests and the WASM build call that core. The renderer may use
  floating point; the core may not.
- Timed tests pass explicit `local_us` values as §0.1 describes and keep an
  in-memory frame log.
  No PIO, no can2040, no GPIO, no serial port, no operating-system clock.
- The host executable and the `ASSERT` macro are §0.1.
- Tests live in the host harness (`tests/`), not inside the shared core, as in
  the whitepaper §5.10. They run on the development machine.
- Payload bytes and the animation schema are the whitepaper and the
  addressing note. A test that needs a different layout is a documentation
  change first.
- Items marked **property** generate many inputs from one rule. I10 and B7
  are exhaustive loops over their small domains. C10 and N14 use one
  xorshift32 seed, `0x12345678`, and print that seed with the failing input.
  No clock is used as a seed, and no property-test library is added.

**Out of this list** (needs hardware or a scope): PIO block ownership,
can2040 on the wire, termination and grounding, USB-CAN adapter throughput,
StallGuard thresholds, DIAG pins, real flash unique-ID, step-pulse timing
against a logic analyser, homing repeatability, acoustic noise, PSU and
thermals.

---

## 1. Harness

- [x] **H1** The host target builds the core and the tests with no Pico SDK,
  no PIO headers, and no CAN socket. The test binary exits 0 when every
  assertion holds.
- [x] **H2** A compile-time check fails if `TICKS_PER_S` is not 16 000 000,
  `MIN_CMD_TICKS` is not 3 200, or the per-chunk step limit is not 128.
  These are the `FasTimed` limits from §5.3, copied as constants the host
  can see.
- [x] **H3** A source check fails if the core directory contains a `float`
  or `double` type. Conversion to floating point is allowed only in the
  renderer and in test printers.
- [x] **H4** The public C ABI in §6.3 (`mc_trajectory_push`, `mc_eval`,
  `mc_step_chunk`, `mc_pack_frame`, `mc_unpack_frame`) links from a C
  caller. Names and integer widths match the header.

---

## 2. Units and quantization

Whitepaper §3.2, §4.2, Appendix A.

- [x] **U1** Code 0 converts to 0 µm. Code 65 535 converts to 2 000 000 µm.
- [x] **U2** Conversion uses `code × 2 000 000 / 65 535` in integer
  arithmetic. A test that instead multiplies by 0.0305 mm diverges from
  the integer result across the travel; the core matches the integer form.
- [x] **U3** `code = round(z / 2 000 mm × 65 535)` round-trips every code
  in `0 … 65 535` back to itself.
- [x] **U4** One code step is 30.5 µm at 2 m, which is below the 50 µm
  visual limit (`FR-MOT-002`) and below the 39.3 µm microstep.
- [x] **U5** Speed unit is 0.04 mm/s, signed 16-bit. +32 767 encodes
  +1 310.68 mm/s. −32 768 is the negative rail. 1.2 m/s encodes as 30 000.
  A value past ±1 310 mm/s is rejected, not wrapped.
- [x] **U6** A 0.02 mm/s LSB does not cover 1.2 m/s (the core's speed unit
  is 0.04 mm/s). This locks the §3.2 recommendation.
- [x] **U7** Positions and speeds in a frame are little-endian.
- [x] **U8** Position domain in the core is `0 … 2 500 000` µm. A sample
  outside `0 … 2 000 000` µm is out of the wire range (§4.2).

---

## 3. 11-bit identifiers

`Fly_Micro4_addressing.md` §2 and §4.

- [x] **I1** Bit 10 splits the 11-bit space: `1` = motion (`field << 3 |
  window`), `0` = control (`type << 6 | board << 1`). `id` is in
  `0 … 0x7FF`; a value above 0x7FF is rejected. There is no 29-bit encoder.
- [x] **I2** Type 0 carries a motor field in `0 … 62` and `64 … 120`.
  Motor 0 is legal. Type 1 is reserved and rejected. Field 63 (Katapult
  `0x3F0`) and fields `121 … 127` are rejected.
- [x] **I3** Type 2 (sync) requires field 0.
- [x] **I4** Types 3–6 carry a board ID in `0 … 29`, or 31 for every board.
  Board 30 is rejected and board 0 is board 0. Type 7 is reserved.
- [x] **I5** Types 8 (`DISC`) and 11 (`ASK`) require field 0. Type 10
  (`ASSIGN`) carries the new board ID in the field. Type 9 is rejected.
- [x] **I6** Types 12 (`VERSION_REQ`) and 13 (`VERSION_RSP`) carry a board
  ID in `0 … 29`, or 127 for the request. Fields `30 … 126` are rejected.
  Types 14–15 are rejected.
- [x] **I7** Motor 5 / type 0 and board 5 / type 3 produce different
  identifiers. The decoder reports a motor for type 0 and a board for
  types 3–7. Type 9 is rejected (I5).
- [x] **I8** The field map skips 63. `mc_board_first_motor` and
  `mc_board_owns_motor` keep the old `board × 4 + axis` grouping for the
  CAN-ID budget and the release identity check; motion no longer uses it.
  Board 15 maps to 60, 61, 62 and 64; the field map itself is position
  0–119 with 63 skipped.
- [x] **I9** A board accepts board-addressed frames for board *b*, field
  127 on types 3–7, and field 0 on types 2, 8 and 11. Type-0 motion is
  position-addressed: the node accepts only the four fields from its
  `POSMAP` (`mc_posmap_motor`, S1 and S6). Any other motion frame is
  discarded in the CAN IRQ before the payload is parsed.
- [x] **I10** **Property.** For every valid position field (type 0), at
  most one configured motor accepts the frame; field 63 is accepted by
  none. The legacy board grouping still assigns exactly one board per
  field for the release check.

---

## 4. Payloads

Whitepaper §4.2, §4.3, §4.5. Addressing §3.

- [x] **P1** A type-0 motion payload is exactly 8 bytes: one unsigned
  16-bit position and three signed 16-bit coefficients (`p0, v0, a0, j`),
  little-endian. Pack and unpack are inverses, including negative
  coefficients.
- [x] **P2** Type 1 is reserved; pack and unpack reject it. The retired
  `N=3` / `N=4` sample layouts are not motion frames.
- [x] **P3** A payload shorter or longer than 8 bytes is rejected.
- [x] **P4** The sync frame matches the whitepaper §4.5 byte table. A sync
  ID is field 0, type 2. After `t_us_low` wraps, the reconstructed `int64`
  time gains `2^32` µs.
- [x] **P5** The 1 Hz status frame (also sent immediately on a state or
  fault change) matches the whitepaper §4.5 byte table. It carries no
  position and no velocity.
- [x] **P6** Command, home, and parameter frames are types 4, 5, and 6.
  A motion decoder ignores them. Homing bytes are not part of the motion
  sample buffer.
- [x] **P7** `DISC` and `ASSIGN` payloads carry the 6-byte UUID followed by
  two zero bytes. `ASK` is 8 zero bytes.
- [x] **P8** `ASSIGN` is one frame, type 10, field = board ID 0–29, payload
  = the UUID plus two zero bytes. The board stores that field only when the
  first six bytes match its own UUID and the last two are zero. A second
  frame is not required.
- [x] **P9** The per-node alternate (four 16-bit positions, one frame per
  node) packs and unpacks. A flag on the unpacked frame says it is not the
  per-motor baseline.
- [x] **P10** `mc_pack_frame` / `mc_unpack_frame` follow P1 and P2 for the
  motion variants in §6.3.
- [x] **P11** `VERSION_REQ` is 8 zero bytes. `VERSION_RSP` carries
  `major, minor, patch, flags, build_u32` in the whitepaper §4.5 layout,
  little-endian; pack and unpack are inverses.
- [x] **P12** The type-14 `HEALTH` payload is exactly 8 bytes: signed MCU
  temperature, `OTPW`/`OT` driver masks, DIAG mask, optional NTC
  temperatures, validity mask and sequence counter. Pack and unpack are
  inverses; board 31 is not a valid health identifier.
- [x] **P13** The type-4 `COMMAND` payload is exactly 8 bytes:
  action, axis mask, `distance_mm`, `speed_mm_s`, sequence. Action `0x7F`
  is the re-identify broadcast (board 31); pack and unpack accept it.
  Unknown actions and mask bits above 3 are rejected.
- [x] **P14** The type-5 `HOME` payload is exactly 8 bytes and its legacy
  form carries only the axis mask; bits above 3 are rejected.
- [x] **P15** The extended `HOME` packs mode, direction and search cap and
  round trips; a zero mask, a bad mode/direction and an out-of-range axis are
  rejected. The type-1 `SPAN_REPORT` packs axis, status, turns × 100 and the
  commanded position at the second accept.
- [x] **P16** Action 5 (`MOVE_TO`) carries an absolute target in
  `distance_mm`, accepts one board ID (127 is not a broadcast), and round
  trips through `mc_pack_command` / `mc_unpack_command`.
- [x] **S20** `show_hbp_position_range` / `show_hbp_fits_span` reject the
  1 m-centred golden take for the 10…1010 mm span while accepting it for the
  0…2000 mm wire range; the regenerated 500 mm SD take fits 10…1010 mm.
- [x] **T11** The show start converts the homed backoff to the HBP absolute
  target with the per-axis up sign and produces a 2 s triangular profile.

---

## 5. Bus budget and send-ahead

Whitepaper §3.3, §4.6, Appendix A. The test calls one function. The
expected column is the whitepaper table, so a changed bit-stuffing
assumption fails here.

- [x] **B1** Frame cost is 130 bits at 1 Mbit/s (130 µs). Ceiling is
  7 700 frames/s.
- [x] **B2** Motion frames/s = `120 / (N·Δt)` for `Δt` in seconds.

  | `N` | `Δt` | Frames/s | Load |
  |-----|------|----------|------|
  | 3 | 10 ms | 4 000 | 52 % |
  | 3 | 11 ms | 3 636 | 47 % |
  | 3 | 15 ms | 2 667 | 35 % |
  | 4 | 10 ms | 3 000 | 39 % |
  | 4 | 11 ms | 2 727 | 35 % |
  | 4 | 15 ms | 2 000 | 26 % |

- [x] **B3** Adding a 50 Hz sync and 30 × 1 Hz status (80 frames/s)
  raises those loads to 53, 48, 36, 40, 36, and 27 %.
- [x] **B4** A 10 ms *message* period (12 000 frames/s) is 156 % and is
  reported as over budget. The limit used by the pattern checker is 60 %.
- [x] **B5** 120 motion frames occupy 15.6 ms of bus time.
- [x] **B6** The scheduler starts a window 15–20 ms before the nominal `T`
  and finishes before `T+Δt`. A plan that starts at `T` fails the test.
- [x] **B7** **Property.** Load scales as `1/(N·Δt)` for `Δt` in
  {10, 11, 15} ms and `N` in {3, 4}. Frame count does not change when the
  step rate or the microstep setting changes (`FR-ARCH-002`).
- [x] **B8** `Δt` and `N` applied while a segment is in flight are
  rejected. The same change at a pattern boundary is accepted (§4.2).

---

## 6. Playback polynomial

Whitepaper §4.2 and §4.7. The node evaluates coefficients. It does not fit
samples. The four-field frame replaced the retired sample packer in
`lib/motion_core` in this slice.

- [x] **C1** `mc_eval` of `p0, v0=0, a0=0, j=0` returns `p0` at every `τ`
  inside the segment, in micrometres.
- [x] **C2** Constant speed: `a0 = 0`, `j = 0`. At `τ` the result is
  `p0 + v0·τ`, using the Horner order in §4.7. One speed LSB over 30 ms
  moves 1.2 µm.
- [x] **C3** Constant acceleration and constant jerk match
  `p + vτ + aτ²/2 + jτ³/6` at `τ = 0`, at 2 ms, and at `Tseg`. The test
  computes that polynomial with the same divide-before-multiply order, in
  `int64_t`.
- [x] **C4** A second call at the same `τ` returns the same micrometres.
  A different step-counter value does not change the result.
- [x] **C5** One message is a complete segment. No previous message is
  consulted. Type 1 is rejected.
- [x] **C6** While playing, the next `p0` and `v0` must match the previous
  segment's end position and end speed within one LSB. A larger position
  gap holds and faults.
- [x] **C7** After a hold, a segment whose `p0` matches the held position
  within one position code is accepted.
- [x] **C8** A segment whose acceleration at either endpoint is below
  −9.81 m/s² is rejected. The stored position is unchanged.
- [x] **C9** `p(Tseg)` outside 0–2 000 000 µm is rejected.
- [x] **C10** **Property.** 100 random int16 coefficient sets, seed
  `0x12345678`. Each accepted segment matches the independent Horner
  implementation at 20 times. No `float` in either implementation.

---

## 7. Steps and chunks

Whitepaper §4.7, §5.3, §5.4, Appendix A.

- [x] **S1** The Q16.16 steps/mm constant represents
  `3200 / (π × 40 mm) = 25.4648 steps/mm`. Full-scale 2 000 mm converts
  to a step count within 1 step of `round(2 000 × 25.4648)`.
  Microstepping is TBD; this constant is the 1/16 worked case until the
  count is chosen.
- [x] **S2** A fractional-step accumulator is kept per axis. Summing chunk
  deltas across 2 000 mm equals the net step count from S1. Rounding each
  chunk on its own is the failing control: that sum drifts by more than
  one step.
- [x] **S3** At 1.2 m/s a 2 ms chunk is 61 steps. At 0.6 m/s it is 31
  steps. Both are inside `[-128, +128]`.
- [x] **S4** A requested 5 ms chunk at 1.2 m/s (153 steps) is rejected.
  A 10 ms chunk (306 steps) is rejected. A 2 ms chunk is accepted.
- [x] **S5** A 2 ms chunk at 16 MHz is 32 000 ticks. Ticks lie in
  `[3 200, 65 535]`. A chunk shorter than 200 µs is rejected.
- [x] **S6** For `Δt` of 11 ms and 15 ms, chunk boundaries stay on the
  2 ms grid. The evaluator is queried at those boundaries, not at `Δt`.
- [x] **S7** Four axes in one timed chunk share one tick count. A reversal
  on axis 0 does not change the step delta of axes 1–3.
- [x] **S8** `mc_step_chunk` returns per-axis steps and the tick count for
  a 2 ms boundary. Steps match S3 for a constant-speed segment.
- [x] **S9** An underrun flag, once set by the simulated feeder, stays set
  until an explicit clear and is reported as a fault.
- [x] **S10** The chunk feeder's host double is a queue of `(steps, ticks)`
  with the §5.3 horizon of 8. `add` returns rejected when the horizon is
  full; after `pump` frees a slot, `add` succeeds. This double is not
  `FasTimed` and does not touch PIO. A later test may compare it with
  `FasTimed` on the host if that library links without a Pico; that
  comparison is optional and is not the gate.

---

## 8. Node playback

Whitepaper §4.8, §4.9, §5.5, and §12.1 for the show path that carries the
same segments. The tests run production code only: `lib/show_core`
(`show_node_*`) over the `lib/motion_core` trajectory (`mc_trajectory_push`,
`mc_eval`, `mc_step_chunk`) plus `lib/fly_precaution` for the stop/fault policy.
`tests/test_node.cpp` passes explicit `local_us` values, so there is no host
node model and no test clock type. The former `tests/node_sim.h` (a
two-segment queue, a receive ring and a deceleration ramp that production
does not contain) has been deleted; it tested itself, not the shipped node.
`[~]` means the host test covers the production part and the item names the
open part; `[ ]` means hardware-only, with the host-runnable part named.

- [x] **N1** In the normal case the node keeps the active and the next
  segment and evaluates on the sync timeline, not on the arrival time.
  The previous segment is consulted only for the join check (C6). The
  host test feeds a frame 20 ms early, gets no chunk before `T`, and
  matches a pending frame by tag rather than by arrival order.
- [x] **N2** A missing segment: at the end of the active segment the axis
  decelerates to rest within the configured acceleration and then holds.
  It does not jump. At 1.2 m/s the jump that must not happen is 36 mm
  over a 30 ms gap and 72 mm over a 60 ms gap. `show_node_tick` reports
  `MC_STATUS_FAULT_UNDERRUN` and never extrapolates; `lib/playback::fail()`
  requests the driver's decelerating stop with `mc_stop_decel_steps_s2`
  (the shared 1.5 m/s² cap) and keeps the position. The host test covers
  the report and the no-jump hold; the ramp itself is the driver's stopMove
  and is bench-verified with T-SMOOTH-001.
- [x] **N3** The next absolute segment after a gap becomes the new anchor.
  Position error does not accumulate across the gap: a reset plus an
  absolute frame seeds the step counter from the new `p0`.
- [x] **N4** If the following segment is still absent when the queue
  empties, the axis decelerates along its last velocity within the
  acceleration limit, holds, and raises a fault. The host test covers the
  hold, the report (`UNDERRUN`, no step on any later poll) and the decel
  request from `playback::fail()`; the ramp is the driver's stopMove
  (T-SMOOTH-001).
- [x] **N5** A segment whose `p0` or `p(Tseg)` is outside `0 … 2 000 mm`
  is rejected. The axis holds and raises a fault. The stored position is
  unchanged. `show_node_tick` maps the rejected `mc_trajectory_push` to
  `MC_STATUS_FAULT_FOLLOWING`; the core records `MC_FAULT_RANGE`.
- [x] **N6** While sync frames arrive every 20–100 ms, a 35 ppm clock
  error (0.7 µs per 20 ms, 3.5 µs per 100 ms) stays under 1 ms
  (`FR-SYNC-001`). The corrector changes the rate. It does not add a
  position step. The host test also requires `windows × window_ms / 2`
  chunks in total and a zero step total on a constant-position take.
- [x] **N7** After the sync timeout the node holds. Free-running without
  a timeout fails the test. Exactly `SHOW_SYNC_TIMEOUT_US` is still
  accepted; one microsecond more faults. A finished show is not a fault.
- [x] **N8** A CAN fault or a segment timeout decelerates to rest, holds,
  and reports. The hardwired E-stop is a separate input; a type-7 CAN
  frame does not clear it. **Host coverage:** the production stop/fault
  policy is `fly_precaution::guard_on_diag` (only a stepping axis is aborted,
  its home reference is invalidated, the generators stop, the node
  faults), and type 7 is a reserved identifier that `mc_id_valid` rejects,
  so no CAN frame can reach a fault handler. A lost frame/master uses the
  decelerating stop path from N2. The E-stop itself is a board input.
- [ ] **N9** The receive ring stores bytes and a timestamp. Parsing runs
  in the motion task. **Hardware-only:** the ring and its timestamp are
  the can2040 IRQ path in `rp2040/`. The only host-runnable production
  part is the receive policy `can_core::classify` (an owned motion frame
  is queued without being parsed), covered by CC6 in
  `tests/test_can_core.cpp`. No host test remains for the ring itself.
- [x] **N10** A frame for another board's motor never updates this
  board's segment buffer (I9, applied to the live node). The node filters
  on the POSMAP; a foreign position's `p0` never becomes a command.
- [~] **N11** A following-error injected on the step counter raises a
  fault and leaves the evaluated curve unchanged (C9). **Open:** the
  shared core has no step-counter following-error input; `fly_node`
  reports `following_error = 0`. The host test covers the closest
  production fault: a rejected join raises `MC_STATUS_FAULT_FOLLOWING`
  and the curve is held at the last good end without a jump.
- [x] **N12** One board at fault does not change the segment buffers of
  a second simulated board (`NFR-REL-003`). The node's pending ring,
  active flags and fault are per instance and are tested that way. The
  trajectory core is one process-global four-axis set (see SYS1), so
  cross-board motion isolation is a firmware property (one MCU per board),
  not something one host process can run.
- [x] **N13** When the simulated master stops sending, each board
  decelerates within its limit and keeps its step position. The test does
  not require a re-home (`NFR-REL-006`). A simulated reset requires a new
  segment before motion. The host test covers the position retention (no
  chunk and no step after the stop), the POSMAP surviving
  `show_node_reset`, the absolute `p0` reseeding the step counter, and the
  decel request on sync loss; the ramp is the driver's stopMove.
- [x] **N14** **Property.** Across 1 000 random dropouts of a single
  motor's frame, position stays continuous and inside the travel, and
  the following good segment restores the absolute `p0`. Every chunk is
  inside `MC_MAX_STEPS_PER_CHUNK`; a dropped frame faults instead of
  extrapolating.

---

## 9. Commissioning logic

Addressing §1–§3. No flash chip: the test supplies an 8-byte ID and derives the 6-byte UUID from it.

- [x] **M1** The host table is `(uuid, axis 0–3) → position 0–119`,
  plus `uuid → board_id`. Lookup of 30 entries is exact. The board
  under test has no position value.
- [x] **M2** A repeated advertisement of a known UUID is assigned the
  same board ID. A second board claiming that board ID is not given it.
- [x] **M3** A board with no board ID answers `ASK` with one `DISC`. A
  board that already has a board ID stays silent.
- [x] **M4** The advertise delay is `1 ms × (UUID byte 0 mod 10)`,
  measured from the `ASK`. The same UUID always waits the same
  amount, and the wait is under 10 ms. The `DISC` identifier is field 0,
  type 8.
- [x] **M5** `ASSIGN` is the single frame in P8. After a matching payload
  the board's stored board ID equals the CAN field, and the next `ASK`
  draws no `DISC` from that board.
- [x] **M6** Clearing the board's RAM ID makes it unidentified. The next
  `ASK` produces a `DISC`, and the master assigns the board ID already
  stored for that UUID. The host position map is unchanged.
- [x] **M7** The master sends `ASK` every 5 s, including while a pattern
  is playing. Identified boards still do not answer. An `ASK` that
  receives no `DISC` ends the startup loop.

---

## 10. Pattern bake, limits, report, export

Whitepaper §6.4, §6.6, §6.9. Headless. No browser.

- [x] **A1** `.anim.json` version 1 matches the whitepaper §6.9.
  A file missing `version`, `grid`, `dt_ms`, `n`, `duration_ms`, `tier`, or
  `layers` fails parse. The parser accepts grids `[10, 10]` and `[10, 12]`.
  A non-integer numeric field fails parse.
- [x] **A2** The same `.anim.json` bakes to the same sample bytes on two
  runs. A one-bit change in a layer parameter changes the bytes.
- [x] **A3** Layers that bake and pass a slow take: keyframes, sine,
  travelling wave, interference of two waves, spiral, ripple, cascade,
  and a seeded random walk. The seeded walk repeats for a repeated seed.
- [x] **A4** A group (row, column, ring, checkerboard, mask) applies a
  parameter to those balls only. Balls outside the group stay at the
  base layer.
- [x] **A5** The limit checker writes `.report.json` with one entry per
  violation: ball, time, limit name, measured value, allowed value.
  An empty `violations` array is the export gate.

  | Case | Expected |
  |------|----------|
  | Position outside 0–2000 mm | violation, no clamp |
  | Peak speed above the selected tier | violation |
  | Ordinary take above 0.3 m/s when the file selects the ordinary tier | violation |
  | Nominal tier peak inside 0.44–0.59 m/s and acceleration inside 1.0–1.5 m/s² | clean |
  | Optional tier peak inside 0.8–1.3 m/s and acceleration inside 2–4 m/s² | clean |
  | Downward acceleration ≥ 9.81 m/s² | violation (`FR-MOT-012`) |
  | Two positions at the same time that differ | violation (`FR-PAT-008`) |
  | A blend of about 1 s between two continuous takes | clean |
  | `Δt` / `N` that push the bus to or above 60 % | violation (B4) |
  | A 2 ms chunk that would exceed 128 steps | violation (S4) |

- [x] **A6** `.hbp` is written only when `violations` is empty. It is one
  self-describing **HBP2** playback file: a JSON header (grid, cadence,
  window, codec, calibration, SHA-256), a block table, and precomputed
  8-byte wire frames in window-major order. Each block has a CRC32. A dirty
  report leaves no new file and does not touch the previous file.
- [x] **A7** Reading HBP2 returns the wire frames and metadata. Consecutive
  frames join within one LSB: `p0` and `v0` match the previous frame
  evaluated at the window end. Evaluating a frame with
  `mc_segment_eval_um` reproduces the window-end trajectory sample within
  one wire code.
  Packing a frame with P1 and unpacking it returns the same four fields.
- [x] **A8** `tests/fixtures/write_sine.py` writes a version-1 `.anim.json`.
  The test process may run that script. The checker accepts the JSON it
  wrote. The checker returns a parse error when its input path ends in
  `.py`.
- [x] **A9** A 120-ball sine inside the ordinary tier bakes clean, stays
  inside the travel, and stays under 60 % bus load at the file's `Δt`
  and `N`.
- [x] **A10** Wire-fidelity samples differ from the ideal curve by at most
  half a code step (15.3 µm). Step-fidelity samples lie on the microstep
  grid of 39.3 µm. Both are functions of the same core.

---

## 11. Live file state

Whitepaper §6.9. A temp directory and a fake clock. No window, no WebGL.

- [x] **L1** A content change of `.anim.json`, after the debounce interval,
  replaces the trajectory. Two writes inside the debounce window cause
  one bake.
- [x] **L2** The playhead, the selected ball, and the camera pose are
  unchanged by a reload. Samples from the current time forward come from
  the new bake. Time is not reset to 0.
- [x] **L3** A file that does not parse keeps the last good trajectory.
  The report gains a parse error and keeps the previous violations.
- [x] **L4** Changing `Δt` or `N` in the file rebakes the whole take from
  the start of the file. The in-flight-segment rule (B8) still applies
  to a playing node; the file change is a new take, not a mid-segment edit.
- [x] **L5** Export and the simulated CAN playback entry point stay
  disabled while `violations` is non-empty, and become enabled on the
  next clean report.
- [x] **L6** A watcher that is shown a `.hbp` write does not treat it as
  an authoring change. Only `.anim.json` is the watched source.

---

## 12. Native and WASM parity

Whitepaper §6.3, §6.7. Still no board.

> **Status (2026-11-03).** W1–W3 pass with Emscripten 6.0.13. The same
> `motion_core` and `pattern_core` sources build natively and with `em++`;
> `tests/wasm_parity.sh` runs `patterns/golden_sine.anim.json` through both and
> compares samples, chunks, packed frames and the report byte for byte.

- [x] **W1** The same core sources compile with Emscripten (`-std=c++17`).
  A host driver calls the native binary and the WASM binary (via Node)
  with `patterns/golden_sine.anim.json` from the whitepaper §6.9.
- [x] **W2** Sample bytes, chunk bytes, packed CAN frames, and the report
  JSON match bit for bit between the two builds.
- [x] **W3** The golden file is checked in. A change to interpolation,
  units, or chunking that is intentional updates the golden in the same
  change; an unintentional change fails W2.

---

## 12.1 Show path: HBP2 view, position plan and node chunks

`lib/show_core/` is the shared show path: the HBP2 view, the per-window wire
plan and the node state machine. It has no SD, CAN driver or LVGL. The host
tests are `tests/test_show.cpp`.

- [x] **S1** A `POSMAP` frame packs and unpacks four positions; duplicate
  assigned positions and values above 119 are rejected. Position 63 maps to
  field 64, so `0x3F0` stays free.
- [x] **S2** A synthetic HBP2 file parses; a single flipped body byte fails
  the block CRC.
- [x] **S3** The checked-in `sd/animations/golden_sine.hbp` parses as
  10 × 12, 34 windows and 4080 frames, and `sd/animations/sine_60s.hbp`
  parses as 10 × 12, 2000 windows and 240 000 frames (32 block CRCs).
- [x] **S4** One window is one sync plus one type-0 frame per position;
  the sync carries `T`, `Δt`, `N` and the sequence, and position 63 uses
  `0x400`.
- [x] **S5** A node fed two windows produces 15 chunks per window and the
  sum of the step deltas equals the commanded per-window movement.
- [x] **S6** A node with positions `{0, 2}` accepts those two fields and
  ignores position 1.
- [x] **S7** A take whose last window ends at a different position or speed
  is not loopable; a constant-position take is.
- [x] **S8** The real `golden_sine.hbp` is planned window by window and fed
  to a node that owns positions 0–3: 34 windows, 510 chunks, no join fault,
  and the step totals match the commanded per-window movement.  The queue
  stays within 2 ms of the timeline and the first chunk is not queued
  before `T`.
- [x] **S9** A node whose clock runs 35 ppm fast keeps the master-time error
  below 200 µs over 2000 windows (60 s); free-running would be ~2 ms.
- [x] **S10** The HBP2 parser rejects `n > 255`, `dt_ms > 65` and a window
  too short for the 60 % bus budget, and accepts the 30 ms golden geometry.
- [x] **S11** A duplicate or older sync `seq` is dropped; the next one is
  accepted, so `window_start` cannot rewind.
- [x] **S12** The 256-entry pending ring buffers a whole lookahead and a
  further frame reports an underrun.
- [x] **S13** Per-axis steps/mm drives the chunk conversion; a 20 mm drum is
  exactly twice the default and calibration survives `mc_core_reset`.
- [x] **S14** Drum circumference (0.1 mm) maps to Q16.16 steps/mm; 0 returns
  the default and out-of-range values return 0.
- [x] **S15** One `PARAM`/`DRUM` frame carries four 12-bit circumferences and
  round trips; a value above 4095 and a short frame are rejected.
- [x] **S16** One outlier sync moves the offset by at most 2 ms.
- [x] **S17** The 8-byte miss report packs four 8-bit tag masks plus group,
  counter and flags and round trips.
- [x] **S18** `show_miss_finalize` marks motors with an unassigned position
  as received, so a board with fewer than four motors cannot raise a false
  MISS group; a real miss on an assigned axis still sets the flag.
- [x] **S19** A large backward sync sequence jump is a restarted master: the
  node clears the stale pending ring and re-anchors.  A small backward step
  is still treated as a duplicate.

- [x] **SYS1** A virtual-CAN harness (`tests/test_system.cpp`) runs a panel
  driver and a simulated Fly: window W's frames go at `T_W − 1 s`, its sync
  at `T_W − 20 ms`. Each of 30 boards runs the golden take in turn (motion_core
  playback state is a singleton) at −1000…+1000 ppm; board 7 takes a +5 ms
  clock step. No faults, steady-state master-time error < 1.5 ms (the step's
  ~3 ms transient recovers), and the step totals match the carried-remainder
  end point within one step.

**Status (2026-11-27).** S1–S20, P1–P16, T11 and SYS1 pass as part of
`./build/motion_core_tests` (499 tests). The v3 config migration is R6-G3 in
`test_panel_core.cpp`.

**Addenda.** The virtual-CAN harness (`tests/test_virtual_can.cpp`, VC1–VC3)
plays the golden HBP through a virtual bus into one Fly node, records the
stale same-tag resend path, and runs a HOME frame with an explicit direction;
R6-G4 round-trips the per-axis motor direction through the config blob; and
R1.6 pins the crawl back-down (10 mm in 9 s, then the remainder at normal
speed). The current suite is 608 tests.

---

## 13. Suggested order

The list is already in dependency order. The first session is §0.2:
harness (§1) then units (§2), including the new directories and CMake.
After that:

1. Identifiers (§3).
2. Motion payloads P1, P2, P3, P10 (§4) and the bus budget B1–B5, B7 (§5).
3. Playback polynomial C1–C10 (§6) and steps S1–S10 (§7). **Done.**
4. Node playback N1–N14 (§8) and payloads P4–P8 (§4). **Production-covered;
   N2/N4/N8/N11/N13 name the open deceleration and following-error items.**
5. Commissioning M1–M7 (§9). **Done.**
6. Pattern bake (§10) and live file state (§11). **Done.**
7. Native/WASM parity (§12). **Done.**
8. Show path (§12.1). **Done.**

Phase 12 is the host gate named in roadmap W1: golden traces pass, and
the worst-case chunk and tick asserts (S3–S5) pass. W0 and the scope
tests stay on a bench.

---

## 14. Definition of done for the host

- Every box in §1–§12 is checked, or an item is explicitly deferred with
  a one-line reason in this file.
- `N=3` at `Δt` of 10, 11, and 15 ms, and `N=4` at the same three values,
  each have at least one clean golden and one violation golden.
- The core directory still has no `float`, no PIO include, and no CAN
  device open.
- The whitepaper tables cited in B2, B3, S3, and U1–U5 still match the
  tests. If a number changes, the paper and the test change together.

---

## 15. Fly boundary doubles

Whitepaper §5.6.2, §5.7 and §5.8.2 are the contracts. This section does not
restate them. The ordered work that puts the untested firmware under those
contracts is `doc/todo/rp2040-e*.md`, in filename order.

- `tests/fly_bsp_stub.cpp` is the register file, the DIAG latch and the live
  DIAG level from §5.6.2. It is not a motor and not a second homing sequencer.
  Its private model is not part of `fly_bsp.h`: `stub::ops()` returns the one
  instance and a test reaches a level or an edge through `stub::set_diag_level`
  / `stub::diag_edge`, never by assigning a field of `Ops`.
- A FastAccelStepper double may model only the hardware contract in §5.7:
  a position read while a move is active suspends, `forceStopAndNewPosition`
  drops the next move, and `setCurrentPosition` does not. It does not
  reimplement the phase machine.
- A test does not recompute `adjust_sgthrs`, the 10% band, or the span
  margin beside the production function. A missing homing fixture fails the
  test. It is not skipped.
- The window-clear test does not call `diag_clear` itself. The production
  clear does. Deleting that clear fails the test.
- The accept test does not issue its own stop. The production
  `homing_core::applyEffects` does, in the order the effect list names.
  Substituting the decelerating stop or dropping the `diag_take` each fails
  `OVR9`; the rebase value is pinned by `OVR2`, which drives the accept at a
  commanded travel of 1234 and requires the position to be 0.
- `uart_sim` places a reply edge outside two bit-times and inside 64, and
  another outside 64. The width is §5.6.2. An on-time reply alone does not
  pin it.
