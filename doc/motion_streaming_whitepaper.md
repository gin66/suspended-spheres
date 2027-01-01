# Motion Streaming White Paper — Fly-Micro4 (RP2040) + PC Simulation

> **Status: motion data plane, for review.** The node is selected: Mellow
> Fly-Micro4 V1.0 (`controller_analysis.md`). This paper defines the motion
> payload, the RP2040 implementation strategy, and the PC simulation /
> pattern-authoring tool. It is a working document, not a requirement set.
> CAN-ID allocation, node identity and commissioning are in
> `Fly_Micro4_addressing.md` and are not repeated here. Requirements remain in
> `system_requirements.md`; physics remains in `mechanical_analysis.md`.

---

## 1. Executive summary

The selected node is an **RP2040 with 4 × TMC2209 and a CAN 2.0B (classic CAN,
1 Mbit/s) interface implemented in PIO**. That replaces the earlier WiFi
baseline in `controller_analysis.md`. It is a better real-time platform, and
it has a hard bandwidth limit.

**Key findings**

1. **The message rate is `N·Δt` per motor, with `Δt` configurable.** A message
   carries `N` future positions spaced by `Δt` (e.g. 10, 11 or 15 ms), with
   either `N=3` plus the end speed or `N=4` positions. The message period is
   `N·Δt` and the per-motor rate is `1/(N·Δt)`. At 120 motors the bus sees
   `120/(N·Δt)` frames/s:
   `N=3` → 4,000 / 3,636 / 2,667 frames/s at Δt = 10 / 11 / 15 ms
   (**~52 / 47 / 35 %** load); `N=4` → 3,000 / 2,727 / 2,000 frames/s
   (**~39 / 35 / 26 %**). The familiar 30/40 ms cases are `Δt=10 ms`. All fit;
   a 10 ms *message* rate would not (156 %).
2. **The frame carries the cubic, not samples of it.** Four int16 fields —
   position, speed, acceleration, jerk at the start of the segment — are
   exactly 8 B. The segment lasts `N·Δt`. The node evaluates that polynomial.
   It does not fit a Hermite or Catmull-Rom curve, and it does not need the
   previous message to learn the tangent. Position is **16-bit full-range**
   (code 0 = 0 mm, code 65535 = 2000 mm). Speed is **0.04 mm/s** (int16,
   ±1310 mm/s).
3. **Absolute positions, not deltas, are the robust choice.** A lost message
   leaves a bounded gap; the next message's absolute values re-anchor without
   accumulated error, and the node can decelerate/hold and resume cleanly.
   Delta coding is more compact, but a single loss corrupts every later value
   unless a re-anchor protocol is added.
4. **The node should play back a trajectory, not plan one.** The designer tool
   owns the artistic and kinematic profile (including S-curves/jerk limits).
   The node evaluates the streamed polynomial and feeds the step generator.
   Do not use `moveTo()` or the FastAccelStepper ramp at each segment;
   restarting a ramp there plans a new rest-to-rest move instead of playing
   the curve the master already computed.
5. **FastAccelStepper is a good fit at the queue level.** Use its Pico PIO
   driver plus `FasTimed` (multi-axis timed chunks). Do **not** use `FasNAxis`
   for the grid: the balls are independent 1-D axes, not a coordinated
   N-dimensional path. The high-level ramp API is also unsuitable. A custom PIO
   player is unnecessary for 4 axes.
6. **There is a hard RP2040 resource limit.** can2040 uses one PIO block;
   FastAccelStepper claims the other (its full program memory plus one SM per
   axis). That leaves **4 state machines = 4 steppers per board** — exactly the
   Fly-Micro4's 4 drivers. The Fly-Micro4 is fixed at 4 axes; this is the hard
   ceiling for the chosen board.
7. **The RP2040 has no FPU.** Put the interpolation and step conversion in
   integer/fixed-point code. Use the *same* portable C++ core in the firmware,
   in host tests, and compiled to WebAssembly for the simulator. This is the
   cheapest way to guarantee that the designer's preview and the hardware
   replay the same trajectory.
8. **The simulation should be OS-agnostic, and it should be a live view of a file.** A browser app (TypeScript +
   Three.js) with the shared core compiled to WASM runs on macOS, Windows and
   Linux without an installer. It watches an animation-data file and rebakes
   the running preview when that file changes. A small local bridge (Python/Node + `python-can`)
   handles USB-CAN playback. The designer, or an agentic coder, edits the file
   or a Python script that writes it. The viewer does not host a model.

**Recommended baseline**

| Item | Baseline |
|------|----------|
| Node | **Selected:** Mellow Fly-Micro4 V1.0, RP2040, 4 × TMC2209, can2040 |
| CAN | Classic CAN 2.0B, 1 Mbit/s. Two 120 Ω ends: Waveshare CAN jumper and the last Fly-Micro4 with J3 inserted; all other Fly boards leave J3 open (no 120 Ω). R39/R58 stay fitted — no desoldering |
| Sample interval | `Δt` configurable: 10, 11, 15 ms (default 10 ms) |
| Wire format | 1 frame per motor: position, speed, acceleration, jerk at the segment start; message period `N·Δt` |
| Lookahead | One segment of length `N·Δt`. The message carries the whole polynomial |
| Node playback | Integer Horner of that polynomial. No curve fit on the node |
| Step generation | FastAccelStepper Pico PIO + `FasTimed`, 2 ms chunks |
| Microstepping | **TBD.** Figures that quote 25.46 steps/mm or 39.3 µm are the 1/16 worked case at 40 mm |
| Sync | Absolute timeline in a periodic sync frame; 20–100 ms is ample |
| PC tool | Shared C++ core → WASM; live view of an animation file; Three.js 3-D view |
| Authoring | Human or agent edits the animation file, or a Python script that writes it |

The rest of this paper justifies these choices and defines the interfaces.

---

## 2. Scope and constraints

### 2.1 System recap

- 100–120 balls, 10 × 10 or 10 × 12, ~2.0 m usable travel.
- Nominal fast tier 0.44–0.59 m/s; optional short effects up to ~1.2 m/s;
  most choreography is much slower.
- Motion must look smooth and stay synchronized within 1 ms
  (`FR-SYNC-001`). Position quantization at the drum should be ≤ 50 µm
  (`FR-MOT-002`).
- 40 mm drum on the stepper shaft (no gear), 200-step motors.
  Microstepping is **TBD**. The 1/16 worked case is **25.46 steps/mm**,
  **39.3 µm per microstep**, and **30.6 kstep/s** at 1.2 m/s
  (`mechanical_analysis.md` §4).
- 4 axes per Fly-Micro4 → **30 nodes** for 120 balls.

### 2.2 Fly-Micro4 hardware reality

| Item | Consequence |
|------|-------------|
| RP2040, dual Cortex-M0+ @ 133 MHz | **No FPU**; integer/fixed-point hot path |
| No CAN peripheral | can2040 (PIO + CPU) implements **CAN 2.0B**, up to 1 Mbit/s |
| MCP2542 transceiver | **Physical layer only**: differential driver/receiver, no protocol controller, filters or buffers. can2040 is the controller. **Not CAN-FD** with can2040 |
| 2 × PIO blocks, 4 SMs each | can2040 and FastAccelStepper each consume a whole block's program memory; can2040 uses all 4 SMs, FastAccelStepper one SM per axis → **4 axes** |
| 4 × TMC2209, step/dir | No on-driver trajectory ramp (unlike TMC5160); MCU generates steps |
| 4/4 DIAG routed (Drive0–3: GPIO13/14/15/12) | Sensorless homing and stall/overtemperature events; **GPIO12 is shared with the official Z endstop** |
| 2-pin CAN, no GND, jumper-selectable termination | CANH/CANL, no GND. Terminate the two ends only, as in the baseline table: J3 inserted on the last board, open elsewhere. Common 24 V star ground |
| USB-C BOOTSEL/UF2 | Easiest field recovery of the surveyed boards |

> **CAN-FD is not a Fly-Micro4 option.** The MCP2542 is only the transceiver;
> the RP2040 has no CAN peripheral and the available stack is can2040, which is
> classic CAN 2.0B only. An “FD” transceiver variant would not add a protocol
> controller. The board is fixed; do not size the protocol on CAN-FD.

### 2.3 What “hypnotic” implies

Slow motion makes **position resolution** more important than raw update rate.
At 10 mm/s a 10 ms sample advances only 0.1 mm; one 16-bit code step over 2 m
(0.0305 mm) is 31 % of that. The model is **one vertical axis per ball**. Lateral swing
is not a design mode and is not modelled: the mechanical design fixes the
take-off point and guides the thread so winding does not introduce lateral
forces (`mechanical_analysis.md` §9, `RISK.md` §2.4), and `ASM-005` assumes a
stable environment. The visibility argument therefore rests on the 50 µm /
step-size analysis and the TMC2209 MicroPlyer, not on a pendulum low-pass. The
motor can still turn a coarse position grid into audible 100 Hz ripple, so the
design uses the 16-bit full-range encoding and measures the slowest intended
speed before committing.

The motion is also **not** free-fall and never slack: downward acceleration
stays below `g`, and the S-curve/jerk limits are part of the pattern, not the
node. That separation is what allows the node to be a simple, deterministic
player.

---

## 3. Analysis of the proposed message

This section is the sample-message study. The bus-rate numbers still apply:
one 8-byte frame per motor per `N·Δt`. The payload those frames carry is the
coefficient layout in §4.2, not the position samples analysed here.

### 3.1 The message as stated

Parameters:

- `Δt`: configurable sample interval, e.g. 10, 11 or 15 ms.
- `N`: number of future positions per message. `N=3` plus the signed speed at
  the end, or `N=4` positions.
- Message period = `N·Δt`; per-motor rate = `1/(N·Δt)`.

Per motor, one message every `N·Δt`:

- **N=3 mode:** positions at `T+Δt`, `T+2Δt`, `T+3Δt` plus the signed speed at
  `T+3Δt`.
- **N=4 mode:** positions at `T+Δt`, `T+2Δt`, `T+3Δt`, `T+4Δt`.

At `Δt=10 ms` these are the familiar 30 ms and 40 ms messages. At `Δt=11 ms`
they are 33/44 ms; at `Δt=15 ms`, 45/60 ms. The node receives `N` samples at
once and interpolates at its own control rate; the bus sees one message per
motor per `N·Δt`.

### 3.2 Units and ranges

| Field | Proposed | Issue | Recommendation |
|-------|----------|-------|----------------|
| Position | 0.1 mm (100 µm) | Coarser than a 1/16 step at 40 mm (39.3 µm; microstep count still TBD) and equal to the 50 µm visual threshold; leaves no margin for winding/scale error | **16-bit full-range 0–2000 mm** (code 65535 = 2000 mm; LSB 0.0305 mm) |
| Position range | 0.1 mm × 16 bit = 6.55 m | Fine, but coarse | 16-bit full-range = 2.000 m |
| Speed | 0.02 mm/s × int16 = ±655 mm/s | Does **not** cover the optional 1.2 m/s tier | **0.04 mm/s** LSB (±1310 mm/s) or 0.05 (±1638 mm/s) |
| Speed resolution | 0.02 mm/s | Fine, but only if the range is fixed | 0.04 mm/s still resolves slow motion well |
| Message size | 3 positions + speed | Exactly **8 B** | Fits one classic CAN frame |
| Message size | 4 positions | Exactly **8 B** | Fits one classic CAN frame |

**Why 16-bit full-range and 0.04 mm/s?** The position is encoded as a fraction
of full scale, not as a fixed millimetre LSB:

```
z = code / 65535 × 2000 mm      code 0 = 0 mm, code 65535 = 2000 mm
LSB = 2000 / 65535 = 0.0305 mm  (0.0015 % of full scale)
```

This is the finest 16-bit encoding that covers the 2.0 m travel. The speed is
`0.04 mm/s` because `0.04 × 32 767 = 1310 mm/s` covers the optional 1.2 m/s
tier; a 0.03 mm/s LSB would span only ±983 mm/s. A 0.02 mm position LSB would
span only 1.31 m.

The position encoding is the most consequential choice. The 16-bit full-range
code gives a 0.0305 mm LSB at 2 m, finer than a 1/16 step at 40 mm
(39.3 µm; the microstep count is still TBD); the node's
interpolation supplies sub-step values and the TMC2209 MicroPlyer smooths them.
A 0.01 mm grid would need 20 bits per position and no longer fits three
positions plus a speed in 8 B; the 16-bit full-range encoding is the limit.

### 3.3 CAN bandwidth

A classic-CAN standard frame with 8 data bytes is about **111 bits**, or
~**130 bits including worst-case stuffing**. At 1 Mbit/s that is ~130 µs per
frame, a ceiling of roughly **7,700 frames/s** and about **61 kB/s of payload**
after framing overhead. Practical designs should stay below ~60–70 % load.

| Mode | `Δt` (ms) | Period (ms) | Per-motor rate (Hz) | Frames/s (120 motors) | Bus load @ 1 Mbit/s | With sync/status |
|------|-----------|-------------|---------------------|-----------------------|---------------------|------------------|
| **N=3 + speed** | **10** | 30 | 33.3 | **4,000** | **52 %** | **53 %** |
| N=3 + speed | 11 | 33 | 30.3 | 3,636 | 47 % | 48 % |
| N=3 + speed | 15 | 45 | 22.2 | 2,667 | 35 % | 36 % |
| **N=4 positions** | **10** | 40 | 25.0 | **3,000** | **39 %** | **40 %** |
| N=4 positions | 11 | 44 | 22.7 | 2,727 | 35 % | 36 % |
| N=4 positions | 15 | 60 | 16.7 | 2,000 | 26 % | 27 % |
| 10 ms *message* (counterfactual) | 10 | 10 | 100 | 12,000 | 156 % | — |

`Δt` is the free variable. At `N=3`, `Δt=10 ms` is 52 % before overhead,
`Δt=11 ms` is 47 %, `Δt=15 ms` is 35 %. `N=4` at `Δt=10 ms` is 39 %. The
“with sync/status” column adds a 50 Hz sync and 30 × 1 Hz status (80
frames/s). Stay below ~60 %: `N=3`/`Δt=10` is workable but the tightest; a
larger `Δt` or `N=4` gives margin. Increasing `Δt` reduces bus and CPU load but
coarsens the trajectory sampling; the node’s cubic interpolation and the slow
motion tolerate 11–15 ms, but this is a measured choice.

**Per-node alternative** (not the baseline): A = 4 × 16-bit full-range at
10 ms, one frame per node (3,000 frames/s, 39 %). It gives node-level
atomicity but does not change the fundamental load.

**CAN-FD** would make a 10 ms message trivial, but the Fly-Micro4 is classic
CAN only. The design uses `N·Δt` with the fixed board.

### 3.4 Lookahead and interpolation

One message delivers `N` samples over `N·Δt`. In the `N=3` + speed mode, the
node also keeps the **previous** message, so it has the start state `P(T), V(T)`
and the end state `P(T+3Δt), V(T+3Δt)` for a cubic Hermite over the whole
`3Δt`. In the `N=4` mode, the previous message supplies `P(T)` and the current
message supplies `P(T+Δt) … P(T+4Δt)`; the five points give a Catmull-Rom
segment, and the boundary tangent at `T+4Δt` uses the next message's first
position when it arrives.

Buffering two messages gives a **`N·Δt` future segment** plus the previous
segment's start state; the total buffered span is `2·N·Δt`. That
absorbs CAN jitter and a late message. A *lost* message leaves a 40/50 ms gap
before the next message's first sample; the node decelerates at the end of the
known segment and holds. It does not jump to the next sample.

The node should **not** repeatedly reset its interpolator to the current step
position. That turns the stream into a tracking loop and injects quantization
noise and following-error corrections into the visible motion. The stepper is
open-loop; the step counter is the commanded position. Evaluate the absolute
trajectory and use the step counter only to detect a real fault (lost steps,
stall), not to re-phase every 10 ms.

### 3.5 Verdict

| Question | Answer |
|----------|--------|
| Is the `N·Δt` message rate feasible? | ✅ `N=3`: 52/47/35 % at Δt = 10/11/15 ms; `N=4`: 39/35/26 % |
| Is `Δt` configurable? | ✅ Yes; the bus rate and load scale as `120/(N·Δt)` |
| Is a 10 ms *message* rate feasible? | ❌ No: ~156 % |
| Can 3 positions + speed fit in one frame? | ✅ Exactly 8 B |
| Can 4 positions fit in one frame? | ✅ Exactly 8 B |
| Is 0.1 mm position resolution acceptable? | ❌ Use 16-bit full-range 0–2000 mm (code 65535 = 2000 mm) |
| Is 0.02 mm/s speed range enough? | ❌ ±655 mm/s; use 0.04 mm/s (±1310 mm/s) |
| Is the end-speed field useful? | ✅ Preferred in `N=3`: it makes the message boundary C1 without waiting for the next message |

---

## 4. Recommended motion data plane

### 4.1 Design principles

1. **Absolute, time-stamped samples.** Every position is an absolute value on
   the global timeline. A lost frame is a bounded gap, not a corrupted running
   sum.
2. **The master owns the trajectory.** The PC/embedded master generates
   positions (with S-curves, blends, artistic logic). The node owns faithful
   interpolation and step generation.
3. **The node is open-loop.** No encoder. The step counter is the commanded
   position. Stall and lost-step detection are separate fault paths.
4. **Buffered, not immediate.** The node executes `N·Δt` behind the master so
   CAN jitter and a lost message do not reach the motors.
5. **One authoritative core.** The same integer interpolation/step code runs on
   the RP2040, in host tests, and in the simulation (WASM).

### 4.1a Relationship to the architecture requirements

`FR-ARCH-001` requires each ball's trajectory to be executed locally at a rate
sufficient to meet `FR-SYNC-001` and `FR-MOT-002`, independent of the master's
command rate. It does **not** prescribe the payload format. `FR-ARCH-002`
requires the command load to be independent of the local control/step rate;
`NFR-REL-006` covers master/network loss.

The sample layouts studied in §3 meet those outcomes, and so does the
coefficient frame in §4.2. The coefficient frame is the baseline. The node
evaluates it at its own rate (1 kHz, or 2 ms chunks). The network rate is
`1/(N·Δt)` per motor and is independent of the control rate. On message loss,
the node decelerates, holds, and keeps its step position; the next absolute
`p0` re-anchors (`NFR-REL-006`).

The payload format is a design choice; the requirements constrain the
outcomes, not the encoding.

### 4.2 Baseline wire format — one cubic segment per grid position

One classic CAN data frame per grid position per segment. The type-0 field is
the position field from `Fly_Micro4_addressing.md` §2, not `board × 4 + axis`.
Each Fly maps the position to one of its four local motors from the `POSMAP`
it received during configuration. The segment length is
`N·Δt` from the sync frame. `Δt` and `N` change only at a pattern boundary,
not mid-segment. CAN ID type 0 (`Fly_Micro4_addressing.md`). Little-endian:

```
[ p0 : u16 ][ v0 : s16 ][ a0 : s16 ][ j : s16 ]
```

| Field | Meaning at τ = 0 | Unit |
|-------|------------------|------|
| `p0` | absolute position | full-range code, 0 = 0 mm, 65535 = 2000 mm |
| `v0` | speed | 0.04 mm/s, ±1310 mm/s |
| `a0` | acceleration | 1 mm/s², ±32 767 mm/s² |
| `j` | jerk, constant over the segment | 1 m/s³, ±32 767 m/s³ |

`τ` is microseconds since the segment start `T`. The polynomial is

```
p(τ) = p0 + v0·τ + a0·τ²/2 + j·τ³/6
```

Positive position, speed, and acceleration are upward. The node converts
`p0` with `code × 2 000 000 / 65 535` and the other three fields by their
LSBs, then evaluates with the integer Horner form in §4.7.

**Start reference.** `p0` is absolute in the homed coordinate system:
0 at the usable top, downward positive. Homing establishes the zero and
uses no range. The show controller refuses to start when any motor it
would run has no range. When the range is known, playback starts at once.
The node plays the animation and keeps each motor on it with a tracking
loop: the commanded position is the animation's position plus a correction
in delta space, a quintic profile that carries the motor's position, speed
and acceleration difference to zero over the policy duration (4 s, stretched
only when the speed or acceleration limits demand it, capped at 30 s).
Because acceleration is matched at both ends, the composite
`animation + correction` has continuous acceleration: a reversal (a weight
coming up while the animation goes down) is a smooth turn-around, not a stop
and a jump. Four seconds is not a deadline: if the animation ends or changes
sooner, the new difference replaces the old one and the motor reduces that.
A frame that finds a gap between the motor and the animation starts or
re-references the correction; the frame still plays, and the axis does not
leave the animation for a chord. The join tolerance is ±1 position code and
the speed-code quantization bound of the frame coefficients over the window
(0.5 code in `v0`, plus half an LSB of `a0·T` and of `j·T²/2`): scaling a
take to `L_min` quantizes independently stored coefficients, and a gap
inside that bound is the wire representation, not a tracking discontinuity.
`CYCLE` may wrap any take: the tracking
loop absorbs the end-to-start gap in the same way. The commanded composite
motion stays inside the axis's derived physical speed/acceleration limits
and the downward acceleration stays below `g`; the chunk path holds the
commanded position inside the stored stroke band (FR-MOT-017).

A lost frame is still a bounded gap: the next message carries an absolute
`p0`, not a delta from the previous sample. The master chooses `p0`, `v0`,
and `a0` so the join matches the end of the previous segment. Matching `a0`
to `a0 + j·Tseg` makes the join C2. The node checks the join; it does not
invent the coefficients.

§3 records the earlier idea of shipping three or four position samples and
fitting a cubic on the node. That fit is retired; `lib/motion_core` packs
and evaluates the four-field frame in §4.7.

**Resolution check:** one full-range code step is 0.0305 mm = 30.5 µm at 2 m,
finer than a 1/16 step at 40 mm (39.3 µm) and well under the 50 µm
requirement (quantization ±15.3 µm). The microstep count is still TBD: a
1/32 step at 40 mm is 19.6 µm, smaller than this LSB. The polynomial
evaluation supplies the positions between the 2 ms chunks; the TMC2209
MicroPlyer can smooth the steps once the input microstep count is chosen.

**Range check:** the wire coordinate covers **0–2000 mm**. A sample outside
that field is a bad frame and is rejected. The mechanical stroke is the
stored range, which may be shorter: a take that fits the stroke plays as
authored, and a take that exceeds the stroke is scaled down to it (§4.5
geometry). Homing may search outside this coordinate using the local step
counter. There is no spare range in the field, so a sample must not exceed
2000 mm; a longer authored travel would need a re-based coordinate or a
coarser LSB.

**Changing `Δt` at runtime:** the node uses the new interval for the next
segment. The master must not change `Δt` while a segment is in flight. Because
`Δt` is a timeline property, the sync/window header or the persistent
configuration must identify the active value.

### 4.3 Alternative packing — per-node atomicity

If fewer frames/IRQs and node-level atomicity are preferred, pack the four axes
into one frame:

| Packing | Cadence | Frames/node | Frames/s (30 nodes) | Bus load | Resolution |
|---------|---------|-------------|---------------------|----------|------------|
| A: 4 × 16-bit full-range | 10 ms | 1 | 3,000 | 39 % | 0.0305 mm at 2 m |

- **A** is the simplest per-node format; velocity is derived from the three
  buffered frames.
- This is an alternative, not the baseline. The per-motor baseline has the
  same bus load at `N·Δt` and keeps each message self-contained.

### 4.4 Message framing

The motion payload is §4.2. Which CAN ID a frame uses, which four motors a
node owns, and how a board is commissioned are in `Fly_Micro4_addressing.md`.

- A motion message is one 8-byte classic CAN frame per motor per `N·Δt`.
- The payload is only the samples in §4.2.
- Sync, status and command payloads are in §4.5. Their type codes are in the
  addressing document.

### 4.5 Sync, status and commands

- **Sync / window header** (broadcast, one per motion window or 20–100 ms).
  One 8-byte frame, field 0, type 2, little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint32` | `t_us_low`, low 32 bits of the master time in µs |
  | 4 | `uint16` | `dt_us` (10 000, 11 000, or 15 000) |
  | 6 | `uint8` | `n` (3 or 4) |
  | 7 | `uint8` | `seq`, increments once per sync, wraps at 256 |

  The core timeline is still `int64` µs. The node recovers the high half by
  counting wraps of `t_us_low` (one wrap is about 71.6 min). A header at the
  start of each `N·Δt` window gives the nominal `T` for the following motion
  frames. Identifiers stay 11-bit. Nodes timestamp the start-of-frame with a
  free-running 1 MHz timer and fit offset/rate.

  **Send-ahead.** `SHOW_SYNC_LEAD_US` is 20 ms. The master sends the sync at
  `T − 20 ms` and must finish the whole window (sync plus 120 frames,
  ≈15.6 ms at 1 Mbit/s) before `T`. The node fills its stepper queue to
  `SHOW_LOOKAHEAD_US` (10 ms) ahead but does not start the window before `T`.

  **Lost or late sync.** A forward jump in `seq`/`T` (a dropped sync, or a
  loop stall draining several syncs) moves `window_start` past the node's
  `last_tick`. If no axis is still playing, the node re-anchors `last_tick`
  to the announced window start so activation can begin it instead of
  stalling until the pending ring overflows. Activating that window drops
  the matched frame and any stale earlier frames whose tag is behind the
  current tag; a future frame that arrived earlier stays buffered. This
  makes the pending count recover to the lookahead depth.
- **Parameter / POSMAP** (master → node, type 6, field = board 0–29 or 127).
  Payload byte 0 is the sub-command; 1 is `POSMAP`:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | `1` = `POSMAP` |
  | 1–4 | `uint8` × 4 | grid position for local motor 0–3; `0xFF` = unassigned |
  | 5 | `uint8` | `seq` |
  | 6–7 | `uint8` × 2 | reserved, 0 |

  The node stores the map in RAM and accepts type-0 frames only for those
  four position fields. The master re-sends it after `ASSIGN`, after a
  mapping change and before a show; a node that lost power gets it again
  through the ASK/DISC/ASSIGN cycle.
- **Parameter / DRUM** (master → node, type 6, board 0–29 or 31).
  Payload byte 0 is the sub-command; 2 is `DRUM`, the per-axis drum
  circumference in 0.1 mm (0 = firmware default) in one frame. Bytes 1–6
  are four 12-bit values, axis 0–3, LSB-first (max 409.5 mm); byte 7 is 0:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | `2` = `DRUM` |
  | 1–6 | 48 bits | circumference axes 0, 1, 2, 3 at 12 bits each, LSB-first |
  | 7 | `uint8` | reserved, 0 |

  The node derives that axis's steps/mm, max speed, max acceleration and max
  stroke from the circumference, the driver microstep count, the measured
  motor step-rate cap and the configured linear envelope (defaults
  `v_max` = 300 mm/s, `a_max` = 1.5 m/s²). A circumference of 0 uses the
  documented firmware fallback. The value is RAM-only; the master re-sends
  it after a reboot.
- **Status** (node → master, 1 Hz, plus immediately on a state or fault
  change). One 8-byte frame, type 3, little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | `state`: 0 idle, 1 homing, 2 primed, 3 playing, 4 holding, 5 fault |
  | 1 | `uint8` | `fault_flags`: bit0 sample timeout, bit1 sync lost, bit2 out of range, bit3 acceleration exceeded, bit4 underrun, bit5 following error, bit6 reset, bit7 held-DIAG thermal emergency (`FR-MOT-016`) |
  | 2–5 | `uint8` × 4 | following-error bucket per axis, in steps, saturated at 255 |
  | 6 | `uint8` | `buffer_depth`, queued motion messages, saturated at 255 |
  | 7 | `uint8` | `last_seq`, low 8 bits of the last accepted sync `seq` |

  On request or on failure, a separate command response carries per-ball
  position and velocity (`FR-MON-001`). The status frame never does.
- **Health / temperature** (node → master, 1 Hz). One 8-byte frame, type 14,
  board = the answering board ID (0–29; board 31 is invalid). Little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `int8` | `mcu_temp_c`, RP2040 die temperature in °C; ignored when `valid_mask` bit 0 is clear |
  | 1 | `uint8` | `otpw_mask` bits 0–3 (1 = driver pre-warning), `ot_mask` bits 4–7 (1 = driver shutdown) |
  | 2 | `uint8` | `diag_mask` bits 0–3 (1 = DIAG asserted) per driver; bits 4–7 reserved |
  | 3 | `int8` | `ntc_t0_c`, external T0 NTC in °C; valid only when `valid_mask` bit 1 is set |
  | 4 | `int8` | `ntc_bed_c`, external bed NTC in °C; valid only when `valid_mask` bit 2 is set |
  | 5 | `uint8` | `valid_mask`: bit0 MCU temp, bit1 T0 NTC, bit2 bed NTC, bit3 `DRV_STATUS` read fresh; bits 4–7 reserved |
  | 6 | `uint8` | `seq`, increments once per health frame, wraps at 256 |
  | 7 | `uint8` | reserved, 0 |

  The frame is periodic telemetry, not an alarm path. A TMC over-temperature
  pre-warning asserts DIAG immediately; the DIAG handler and an immediate
  status update carry the fault. The health frame is for logging, trend and the
  panel’s thermal display. It is sent only after the board has a board ID.
- **Position** (node → master, 1 Hz, field = board 0–29). The control type
  field is full (type 15 is reserved to keep Katapult's `0x3F0/0x3F1`
  invalid), so the update is one `PARAM` (type 6) frame with a 4-bit
  sub-command in the low nibble and four **15-bit folded physical positions**
  in 0.1 mm:

  | Bits | Type | Field |
  |------|------|--------|
  | 0–3 | `unsigned` | sub-command `5` = position |
  | 4–18 | `unsigned` | axis 0 folded position, 0.1 mm |
  | 19–33 | `unsigned` | axis 1 |
  | 34–48 | `unsigned` | axis 2 |
  | 49–63 | `unsigned` | axis 3 |

  The 64-bit struct is `uint64_t sub:4` + four `uint64_t` 15-bit fields. The
  storage-unit type must be 64-bit: with `uint16_t`/`uint32_t` units the
  compiler starts new units and the frame becomes 10/12 bytes. The values are
  15-bit; a read is one 64-bit load/mask at 1 Hz. 15 bits give 0…3276.7 mm,
  which covers the at most `T+L_i+B` ≈ 2.03 m of one travel; the unfolded
  doubled-drive payout (~3.9 m) does not fit, so the **node folds before
  sending**. `0x7FFF` means the axis has no home reference.

  The node is open-loop and reports the commanded position. It is live:
  FastAccelStepper 2.0.2's `getCurrentPosition()` drops at most four stale RX
  words and samples the current count, so it no longer blocks for the move.
  The value leads the step pin by the driver pipeline, which is irrelevant at
  1 Hz.

  **Geometry** (master → node, PARAM sub-commands 6 and 7; sent on assign,
  after a span, after a span clear and after `press "span L_min top bottom"`):

  - sub `6`: `[1..2] T`, `[3..4] L_min`, `[5..6] B`, all 0.1 mm;
  - sub `7`: four 15-bit `L_i` in the same 64-bit struct as the position.

  **Take extent** (master → node, PARAM sub-command 8; sent when the panel
  loads a show):

  - sub `8`: `[0] 8`, `[1..4]` the take maximum in µm (u32 LE), `[5] seq`,
    `[6..7] 0`.

  The value is the largest authored position the loaded take reaches
  (`show_hbp_position_range`), on the 0–2000 mm wire scale. The fly maps the
  HBP with it: a take that fits in `L_min` plays its authored millimetres; a
  larger take is scaled down — position, speed, acceleration and jerk with
  the window length unchanged, one scale for the whole take — so its maximum
  lands on `L_min`. Without a reported extent the fly keeps the legacy
  nominal-2000 mm mapping until the panel loads a show.

  **Span clear** (master → node, PARAM sub-command 4; sent when the panel
  clears one axis's turn count — the thread-exchange clear,
  `NFR-MAINT-002`):

  - sub `4`: `[0] 4`, `[1]` axis 0–3, `[2..7]` reserved, 0.

  It retires that axis's RAM span count: the node stops capping a home at
  the retired count and holds the axis at no range until a new double home
  (`FR-MOT-017`). The node never picks a new search cap by itself; an
  unmeasured axis homes with the firmware default. The panel pushes the
  no-range geometry behind this frame: `L_i` is 0 when no span is stored,
  and the global span setting is only an operator cap below the derived
  minimum, never a substitute stroke.

  The **mechanical endstop is the precise common origin**; thread lengths
  differ per motor. Homing has no range and no valid stroke. A single home
  sets the zero. A double home measures the range. `T` is the unusable top
  (default 10 mm), `B` the unusable bottom (default 20 mm). `L_i` is that
  motor's usable stroke (`turns × C / 2 − T − B`), and `L_min` is the
  shortest stored `L_i` among the commissioned axes with a measured span,
  clamped down by the operator cap (the cap may only sit below that
  minimum, never above). The panel pushes that effective `L_min` (0 when
  unknown) and displays the same value on SHOW in millimetres. The valid
  stroke is the zero plus the stored range.

  The **HBP stays as authored**, in millimetres on the 0–2000 mm scale.
  When the take fits in `L_min`, the fly plays those millimetres. When the
  take is larger than `L_min`, the fly scales the take, speeds included,
  so that it fits `L_min`. A motor whose range was measured by a double
  home accepts any streamed request after that, including an arbitrary
  one. The commanded motion stays inside that motor's range and inside
  the configured maximum speed and maximum acceleration. Animation, sine
  and any command that moves
  more than one motor stay inside the stroke, and they are refused when
  any motor they would move has no range. The one exception is a manual
  command to a single motor (jog or move-to): with no range it runs as
  requested and a person supervises it; with a range it stays inside that
  motor's stroke. A later panel change marks that unbounded single-motor
  move as unsafe by color. The panel refuses an animation or a multi-motor
  run when any motor it would move has no range.

  The fly folds its own payout at the bottom, sending the folded physical:

  ```
  folded = triangle(payout mod 2·(T+L_i+B))   0 … T+L_i+B
  ```

  The panel shows `p = folded − T`, so `p` runs `−T … L_i+B … −T` and the
  double-home reads e.g. `0 → 1900 → 1910 → 1900 → 0` mm. The MOTOR screen
  shows `p` under each axis button; the correction is in the node, not in the
  HBP file.

- **Missing-frame report** (node → master, type 9, board = answering ID
  0–29). One 8-byte frame per rolling-tag group, little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | group id (`seq >> 3`, wraps) |
  | 1 | `uint8` | report counter, wraps at 256 |
  | 2–5 | `uint8` × 4 | per-motor received mask, bit = tag 0–7 |
  | 6 | `uint8` | bit 0 = at least one missed frame |
  | 7 | `uint8` | 0 |

  Bit *t* of motor *m*'s mask is 1 when that motor's frame carrying tag *t*
  arrived. A motor whose POSMAP entry is `MC_POS_UNASSIGNED` is reported as
  received for every tag: the master never sends it a frame, and treating it
  as missing would flood the bus with false MISS reports. The master maps tag
  *t* back to window `group·8 + t` and resends the clear bits before that
  group plays. One report per ~8 windows is ~125 frames/s over 30 boards
  (~1.6 %) at 30 ms windows.
  Nodes phase-offset the 1 Hz period by `33 ms × board_id` so 30 health frames
  do not arrive as a burst. The detailed `DRV_STATUS` is read on demand or
  logged when an `otpw`/`ot` bit changes; this frame carries the
  pre-warning/shutdown masks, not the threshold bits. The node firmware
  fills `mcu_temp_c`, `diag_mask`, `otpw_mask`, `ot_mask` and `valid_mask`
  bit 3 from the TMC2209 UART driver (§5.6.1). `DRV_STATUS` is read at boot
  and on a DIAG change, not periodically during motion.
- **Version query / response** (types 12/13). The master sends an 8-byte
  `VERSION_REQ` of zeros to board 31 (every board) or to one board. Each
  board answers `VERSION_RSP` in the same 8-byte layout, little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | `major` |
  | 1 | `uint8` | `minor` |
  | 2 | `uint8` | `patch` |
  | 3 | `uint8` | `flags`, bit 0 = dirty working tree |
  | 4–7 | `uint32` | `build` id |

  A board delays its response by `1 ms × (board_id mod 10)` so a query to all
  boards does not turn into a burst of identical identifiers. The panel keeps
  the last version per board; a missing answer is shown as `--`.
- **Command** (master → node, type 4, field = board ID or 127). One 8-byte
  frame, little-endian:

  | Offset | Type | Field |
  |--------|------|--------|
  | 0 | `uint8` | `action`: 1 up, 2 down, 3 stop, 4 enter bootloader, 5 move-to, 6 motors on, 7 motors off, `0x7F` re-identify |
  | 1 | `uint8` | `axis_mask`, bits 0–3 |
  | 2–3 | `uint16` | `distance_mm` |
  | 4–5 | `uint16` | `speed_mm_s` |
  | 6 | `uint8` | `seq` |
  | 7 | `uint8` | reserved, 0 |

  Board 31 addresses every board; a single board ID addresses one. `0x7F`
  is re-identify: the board stops its axes, drops its RAM board ID and
  answers the next `ASK`. A stop on board 31 with mask `0x0F` is the
  operational stop; its state change makes each node send a status frame
  immediately, and the panel treats every reported node as idle as the
  acknowledgement (best effort, ≤100 ms; offline nodes are ignored). Action
  4 (`ENTER_BOOTLOADER`) is sent to one board ID only and is never broadcast
  (`katapult_whitepaper.md` §6.2). Action 5 (`MOVE_TO`) is also one
  board ID only. Actions 6/7 enable or disable the driver outputs for the
  axes in `axis_mask` (0 = all four) on one board or on board 31 (all boards);
  they are allowed while homing and cancel motion before disabling. `distance_mm` is the absolute target in millimetres measured
  downward from the homed top; the node reads its current stepper position,
  moves to the target with a 2 s rest-to-rest transition and holds. It is
  refused when the axis has no valid home reference. The master uses it at
  show start to bring the physical ball to the HBP's first absolute position;
  it never treats the HBP `p0` as a relative origin.
- **Home** (master → node, type 5, field = board ID). One 8-byte frame:
  `[0]` axis mask, `[1]` mode (0 = normal, 1 = double-home span measurement),
  `[2]` direction (0 = firmware default, 1 = +, 2 = −), `[3..4]` search cap in
  spool turns (u16 LE, 0 = firmware default), `[5..6]` backoff below the stop
  in mm (u16 LE, 0 = firmware default), `[7]` flags (bit 0 = record the
  `SG_RESULT` trace for the whole search; clear = calibration window only).
  Homing and calibration are on demand and are not part of the motion stream.
  A legacy all-zero tail is a normal home with the default cap.
- **Span report** (node → master, type 1, field = answering board ID). One
  8-byte frame: `[0]` axis, `[1]` status (0 = ok), `[2..3]` endstop-to-endstop
  turns × 100 (u16 LE), `[4..7]` commanded position at the second accept in
  steps (i32 LE), i.e. the full excursion `N`.
  The node sends it after a double-home measurement. The one-way stroke is
  `turns × C / 2`; the physical thread run is `turns × C`. The stored turn
  count is the round trip; every node-side consumer reads it as the one-way
  stroke — the jog down clamp, the move-to hold and the playable band halve
  the node's own measurement, and the panel's pushed `l_axis` (already
  one-way, margins included) wins over it.
- **E-stop**: the hardwired power removal remains the precaution function
  (`FR-MOT-011`). A CAN stop is operational only.

**Do not** put a 120-axis command in one broadcast frame: classic CAN cannot
carry it, and per-motor or per-node frames already give natural grouping.

### 4.6 Bus budget

Total bus budget for 120 motors. Motion frames are `assigned/(N·Δt)`: the
master skips positions that are unassigned or owned by an unknown board, so
the load scales with the commissioned set rather than the full grid. Add the
50 Hz sync, 30 × 1 Hz status and 30 × 1 Hz health (110 frames/s). The show miss
report adds 30 boards / 10 windows ≈ 100 frames/s (≈ 1.3 %) at 30 ms windows;
fold it in once the send-ahead window enables resends.

| Mode | `Δt` (ms) | Motion frames/s | Total frames/s | Bus load @ 1 Mbit/s |
|------|-----------|-----------------|----------------|---------------------|
| N=3 + speed | 10 | 4,000 | ~4,110 | **53 %** |
| N=3 + speed | 11 | 3,636 | ~3,746 | **49 %** |
| N=3 + speed | 15 | 2,667 | ~2,777 | **36 %** |
| N=4 positions | 10 | 3,000 | ~3,110 | **40 %** |
| N=4 positions | 11 | 2,727 | ~2,837 | **37 %** |
| N=4 positions | 15 | 2,000 | ~2,110 | **27 %** |

At ~130 bits/frame. Keep the sustained target below 60 %: `N=3`/`Δt=10` is the
tightest; `Δt=11` or `N=4` gives margin. If the design adds per-frame
repetition or more status, re-run the budget; do not assume the remaining
percentage is free.

**Window scheduling matters.** At 1 Mbit/s, 120 motion frames occupy about
**15.6 ms** of bus time regardless of `Δt`. The master must not start sending
the window at the nominal time `T`: it must start early enough that every
motor’s first sample (`T+Δt`) is on the bus in time. A practical rule is to
start the window **15–20 ms before `T`** and finish before `T+Δt`. The node
buffers the window; this is a “send ahead” protocol, not a “send at T”
protocol. A larger `Δt` leaves more idle time between windows for sync, status
and retransmissions.

A PC USB-CAN adapter must sustain the back-to-back window; if its TX queue adds
gaps, the window slips into the first sample. An embedded master with a
hardware CAN controller (or an RP2040 running can2040) is the safer production
choice; the PC is best for authoring and bench work.

### 4.7 Node playback

The node does not fit a curve. One message is one polynomial. With `τ` in
microseconds and the coefficients converted to µm, µm/s, µm/s², and µm/s³:

```
x = j * τ / 6 / 1_000_000 + a / 2
x = x * τ / 1_000_000 + v
x = x * τ / 1_000_000 + p
```

All intermediates are `int64_t`. Division truncates toward zero. This is the
only evaluator. Do not implement a Hermite basis, a Catmull-Rom tangent, or
a monotone limiter on the node: the master already chose the shape, including
any limit that keeps the sphere from reversing inside the segment.

`j * τ` at the int16 rails and `τ = 30 ms` stays inside int64. Divide before
the next multiply, in the order above.

- **Range.** Reject the segment if `p(0)` or `p(Tseg)` is outside
  0–2 000 000 µm, or if `|v0|`, `|a0|`, or `|j|` exceeds its int16 range.
  Do not clamp.
- **Thread.** Acceleration along the segment is `a0 + j·τ`, linear in time.
  Positive is upward. Reject the segment if either endpoint is below
  −9.81 m/s².
- **Join.** If the axis is already playing, the new `p0` and `v0` must match
  `p(Tseg)` and `v(Tseg)` of the previous segment within one LSB. Otherwise
  hold and fault. After a hold, the next `p0` must match the held position
  within one position code.
- **One message is enough.** The four coefficients define the segment. There
  is no priming message and no stored tangent from the previous frame.
- **Step conversion.** Map the evaluated micrometres to steps with the
  Q16.16 `steps_per_mm` factor. Keep the fractional remainder. Do not round
  each chunk independently.
- **Chunking.** Evaluate at 2 ms boundaries and feed the per-axis step delta
  to `FasTimed`. `|steps| ≤ 128` and `ticks ∈ [MIN_CMD_TICKS, 65535]`.
- **Send-ahead and the rolling tag.** The master may send a window's frames
  before its sync. Each type-0 id carries a 3-bit window tag (`seq & 7`).
  The node stores frames in an ordered 256-deep queue and, when the on-time
  sync for window *W* arrives, starts the frame carrying tag `W & 7` from the
  front eight entries. A resend is matched by tag, not arrival order; a
  missing tag at *T* is an underrun. Look-ahead is bounded by the queue
  (256 windows), not by the tag.

**Why this is not FastAccelStepper `log2`.** `src/log2/Log2Representation.cpp`
stores a positive magnitude as `x = 2^(xi/512)`. Multiply is an add, and a
square root is a divide by two. Zero and negative numbers are outside the
representation. `RampCalculator` uses that to answer a different question:
how many ticks a rest-to-rest ramp needs for a positive step count. Playback
speed and acceleration are signed and are often near zero, so the logarithmic
form does not apply. Leave `log2` inside FastAccelStepper for homing and for
a fault stop. The playback hot path is the Horner form above.

**S-curves (`FR-MOT-006`).** Jerk is constant inside the segment, so
acceleration is continuous there. At the boundary, acceleration is continuous
only when the master sets the next `a0` to `a0 + j·Tseg`. The node plays the
coefficients it is given.

### 4.8 Timing, buffering and failure

| Event | Node response |
|-------|---------------|
| Normal | Keep the current and previous message; evaluate on the global timeline |
| One message lost | The next message starts `N·Δt` later; there is no overlap. Decelerate at the end of the known segment and hold; the next absolute message re-anchors. A lost message affects one motor. can2040 auto-retransmits a failed frame, so a loss usually means the bus is disturbed |
| Next message absent before the buffer empties | Decelerate along the last velocity within the accel limit, then hold; flag fault |
| New master epoch | A large backward sync-sequence jump clears the stale pending ring and re-anchors; a lost STOP does not leave the node rejecting the new show until the ring overflows |
| Sync lost | Free-run on the local clock; after a timeout, request a decelerating stop within the 1.5 m/s² cap, hold, and flag `SYNC_LOST` |
| Sample out of range | Reject, hold, flag; do not clamp silently into another ball's range |
| Node reset | Drivers disable (EN pull-up), balls descend or hold by detent; master re-homes that node |
| CAN bus-off / wiring fault | can2040 does not implement automatic bus-off; detect error counters/timeouts and hold/stop. can2040 does auto-retransmit failed frames |
| E-stop | Hardwired power removal; no software dependence |

The deceleration path is essential: at 1.2 m/s, one missing message is a
36–72 mm gap for `N·Δt` of 30–60 ms. A jump to the next sample would be
visible; a controlled stop is not. A lost frame or master uses
`playback::fail()` → `stepper_axes::decelerate()` with
`mc_stop_decel_steps_s2()` (a 1.5 m/s² physical cap at the axis calibration)
and keeps the position reference. An operator STOP uses the same decelerating
path (`playback::stop()`, FR-MOT-015); only the hardwired E-stop removes
power. The ramp is the driver's `stopMove()`; T-SMOOTH-001 verifies it on the
rig.

A node failure affects only its four balls; the other nodes continue
(`NFR-REL-002`/`NFR-REL-003`). The master should enter degraded mode, log the
event, and re-home the failed node when it returns.

### 4.9 Synchronization and drift

This is much easier than the WiFi case in `controller_analysis.md` §10:

- The bus is wired and shared. All nodes see the same sync frame. Motion
  frames are not a timebase; the identifier is 11-bit and carries no tick.
- A 35 ppm oscillator drifts only **0.7 µs per 20 ms** and **3.5 µs per
  100 ms**. A sync every 20–100 ms keeps the residual far below the 1 ms
  requirement; no rest-pause trick or long-term correction is needed.
- The residual is receive-timestamp jitter, not drift. Timestamp the CAN
  callback (or the SOF in the PIO if available) and measure. Expect tens of µs;
  even 100 µs is 10 % of the budget.
- Use a first-order phase-locked correction on the local sample clock. Do not
  step the position to correct time; adjust the rate.
- The current node keeps a phase offset: `offset += drift/16` when the drift
  is ≤ 500 µs, and a full, 2 ms-capped correction for a larger step. A +5 ms
  clock step therefore recovers in a few syncs while normal ppm drift and
  jitter stay smooth. `SYS1` in `motion_streaming_tdd.md` exercises this.
- Three integer times, all in microseconds. Division truncates toward zero.
  A residual accumulator keeps the fractional microsecond, so five advances
  of 20 ms match one advance of 100 ms.
  - **Master time** is the `int64` timeline reconstructed from the sync frame.
    An advance of `dt` µs adds `dt` to it.
  - **Local time** is the node's crystal. The same advance adds
    `dt + extra`, where `extra` comes from a residual:
    `acc += dt × crystal_ppm`, `extra = acc / 1 000 000`,
    `acc -= extra × 1 000 000`. At +35 ppm, one advance of 100 000 µs adds
    3 µs and leaves `acc = 500 000`. One advance of 1 000 000 µs adds 35 µs
    and leaves `acc = 0`.
  - **Eval time** is what the interpolator receives. The first sync sets it
    to that frame's master time and sets the correction to 0 ppm. Each later
    sync measures
    `correction_ppm = (d_local − d_master) × 1 000 000 / d_master`
    (`d_master > 0`; otherwise the correction is unchanged), then rebases the
    anchors so eval time is the same value before and after the call. Between
    syncs,
    `eval = anchor_master + elapsed_local × (1 000 000 − correction_ppm) / 1 000 000`.
    After a 1 s interval at +35 ppm the correction becomes 35, and the next
    1 s of master time adds 999 999 µs to eval time. The earlier offset stays.
    The sync does not add a position offset.
- `N·Δt` is **lookahead**, not transport latency. A frame is ~130 µs on the
  bus at 1 Mbit/s, well inside `FR-SYNC-004` (≤ 5 ms worst-case inter-controller
  latency).

> **Conclusion:** with wired CAN and a 20–100 ms sync, `FR-SYNC-001` (≤ 1 ms)
> is a measurement task, not a research task.

---

## 5. RP2040 implementation

### 5.1 Resource map and the PIO conflict

| Resource | Use | Constraint |
|----------|-----|------------|
| PIO block 0 | can2040 (CAN 2.0B) | **All 4 SMs** (sync, RX, match, TX) and **all 32 instruction slots**; **11-bit standard IDs only**, ≤ 1 Mbit/s |
| PIO block 1 | FastAccelStepper | **Whole block's program memory**; 4 SMs = 4 axes; one SM per axis; 200 kHz max per axis |
| Core 0 | CAN, motion, app | can2040 uses CPU time in IRQ/background |
| Core 1 | optional | Could run the motion task or diagnostics; keep the CAN timing on one core |
| TMC2209 UART | configuration/homing | One bus, 4 addresses; not a motion channel |
| DIAG × 4 | stall/overtemp events | Independent GPIOs; use interrupts |

**can2040 is not a one-SM program.** It loads a 32-instruction program and
enables four state machines in the same block: SM0 sync, SM1 RX, SM2 match and
SM3 TX. That block is fully consumed; it cannot host a second program or lend
an SM to the stepper driver. A hypothetical one-SM CAN would not automatically
free room for steppers either: FastAccelStepper consumes the **whole program
memory** of the PIO block it uses (and one SM per stepper), so the two programs
cannot share a block even if the SM count allowed it. There is no way to free a
PIO block on the Fly-Micro4: can2040 is fixed to one block and the board has
two. Four steppers is the ceiling.

**Initialization order matters.** Initialize can2040 first so it claims a PIO
block. Then initialize FastAccelStepper; it will claim the other block and
allocate 4 state machines. If FastAccelStepper claims both blocks first (e.g.
by creating 8 steppers), can2040 has no PIO program space and fails.

> **Hard limit: 4 steppers per Fly-Micro4.** can2040 consumes one PIO block;
> one block (4 SMs) remains. The Fly-Micro4 is the chosen board and is not
> modified. No external CAN controller, board rework, or 8-axis variant is part
> of this design.

**RTOS requirement.** The FastAccelStepper Pico driver is built on FreeRTOS
(`src/pd_pico/pd_config.h` includes `FreeRTOS.h` and creates a `StepperTask`).
Use Arduino-Pico, which supplies FreeRTOS, or add FreeRTOS to a Pico SDK build.
A bare-metal Pico SDK build is not a drop-in.

**CAN is fixed.** The Fly-Micro4 uses can2040; there is no SPI controller or
board change. Keep the bus below ~60 %, keep can2040 IRQ latency short, and use
heartbeat/timeouts plus the hardwired E-stop. At 1 Mbit/s the ACK must be armed
within about 7 µs, so `can2040.c` text and rodata, plus `pio1_irq` and `on_can`,
are linked into RAM (`rp2040/can2040_ram.py`, and the same exclude in
`memmap_katapult.ld`). The rest of the firmware stays in flash. Four axes is
the ceiling; CAN is not a precaution function.

### 5.2 FastAccelStepper integration levels

| Level | API | Fit for this project |
|-------|-----|----------------------|
| High-level ramp | `move()`, `moveTo()`, `setSpeedInHz()`, `setAcceleration()` | ❌ Each 10 ms update restarts a rest-to-rest ramp; velocity discontinuities, following error, wrong abstraction |
| Queue level | `addQueueEntry()` (steps, ticks) | ✅ Works, but manual multi-axis bookkeeping |
| Timed multi-axis | `FasTimed<4>` | ✅ **Recommended**; shared tick timeline, exact chunk sums |
| N-axis planner | `FasNAxis<4>` | ❌ Coordinated path/DDA; slows at vertices and assumes a path, not independent balls |
| On-driver ramp | TMC5160 SPI | ❌ Fly-Micro4 has TMC2209, no on-driver ramp |
| Custom PIO player | FIFO of (period, steps) | ⚠️ Only if > 4 axes or exact sample playback; reimplements what FAS already does |

**Why not `FasNAxis`:** it is a multi-axis *path* planner. It couples axes via
a DDA master and inserts path stops at hard vertices/reversals. In this
installation each ball is an independent vertical axis; a direction reversal on
one ball must not slow the other three. `FasTimed` preserves the shared clock
without imposing a path geometry.

**Why not the high-level ramp:** the trajectory is already a position-vs-time
curve. A ramp generator that plans rest-to-rest moves to a target is solving a
different problem. Feeding it a new target every 10 ms produces a sequence of
overlapping ramps, not a smooth playback.

**Why not custom PIO:** the Pico driver already gives deterministic PIO step
timing at 200 kHz, direction handling and a queue. A custom player would save
little and add a second timing model to validate.

### 5.3 `FasTimed` limits and chunking math

On the Pico configuration (`src/pd_pico/pd_config.h`):

| Limit | Value | Consequence |
|-------|-------|-------------|
| Tick rate | 16 MHz | `ticks` are 62.5 ns units |
| `MIN_CMD_TICKS` | 3,200 = **200 µs** | Minimum chunk |
| `ticks` type | `uint16_t` | Maximum **65 535 = 4.096 ms** per call |
| Steps per call | `[-128, +128]` per axis | Maximum displacement per chunk |
| Horizon | 8 chunks (default) | Stream: add until `Rejected`, pump, add again |

At 40 mm and the 1/16 worked case, 1.2 m/s is the following. The microstep
count is TBD, so the step counts scale with that choice:

| Chunk | Steps/axis | Fits `FasTimed`? |
|-------|------------|------------------|
| 2 ms | 61 | ✅ |
| 4 ms | 122 | ✅ |
| 4.096 ms | 125 | ✅ (at the edge) |
| 5 ms | 153 | ❌ |
| 10 ms | 306 | ❌ |

**Use 2 ms chunks.** At `Δt=10 ms` there are five per sample; at `Δt=11` or
`15 ms` the sample boundaries do not align with 2 ms, so evaluate the segment
at each 2 ms boundary. At 0.6 m/s that is 31 steps per chunk; at 1.2 m/s, 61.
The `Δt` samples are interpolated, not fed directly.

Step counts scale with the microstep setting. At 1/32 the same 1.2 m/s move
is 122 steps per 2 ms (inside 128) and 244 per 4 ms (over 128).

`FasTimed` emits one or two `addQueueEntry` commands per axis whose tick sums
are equal; `pump()` feeds the queue. Check `TimedStatus::Underrun` and
`Error` every cycle. A latched underrun means the interpolation/feed task
missed its deadline; treat it as a fault, not a warning.

> `FasTimed` is marked experimental in FastAccelStepper. Pin the library to a
> known commit, vendor it in the repository, and add a compile-time assertion
> on `TICKS_PER_S`, `MIN_CMD_TICKS` and the step limit. Have a fallback plan:
> a small custom chunker over `addQueueEntry()` with the same interface.

### 5.4 Fixed-point arithmetic

The RP2040 has no FPU. Define the core units once:

| Quantity | Type | Unit | Range |
|----------|------|------|-------|
| Position | `int32_t` | µm | 0 … 2 500 000 |
| Velocity | `int32_t` | µm/s | ±1 300 000 |
| Acceleration | `int32_t` | µm/s² | ±4 000 000 |
| Time | `int64_t` | µs | patterns up to years |
| Step position | `int32_t` | steps | ~64 k for 2.5 m |
| Step rate factor | `int32_t` Q16.16 | steps/mm | 25.46 |

- Use `int64_t` intermediates for cubic products and time×velocity. The
  Cortex-M0+ emulates 64-bit multiply/divide in software, but 4 axes at 1 kHz
  is only ~4,000 evaluations/s — negligible against 133 MHz.
- Keep a fractional-step accumulator per axis. The position→step conversion
  must not accumulate rounding error.
- The steps/mm factor is the Q16.16 integer for
  `(200 × microsteps) / circumference`, set per axis from the DRUM frame and
  the driver microstep count; `25.46` is the 40 mm Ø / 1/16 fallback. It
  makes 1.2 m/s over 2 ms equal 61 steps. Position codes use
  `code × 2 000 000 / 65 535`. Both are integer divisions, truncating toward
  zero except where a test names `round`.
- The host/WASM build uses the same integer types. The shared core has no
  `float` or `double`. Convert to floating point only in the renderer and in
  test printers.

### 5.5 Task and interrupt architecture

```
CAN RX IRQ (can2040)
  └─ copy frame + timestamp into a lock-free ring (no parsing in IRQ)

Motion task (500 Hz – 1 kHz, core 0 or 1)
  ├─ drain CAN ring, validate seq/tick, update per-axis sample buffers
  ├─ evaluate cubic at the current global time for 4 axes
  ├─ convert to step deltas at 2 ms boundaries
  ├─ FasTimed::addDelta()/pump()
  └─ check buffer depth, sync error, following error, faults

StepperTask (FastAccelStepper internal, ~4 ms)
  └─ manage queues / PIO FIFOs

Housekeeping (10–50 Hz)
  ├─ status frame (1 Hz + on change), health frame (1 Hz), DRV_STATUS
  ├─ sync fit/PLL update
  └─ watchdog kick
```

- Keep the CAN RX callback short. can2040 calls it from its own context; a
  long callback can lose frames. The bus delivers `120/(N·Δt)` frames/s
  (4,000 at `N=3`/`Δt=10`), so every node sees that rate even though it owns
  only four motor IDs. Filter on the ID immediately and copy the 8 bytes to
  the ring; do not parse or log in the callback.
- The motion task must not block on UART, flash or USB. Configuration and
  homing run in a separate state.
- Use a hardware timer/alarm for the 1 kHz task, not a busy loop. On
  Arduino-Pico, a `repeating_timer` or FreeRTOS task with a precise period is
  fine; measure jitter.
- The RP2040 hardware watchdog resets a hung node. A reset disables the
  TMC2209 outputs (EN pull-up) and drops that node's balls; this is an
  acceptable fault response (the piece stays protected, four balls descend), but it
  is visible. Log the reset cause.

### 5.6 TMC2209 configuration

- **Microstepping:** TBD. Until the count is chosen, the host constant
  `MC_STEPS_PER_MM_Q16` and the chunk examples use the 1/16 worked case.
  MicroPlyer (`intpol`) can then interpolate that input toward 1/256.
- **Chopper:** measured 2026-11-10 at 300 mA, 1/16, motor bench: StealthChop
  `f_stall` is 18 kstep/s (M0) and 21 kstep/s (M2); SpreadCycle is ≈74 kstep/s
  (M0, 76k lost) and ≥94 kstep/s (M2, stopped for mechanical noise). **Run
  motion in SpreadCycle**; keep StealthChop for StallGuard homing, whose speed
  is far below its ceiling. A low hybrid crossover is still unmeasured. Duty is
  0.25–0.3 A RMS, so thermal headroom is ample. See
  `tmc2209_characterization.md` measured-results block.

  The 18/74 kstep/s figures are **STEP-input rates at 1/16**, not full-step
  rates. The 1/16 free-run event corresponds to ≈1.1 k (StealthChop) and
  ≈4.6 k (SpreadCycle) full-step/s, and at 4 µstep the same STEP rate is
  4/16 of that. The loaded Stealth run reached 4.8 k full-step/s
  (19.3 kSTEP/s at 4 µstep) at the 20 V PWM ceiling, so the 18 k figure is
  not the loaded Stealth limit. Measured on AX0 (c30, 4 µstep, `A = 690 mm`,
  2026-11-22): SpreadCycle last pass `T = 7 s`, first fail `6 s` at 300 and
  600 mA; StealthChop `T = 6 s` at `PWM_SCALE = 254` and `5.5 s` abort at 255.
  16 µstep faults `chunk steps` at `7 s` (the 128-step/2 ms chunk); higher
  current and 16 µstep did not raise the usable speed. Record:
  `doc/bench/axis_test/2026-11-22-4ustep-cosine/note.md`. All runs used the
  20 V bench supply; 24 V is the next variable. The StealthChop
  `PWM_SCALE = 254/255` result is a 20 V voltage-headroom limit, and the
  SpreadCycle boundary may also move at 24 V.
- **Current:** set run/hold current over UART at boot. Do not run at the
  module's 1–2 A rating; the mechanical analysis needs ~0.02 Nm and the 2×
  margin is already covered at 0.25–0.3 A.
- **UART:** one bus, addresses 0–3 via MS1/MS2. Configure at boot and during
  homing only. Never put motion on UART.
- **DIAG:** push-pull, asserts on stall, overtemperature pre-warning, short/
  open load. Route all four to interrupt-capable GPIOs. The only observation
  the node may use is the rising-edge latch (§5.7). A pin read is not a stall.
- **Temperature:** the TMC2209 has no numeric temperature register.
  `DRV_STATUS` exposes `otpw` (pre-warning) and `ot` (shutdown) plus threshold
  flags, all boolean. The RP2040 internal sensor on ADC4 gives an approximate
  die temperature (`analogReadTemp()`); it is uncalibrated and suitable for
  trend/overtemperature, not ambient measurement. The board has two external
  NTC inputs (T0 GPIO28/ADC2, BED GPIO29/ADC3) with 4.7 kΩ pull-ups; no NTC is
  fitted. Use the internal sensor for local health and the TMC flags for driver
  cutoff; add an external NTC or I²C sensor only if a numeric board/driver
  temperature is required. Report the MCU temperature, TMC masks and any valid
  NTC values in the 1 Hz type-14 health frame (§4.5).
- **Direction:** configure a DIR setup/hold delay. FastAccelStepper inserts a
  pause on reversal (hundreds of µs). At 1.2 m/s that is 0.6–1.2 mm of delayed
  motion; keep reversals rare and account for the pause in the trajectory
  verification.

#### 5.6.1 Bring-up implementation and bench tuning

The November 2026 bring-up notes below describe the sampler as it was in
`rp2040/src/tmc2209.cpp`. The live engine and the rules it keeps are §5.6.2.
All four `PDN_UART` pins share GPIO9, and both PIO blocks are fully allocated
(can2040 and four FastAccelStepper state machines), so the core's PIO-based
`SoftwareSerial` cannot be used. GPIO9 is a UART1 **RX** pin, not a TX pin.
SIO drives the request. Reply timing is §5.6.2. The 1 µs oversampled capture
from those notes is retired.

The cycle clock is 16-bit (`lib/bsp`): the low half of SysTick, deadlines
modulo 2^16. The byte codec is `lib/tmc_uart_bits`. The byte loop is
`lib/tmc_wire`. Both are host-tested. No PIO state machine and no UART ISR
are on this wire.

The UART address follows the address printed on the board and the pin poster:
`0, 1, 2, 3` for Drive0–Drive3 (`boards/Fly-Micro4/Fly_Micro4_pinmap.md` §1).
The shipped Klipper reference config puts Z on address 2 and E0 on address 3,
which swaps Drive2/Drive3 relative to the board labels; our firmware follows
the hardware strap, not that config. The firmware takes the address from each
drive's pin table.

Boot order follows `controller_analysis.md` §6.1: drive all `ENN` high, then
write `GCONF` with `GCONF.1 = 0` (external sense), `I_scale_analog = 0`,
`en_spreadcycle = 1` (SpreadCycle, `GCONF = 0x1C4` for motion; `mode stealth`
switches to StealthChop at standstill for homing), `pdn_disable = 1`,
`mstep_reg_select = 1` and `multistep_filt = 1`. The chopper is TOFF = 4,
MRES = 4 (1/16) with
interpolation, `PWMCONF = 0xC10D0024`, `TPWMTHRS = 0`,
`TCOOLTHRS = 0xFFFFF`, `SGTHRS = 40`. Init is entirely write-only: no
`GCONF`/`OTP_READ` reads, no read-gated OTP check, and no read-back of
written values. The OTP0.6 external-sense requirement is a design/bench rule,
not a boot gate. The bench probes and `DRV_STATUS` cover telemetry.
`IHOLD_IRUN`, `TPOWERDOWN`, `TPWMTHRS`, `TCOOLTHRS` and `SGTHRS` are
write-only in the TMC2209 register map anyway. A driver is marked configured
once its writes are issued; there is no read that can fail bring-up. `ENN`
stays high (disabled) through bring-up; motion is enabled explicitly with
`enable <axis> 1` after the motor supply/current limit is set.

**Measured 2026-11-10:** motion now boots in SpreadCycle
(`en_spreadcycle = 1`, `GCONF = 0x1C4`). `TCOOLTHRS = 0xFFFFF` still leaves
the StallGuard window open at every speed, but StallGuard4 only drives DIAG in
StealthChop and the armed predicate also requires `SGTHRS != 0`, so there is no
SG result in SpreadCycle. For homing, stop the axis and use
`mode <axis> stealth` (`mode <axis> spread` to return); `sg off` writes
`TCOOLTHRS = 0` instead of setting `SGTHRS = 0`. See §5.7 and the
characterization document.

The default is 300 mA RMS run and hold at `RSENSE = 0.110 Ω`. The firmware
selects VSENSE and the IRUN/IHOLD codes with the integer form
`CS + 1 = 588313 · mA / (10⁸ · V_fs)`, where `V_fs` is 0.325 V or 0.180 V;
if `CS < 16` it switches to the high-sensitivity range and recomputes. Hold
equals run so the ball weight is still held with margin; do not reduce it
without measuring the holding margin. At `RSENSE = 0.110 Ω` the
high-sensitivity current step is about 30 mA, so the codes nearest 300 mA are
275 mA (`IRUN = 8`) and 306 mA (`IRUN = 9`). The bench console caps the
run-current request at 800 mA, matching the official reference; this is above
the 250–300 mA design point and is only an experiment limit, not an operating
recommendation.

**Bench console.** USB serial accepts the following commands
(`rp2040/src/hw_untested/bench_console.cpp`). It can command motion. It is
not an operator interface.

The field image contains this console. It prints nothing and executes
nothing until a completed, non-whitespace line arrives on USB. That line
arms the console and is then executed. Arming lasts until reboot. `quiet`
only suppresses the periodic logs after arming. Axes stay disabled until
`enable`. The field Fly image follows this rule: the console is compiled in and stays
silent and unresponsive until a completed, non-whitespace USB line arms it. `SS_RELEASE`
is a version stamp only; it no longer selects a different program. The panel release
image does not follow this rule: its bench console stays compiled out.

| Command | Meaning |
|---------|---------|
| `status [axis]` | Read and print `DRV_STATUS`, `SG_RESULT`, `TSTEP`, `PWM_SCALE`, `PWM_AUTO`, currents and DIAG; mark `STALL`/`CURRENT_LIMITED` |
| `read <axis>` | Read every readable register and print it beside the expected init value; write-only registers show the configuration shadow |
| `stats [axis]` | Print per-driver UART read/write counters and the last IFCNT comparison |
| `monitor <axis> <seconds> [interval_ms]` | Sample `SG_RESULT`, `PWM_SCALE` and `DRV_STATUS` for a limited time; `0` seconds stops it |
| `cur <axis> <run_ma> [hold_ma]` | Set run/hold current and print status |
| `sg <axis> <0..255\|off>` | Set `SGTHRS`; `off` writes `TCOOLTHRS = 0` (`SGTHRS = 0` is not off) |
| `mode <axis> <stealth\|spread>` | Set `GCONF.en_spreadCycle`; requires the axis stopped |
| `tcool <axis> <value>` | Set the 20-bit `TCOOLTHRS` |
| `micro <axis> <2..256> [0\|1]` | Set microsteps and interpolation |
| `chop <axis> <hex>` / `pwm <axis> <hex>` | Raw CHOPCONF / PWMCONF; VSENSE is preserved |
| `raw <axis> <reg> [value]` | Register access in hex; OTP, `VACTUAL`, `IHOLD_IRUN` and unsafe GCONF bits are refused |
| `accel <axis> <steps_s2>` | Acceleration used by `move` / `run`; default 2000 step/s² |
| `move <axis> <steps> <hz>` | Finite move (axis must be enabled) |
| `run <axis> <hz> [0\|1]` | Continuous move, 1 = forward (axis must be enabled) |
| `home <axis> [ma] [hz] [sg] [accel] [settle_ms] [dir] [backoff_mm] [circ_mm]` / `home stop` / `home log` | StallGuard homing to the upper stop. Holds at the stop for `settle_ms` (default 10000) before retracting `backoff_mm` true millimetres at the current microsteps; `circ_mm` is the drum circumference. Defaults 300 mA / 2000 step/s / `SGTHRS = 90` / 2000 step/s². `home stop` cancels; `home log` dumps the SG trace |
| `span <axis> <turns>` | Full down-and-up endstop excursion in turns; the homing cap and timeout derive from it and it is microstep-independent |
| `pos [axis]` | Print the absolute position in current microsteps after a home |
| `cosine <axis> <amp_mm> <period_ms> <circ_mm> [up_sign] [cycles]` / `cosine stop\|status` | Start a cosine at the upper crest; `amp_mm` is true millimetres. `sine` is an alias; `stop`/`status` as for `home` |
| `stop [axis]`, `enable <axis> <0\|1>`, `diag [clear]` | Stop, explicitly enable/disable outputs, print DIAG pins, or clear the latched DIAG event flags |
| `reinit` | Stop, re-run the TMC bring-up; the drivers stay disabled until an explicit `enable` |
| `quiet [on\|off]` | Silence the periodic CAN statistics and command logs; CAN traffic is unchanged |
| `selftest` | Bit-bang a pattern through SIO and sample the pad at every bit centre |
| `scan` | Read `GCONF` at UART addresses 0–3 to find which strap addresses answer |
| `bbprobe [addr]` | Pure bit-banged GCONF read plus the raw oversampled reply |
| `line [us]` | Release GPIO9 (pulls off) and report bus level, high count and edges |
| `bit [us]` | Show/set the bit time: 4 µs = 250 kBaud (default), 5 µs = 200 kBaud |
| `idle [bits]` | Show/set idle high bits after the request stop (0..12, default 4) |
| `senddelay <axis> <0..15>` | Set `SLAVECONF.SENDDELAY` (reply gap in bit times) |
| `gaplog [axis] [gap_ms] [reg]` | Record one whole read transaction on GPIO9 with the PIO gap recorder; bench-only build (below) |

`gaplog` exists only in the bench-only `fly_micro4_gaplog` build: that image
ever starts FastAccelStepper, so PIO0 is free and one state machine samples
the wire at ~8.3 MS/s into a 16 KiB DMA buffer (~15.8 ms), recording the
request, the reply gap and the reply autonomously - including through the
bit-bang's interrupt-masked sections. `gap_ms` inserts a driven-high idle
before the read so the "first read after a long idle" case is measurable. The
console dump decodes with `tools/gaplog_decode.py` (request lock, gap length
and waveform, reply bytes and CRC; `--selftest` checks the decoder). The
production image never contains the recorder.

`raw` is for register diagnosis, not current control: use `cur` so the 800 mA
cap and the VSENSE selection apply. The console can still command motion, so
keep the bench clear of the mechanism.

`read <axis>` dumps `GCONF`, `GSTAT`, `IFCNT`, `OTP_READ`, `IOIN`,
`FACTORY_CONF`, `TSTEP`, `SG_RESULT`, `MSCNT`, `MSCURACT`, `CHOPCONF`,
`DRV_STATUS`, `PWMCONF`, `PWM_SCALE` and `PWM_AUTO`, each beside the value the
firmware wrote at bring-up; `MISMATCH` marks a difference. `IHOLD_IRUN`,
`TPOWERDOWN`, `TPWMTHRS`, `TCOOLTHRS`, `SGTHRS`, `SLAVECONF` and `VACTUAL` are
write-only, so they are printed from the firmware shadow. `GSTAT` is
write-1-clear (`R+WC`); reading it does **not** clear `reset`/`drv_err`/`uv_cp`.
Use `raw <axis> 1 0x7` to clear a flag, then read it again to see whether a new
event occurred.

`stats [axis]` prints the bit-banged UART health counters per driver: read
frames/attempts/failures, write frames, IFCNT-verified writes, write failures,
and the last IFCNT comparison (`checks`, `mism`, `pending`). `writes` counts
every write frame including retries; `wr_ok` counts writes confirmed by an
IFCNT increment. `poll()` compares IFCNT with the writes sent since the last
check once per second, round-robin over the ready drivers; a mismatch means the
driver accepted a different number of writes than the firmware sent. `stats
<axis>` forces a fresh check for that driver.

**Measured 2026-11-10:** as built, `writes_since_check` counts write *attempts*
(`tmc2209.cpp`), while IFCNT advances only for frames that land. A dropped frame
recovered by a retry therefore shows as a `mism` with `wr_fail = 0` and every
register still verified. Until the counter counts verified writes, compare the
IFCNT delta with `wr_ok`, not `pending`. `TSTEP` is also stored in a `uint16_t`
while the register is 20 bits, so a printed standstill value is `0xFFFF`, not
`0xFFFFF`; new traces must store the raw 32-bit read.

`monitor <axis> <seconds> [interval_ms]` is a bench-only motion trace. It
periodically samples `SG_RESULT`, `DRV_STATUS`, `PWM_SCALE` and `PWM_AUTO` and
prints one line with `sg` (against `2·SGTHRS`), `cs` (against IRUN), `pwm`, and
the auto-tuned `PWM_OFS`/`PWM_GRAD`. `STALL` means `SG_RESULT ≤ 2·SGTHRS` while
`stst=0`, the driver is in StealthChop, and `TSTEP ≤ TCOOLTHRS` (the same
velocity gate that enables the DIAG stall output); `CURRENT_LIMITED` means the
driver is moving but `CS_ACTUAL < IRUN` or `PWM_SCALE_SUM ≥ 250`, i.e. the
current regulator has run out of headroom. Neither flag is a position feedback: there is
no encoder. The monitor is explicit because a UART read blocks the CPU for
several milliseconds; it must not run implicitly on the motion loop.

The four DIAG pins are also edge-triggered: a rising edge latches that driver in
the GPIO ISR. The runtime path consumes the latched mask with `takeDiagEvents()`
(no UART) and the main loop then stops; it does not read `DRV_STATUS` or
`SG_RESULT` implicitly. The bit-bang masks interrupts for 1.5–1.9 ms, so
background UART telemetry would also delay the edge service. `refresh()`,
`stats`, `read` and the `mon` monitor are explicit requests only.

**Held-DIAG thermal emergency.** A single DIAG edge stops the running axis at
once with its configured deceleration (§5.8.2). DIAG is also the driver fault
pin, so the live level (not the edge latch) is watched: a level asserted for
`fly_precaution::kThermalHoldMs` (1000 ms) makes the node take one explicit
`refresh()` of the masked drivers and classify the event. During a homing
search the same sample is taken, but a non-thermal result is the endstop and
does not trip; the hold re-arms, so a real overtemperature during the search
is still caught on a later sample. A thermal result is escalated: it
decelerates all four axes to standstill with the configured stop deceleration,
waits until every axis reports standstill, then raises every `ENN` (drivers
disabled) to remove the heat; it also stops
every generator, invalidates the homes, sets `MC_STATUS_FAULT` with
`MC_STATUS_FAULT_THERMAL` (bit 7 of `fault_flags`) and
`diag_mask`/`ot`/`otpw` in the health frame, and ignores every further motion
or animation frame until a power cycle. The bench console is told the latch
state and refuses `move`, `run`, `home`, `span`, `cosine`, `enable` and
`reinit` while it is set, so USB cannot re-energise the board. The
classification trusts only axes whose `DRV_STATUS` read succeeded in that
sample; a failed read is retried, not read from the cached value. Disabling is
held until standstill so a suspended ball is not dropped mid-move. The latch
is RAM-only; boot clears it.
A DIAG that drops before the hold restarts the timer. The policy is
`fly_precaution::thermal_step`; because the DIAG level cannot be produced on the
bench, the host tests are its oracle (`PR6`–`PR11`, `FL14`–`FL16`, `IT11`).

**The bit-bang must execute from RAM.** Both cores share the XIP flash and its
cache. Core1 runs can2040; while the UART bit-bang was in flash, CAN activity
moved the 1 µs sample grid: measured 2026-11-20, ~50 % of `SG_RESULT` reads
failed with the bus quiet and ~59 % while the panel flooded `query` frames.
The whole timing path (`bb_tx_read`, `bb_tx_only`, `bb_decode`, `readTransact`,
the address helpers and the DIAG ISR) is now `__not_in_flash_func` in the
`.time_critical` section: **0 failures in 1393 full-stroke reads**, and **0
failures in 517 reads** during the CAN flood. `CHOPCONF` (0x6C) is a separate,
chip-side case: it fails ~7 of 8 reads even at standstill with CAN idle and
independent of the inter-frame gap, so `CHOPCONF` is kept in a firmware shadow
(§5.7).

`reinit` is the bring-up path after the motor supply is applied: the Fly-Micro4
has no reset button, and unplugging USB loses the serial log. The node also
retries `begin()` up to three times at boot when a driver is not fully ready;
a failed write verification otherwise leaves that axis disabled until
`reinit`. It configures the
drivers but leaves every `ENN` high (disabled); use `enable <axis> 1` only after
the motor supply/current limit is set. `quiet on` keeps
the console readable. `selftest` proves the SIO output path by driving a fresh
pattern on GPIO9 and sampling every bit centre; if it passes and `bbprobe` or
`scan` still shows no reply, the fault is external (TMC supply, PDN bus,
address, or wiring). None of these commands changes the CAN protocol.

Bring-up writes `SLAVECONF.SENDDELAY = 2` (two extra bit times before each
reply) and does not verify that first write: its reply delay is not set yet.
Every later configuration write is verified by reading `IFCNT` before and after
and retrying when the count did not advance by one. Only reads use the reply
capture and CRC check. That gives the reply a clean, known gap after our last
stop bit; `senddelay` overrides it on the bench. The line is driven high before
and after the write.

The board pulls `PDN_UART` down through 20 kΩ when the line is released, so the
UART init writes `GCONF.pdn_disable = 1` (together with
`mstep_reg_select` and `multistep_filt`) to take the pin's power-down function
out of the picture. Init does not read back the configuration registers; the
`IFCNT` increment is the write acknowledgement. A write that still fails after
its retries leaves that axis disabled instead of silently keeping the reset
default. This is a firmware-only change, with no board change: the pin is an
SIO output driving 1 whenever the firmware is not sampling a reply.
`bbprobe` keeps the SIO output enabled across the whole datagram, so the stop
bit of one byte is immediately followed by the start bit of the next, and
releases the pad only after the final stop bit. The older per-byte bit-bang
released the pad after every byte; the pull-down then pulled the line low
between bytes. The `idle <bits>` bench command sweeps how long the master
holds the line high after the request stop bit (default 4). Too short leaves
the pull-down low during the reply delay, which can disturb the TMC UART; too
long drives into the reply start bit. Before the first start bit the firmware
holds the line high for 12 bit times (the datasheet's failure-recovery time;
the TMC treats a shorter high after idle as a 16-clock glitch). This is
separate from the post-request `idle` and is what keeps the first datagram
after a long gap from being discarded. Bring-up logs every register it writes,
the current scaling and SENDDELAY, so the serial log
shows what was initialized on start and on `reinit`.

`bbprobe` bit-bangs the reply at the selected bit time (default 250 kBaud,
4 µs per bit). The firmware reads it one sample per bit: after a falling start
edge it samples data bit k at `(k + 1.5)` bit periods and the stop bit at
`9 + 10 %` bit periods, and shifts each level straight into the byte
(`tmc_uart_bits::read_byte_8n1`). No 4x oversampling buffer and no period
search remain. A low stop rejects the byte. After eight bytes the frame is
checked for the `0x05` sync and the CRC8. Because each byte resynchronises on
its own start edge, the TMC's slower reply (roughly 0.95–0.98 of our bit time,
3.8–4.9 µs at 4–5 µs) cannot accumulate across the frame; the drift is bounded
to one byte. `bbprobe` prints the read status, the eight bytes and the CRC. The
host tests drive the same `read_byte_8n1` from the timing/TMC/line simulation
in `tests/uart_sim.*`.

The reader also fixes the turn-around: after the last stop sample the firmware
drives the pad high again while the TMC is still driving its postamble, so the
20 kΩ pull-down never takes the line during the reply. DIAG is polled once
after each stop sample, not on every UART sample.

**Baud and interrupt budget.** The TMC2209 auto-detects the rate and is
specified for up to roughly 500 kbit/s. The default is 250 kBaud (4 µs per
bit); `bit <us>` switches it at runtime for A/B tests on the same address
(5 µs = 200 kBaud, 8 µs = 125 kBaud). `bit <us>` scales the sample period, so
the reader always sees four samples per bit. Interrupts are masked for one
request plus the 4-bit idle hold and up to eight reply bytes; a present reply
ends the loop after the eighth stop sample, so the mask is shorter than the
budget. Before the first edge the transmitter waits for
the next 1 µs timer tick, so the start bit is not shortened by the fractional
tick offset; without that alignment the first bit can be up to 1 µs short
(25 % at 4 µs) and the TMC auto-baud can lock onto the wrong rate and reject
the request. Verify a rate on the bench before relying on it. `selftest`
reports the driven idle level; use `line` to release the pad and inspect the
bus, and remember that the board's pull-down makes a released line read low by
design.

**StallGuard calibration.** At the intended homing current, run the axis free
with `run <axis> <hz> 1` and sample `SG_RESULT` with `status <axis>`. Then
block the axis and sample again. `SG_RESULT` falls with load and high values
mean light load; a stall is signalled when `SG_RESULT ≤ 2·SGTHRS`, so a
**higher** `SGTHRS` is more sensitive, not less (datasheet §11.2).
**Measured 2026-11-10:** `SGTHRS = 0` sets the threshold to the floor; it does
not gate the output. DIAG still pulses whenever `SG_RESULT` reaches 0, so use
the `TCOOLTHRS` window (or SpreadCycle) to silence it. Sweep `SGTHRS` at each
current step, because the signal amplitude scales with current. The DIAG path is also the fault path: it
asserts on overtemperature pre-warning, short-to-GND and open load, so a
DIAG read must be interpreted with `DRV_STATUS`, not assumed to be a stall.

StallGuard4 is only valid in StealthChop and within the
`TCOOLTHRS ≥ TSTEP > TPWMTHRS` window. It is a medium-velocity measurement:
at very low speed the result is unstable, and at very high speed (where the
back EMF exceeds the supply and the full sinusoidal current is not driven into
the coils) its response collapses (datasheet §11.5). A high-speed loss of
synchronism with a low-current drive can therefore show a high `SG_RESULT` and
no DIAG; that is a torque/voltage limit, not a StallGuard failure. Use
`PWM_SCALE_SUM` (255 = regulator at its limit) and `CS_ACTUAL` against
`IRUN` to diagnose it, not `SG_RESULT`.

**Measured 2026-11-10 (M0, 300 mA, free run):** `SG_RESULT` is unstable only
below ~750 step/s (500 step/s: 68 ± 25, min 0). It is stable and rises
monotonically from 750 step/s to 17 kstep/s (139 at 1k, 353 at 4k, 427 at 17k),
with no DIAG. Homing band, at 40–50 mm/s: 40 mm drum 1.0–1.25k → 139–164;
20 mm 2.0–2.5k → 228–262; 10 mm 4.0–5.0k → 353–349. A true stall at high step
rate left `SG_RESULT` high, so SG cannot detect that loss; the stable free-run
signal is not stall detection. Gate `TCOOLTHRS` above the low-speed region and
ignore DIAG at spin-up and below 750 step/s.

The node reads `DRV_STATUS` and `SG_RESULT` at boot and on a DIAG event, and
polls **one** driver's `DRV_STATUS` every 250 ms in a round robin (`fly_loop`
`TmcStatusPoll`), so each axis is refreshed once per second. One register
frame is ~650 µs, so the worst-case interrupt mask is one read, and the poll
runs during motion. It feeds the 1 Hz health frame's `otpw`/`ot` masks and the
cached supply-loss mask (`tmc2209::supplyLostMask`, which declares loss only
after three consecutive failed reads, so a single lost frame does not drop a
held ball). `refresh()` (six registers, ~4 ms) is only for explicit bench
reads. On-demand `status` reads block the CPU for tens of milliseconds per
driver, which is acceptable at the bench but must not be used while motion is
playing.

#### 5.6.2 Wire contract

GPIO9 is the single half-duplex `PDN_UART` for all four drivers. It is UART1
RX. It is not a TX pin. The request is driven with SIO. PWM on GPIO9 does not
produce a UART frame. Do not move the wire to GPIO8 (status LED, UART1 TX),
GPIO4 (CAN RX), or GPIO20 (heater).

The baud is 250 kBaud (4 µs/bit). Both reply bytes are searched for 64
bit-times. A later byte is still contiguous, so an edge inside that window
and outside two bit-times is accepted on purpose: the bench rejected a
two-bit later-byte search (`0c2c65c`). Do not narrow the window in a
host-only change. `read_byte_8n1` is shifts and adds only.

An abort while the TMC is clocking never drives the line. An incomplete
request may be abandoned. A complete request or reply is waited out, then
the idle-high line is restored (`doc/lessons_learned.md`).

A write has no reply. `tmc_regs::write_verified` is the only verify path:
three attempts of read `IFCNT`, write, read `IFCNT`, success only when the
unsigned 8-bit delta is 1. It is not a BSP operation. `tmc_regs::write_gconf`
calls it and then reads `GCONF` under mask `0x1C7`. `CHOPCONF` is not read
back while the axis is moving. A failed read is not `SG_RESULT = 0`, not a
stall, and not a reason to write the register again. A dropped write is the
rare fault. The host stub injects read faults by default and write faults
only in the tests that name them.

The host stub (`tests/fly_bsp_stub.cpp`) is a register file for addresses
0–3 plus the DIAG latches. It does not call `tmc_uart_bits`, it has no byte
buffer, and it has no pin level. `SG_RESULT` is scripted by the test.
`stub_diag_edge` sets the rising-edge latch. `stub_arm_diag_during_sg_read`
sets it after the request is accepted and before the result would be stored.
The bit loop on the board polls between bits. The stub has no bits. That arm
is the whole of “becomes set before the reply completes”.

| `sg_read` condition | Result |
|---------------------|--------|
| Read fault armed | `ReadFail`. The output is unchanged. The latch is unchanged. |
| `stop_on_diag` and the latch is set at entry or before the scripted reply completes | `DiagAbort`. The output is unchanged. The latch stays pending. |
| `stop_on_diag` is false | The latch is ignored. The read completes. |
| Otherwise | `Ok` and the scripted `SG_RESULT`. |

`fly_bsp.h` is a struct of function pointers plus a `void* ctx`, and nothing
else: no latch, no position, no mask and no counter is stored in it. The
operations are `diag_pending` (does not clear), `diag_take`, `diag_sticky`,
`diag_clear`, `diag_level` (the live pin level, read-only), `sg_read`, one
`reg_read`, one `reg_write`, the stepper start/stop/abort/set_position/
stopped/enable/configure/position calls, one bank-wide `drivers_enable`,
`driver_ready`, `request_bootloader_reset`, and `now_ms`. Add an operation only
when a moved branch needs it.

Which of those calls runs, and in which order, is decided above the API.
`homing_core::applyEffects` is the one function that turns a phase result into
the ordered list; the firmware file that fills `Ops` performs one call per
function pointer and makes no decision of its own. The state a call reads or
writes is private to the implementation behind `ctx`: the driver on the board,
the stub on the host. A test that needs a pin level, an edge or a queue entry
sets it in that private model and reads it back through `Ops`; it never
assigns a field of `Ops`.

### 5.7 Homing and position reference

**Chosen reference:** the **ball-top (upper) mechanical stop**, detected by the
TMC2209 **StallGuard4/DIAG**. No separate endstop sensor. This is a design
choice under `FR-MOT-009`/`CON-006`; verify repeatability on the bench.

**DIAG routing:** all four DIAG are routed (Drive0–3: GPIO13/14/15/12). The
official config uses GPIO12 (Drive3 DIAG) as the Z endstop, so Drive3 StallGuard
and a separate endstop share that pin. For 4-axis StallGuard, all four are
available; do not use GPIO12 as both. See `boards/Fly-Micro4/Fly_Micro4_pinmap.md`.

**Derived homing requirements**

- The upward homing move shall use the **lowest current that reliably moves the
  ball**, to limit the force applied to the top stop and the ball/thread.
- If StallGuard asserts **immediately** — before a minimum travel/time — treat
  it as “current too weak / false stall”, not as the reference. Increase the
  homing current in small steps (e.g. 25 mA RMS) and retry, up to the normal
  run current.
- If the assert occurs after the minimum travel/time, accept it as the top
  reference. Stop, record home, restore normal current, and back off to the
  precaution offset.
- If the axis still asserts immediately at the normal run current, it is
  either already at the top (accept only after a confirmed stop) or jammed
  (fault). Do not keep escalating.
- A thread break or missed home is inferred if the step count exceeds the
  travel of the thread now installed before the reference (`NFR-REL-004`).
  A turn count stored for a thread that has since been exchanged is the
  thread-exchange case (`NFR-MAINT-002`), not that inference.
- The top stop and ball attachment shall be designed for the maximum homing
  force at the run-current cap.

**Procedure (the single homing path: CAN HOME, bench `home` and span double-home)**

1. Pre-down `pre_down_steps` (default 50 mm, derived from steps/mm) at the
   homing speed. The weight keeps the thread in tension and the lower endpoint
   is free; this lowers the weight, it is not a slack take-up. 50 mm keeps the
   measurement region clear of the stop even when the ball starts at the top.
2. Measure up over the lower part of the pre-down:
   `measure_steps = pre_down_steps − 5 mm in axis steps` (5,333 → 4,800 on the
   current 30 mm spool, 106.67 steps/mm). The 5 mm is mechanical and must be
   converted with the spool's steps/mm, not taken as a fraction of the
   pre-down; a 1/16 fraction gave only 333 steps (≈3 mm) on this rig, which is
   not enough. The margin is not optional: with the ball on the endstop a
   full-length Measure climbs back to the stop, puts the real stop inside the
   confirming Search prefix, and the Search lowers the level on the stop until
   `AdjustLimit`. `SG_RESULT` is sampled every 20 ms in the armed
   constant-speed window; the free band (min/max) accumulates from those
   samples only. The acceleration ramp and the deceleration/slow-speed tail
   are blanked for both the trip and the band: measured on the current rig,
   the ramp has 34..37 samples below the trip level and the Measure's decel
   tail collapses to 0..8 (35..37 below), while the armed window stays at
   194..256. A DIAG in the armed window is a false trip: back down to the
   Measure start, lower the DIAG level `2·SGTHRS` to
   `min(level, sg_min) − band/8`, and repeat the Measure (bounded by
   `max_adjust`).
3. A clean Measure retracts `measure_steps` back down to the Measure start.
   The endstop Search always starts from there, never from the top of the precaution
   region: an axis that started at the top would otherwise reach the stop
   during the Search's acceleration ramp, where DIAG is blanked.
4. Search up from the retracted position. The first `measure_steps` are the
   region the Measure just traversed and are known free: a DIAG there is a
   false trip. Lower SGTHRS, retract to the same start and repeat the Search
   (the Measure and Search lowers together are bounded by `max_adjust`,
   default 5). This is the verification of the first measurement against the
   real search. Past that prefix the first usable DIAG edge is the stop. The
   confirming Search arms immediately after the acceleration blank; the legacy
   40 mm settle gate is not applied to it.
5. Stop immediately, hold at the stop for `settle_ms` (default 10 s) so the
   pendulum settles, restore SpreadCycle, retract by `backoff_mm` true
   millimetres (default 60 mm) at the current microsteps, and mark the axis
   ready. The reversed double-home pre-retracts toward the stop by the
   pre-down, so keep `backoff > pre-down`.

**Back-down crawl.** The retract is not a single fast move. After the hold the
axis first crawls the first `kCrawlMm` (10 mm) over `kCrawlMs` (9 s) — about
1.1 mm/s — using the ramp generator (`stepper_configure` to the crawl speed and
acceleration before the finite start), then runs the remainder of the backoff
(`backoff_mm − 10 mm`) at the normal speed. The crawl is disabled when it would
cover the whole backoff (`crawl_steps <= 0 || crawl_steps >= backoff_steps`).
The next axis in a HOME mask starts homing while the current axis is still
crawling; the back-down is not a blocking pause for the rest of the mask.

**Direction.** A HOME frame's `[2]` direction byte (0 = firmware default,
1 = +, 2 = −) selects the search sign for the masked axes and is remembered on
the node (`homing::set_axis_up_sign`), so later position reports and MOVE_TO use
it. Axes never set keep the bench-measured `kAxisUpSign` wiring. The panel
stores the configured directions in non-volatile config (`axis_up_sign`) and
sets them from the ALIGN MOTORS screen.

The threshold is measured on every home; no per-axis `SGTHRS` is stored.

**SG ring.** One full step at 2000 µstep/s and 16 µstep is 16 µsteps and
takes 8 ms, so the torque ripple repeats every 8 ms. Ten milliseconds is
20 µsteps, 1.25 full steps. At `steps/mm = 200 × microsteps / C` the speed is
`0.625 × C` mm/s: 18.75 mm/s and 0.1875 mm per 10 ms on the c30 spool (C = 30
mm), 50 mm/s and 0.50 mm per 10 ms on the c80 spool (C = 80 mm). `78 mm/s` is
the old 40 mm diameter drum (`0.625 × 124.8 mm`). Do not put 78, 125.7, or
π×40 into the ring, a test, or a comment. A 10 ms bucket does not smooth the
ripple. The deadband does. Do not widen the bucket to hide it.

`kBucketMs = 10` and `kRingBuckets = 100` (`10 × 100 = 1000`). The open
bucket collects for 10 ms and stores one average, `(sum + count/2) / count`.
There is no open bucket until the first sample. The constructor does not
start a window at time 0. An empty bucket copies the previous average once a
bucket has already completed. The threshold is the completed bucket that is
1 s old, at `(head − 100) mod 100`. The open bucket and the newest completed
buckets are not the threshold. `sg_ring_delayed` stays false until 100
buckets are complete.

Poll order is roll, then at most one decision when that roll closed a bucket
and a delayed value exists, then the sample. One roll is one decision even
if several buckets closed. A failed read does not enter the bucket.

`sgthrs_decision` uses `adaptive_sgthrs_free_mean`: DIAG fires at
`SG_RESULT <= 2 × SGTHRS`, and the register byte is `(free_mean + 2) / 4`,
clamped to 0…255, and 0 when `free_mean < 4`. The pinned points are 226→57,
180→45, 103→26, 4→1, 3→0, 0→0. Candidate 0 is Hold: do not write 0 over the
bootstrap. A byte change of 1, 2, or 4 is Hold (`kSgthrsDeadband = 4`, which
is 16 counts of `SG_RESULT`). A change of 5 writes. Bootstrap `SGTHRS` is 90
until the ring has 1 s of samples. 90 is not rewritten at the start of the
search. The search calls `write_verified` only on Write. A failed write
leaves the stored byte unchanged and is not retried inside the same bucket.
The search calibration's `adjust_sgthrs` sits on top of this byte. Do not add
a third scale, and do not add a test whose only oracle is today's
`adjust_sgthrs` constant.

`homing_core::evaluate` is the 8-parameter function. `sg` and `sg_valid` are
not parameters. There is no `homing_core::step`. The software compare does
not accept a home. The accept is the DIAG latch, or `DiagAbort` of the SG
read, which is the same latch.

**DIAG observation.** The only legal sample is the RP2040 IO-bank
rising-edge latch (`GPIO_IRQ_EDGE_RISE`), or the sticky flag stored when that
latch is accepted. `gpio_get` and `digitalRead` of a DIAG pin are forbidden,
including logs, the health frame, the bench `diag` command, and
`printDriver`. Health and the bench print read the sticky bit. They must not
take the edge. A high pin with no latched rise does not abort a transfer and
does not accept a home. A latch that is set still aborts once the pin has gone
low. `diag_clear` drops the latch and the sticky bit. An `SGTHRS` write does
not clear by itself. The search clears the latch once, when the detection
window opens, so an edge from the ramp cannot accept. An edge after that
clear stays pending. `cal_start_steps`, `cal_end_steps`, `monitor_sg`, and
the bench `home` `[mon]` argument are gone. `MC_HOME_FLAG_MONITOR_SG` stays
on the wire. The node ignores the bit. The trace is always recorded.

There is no CAL frame. Drum circumference is `MC_PARAM_DRUM`. Span is the
span report.

**Band-calibrated Measure/Adjust/Retract (2026-12-02).** The Measure is a
bounded copy of the Search over the lower 15/16 of the pre-down region. It
starts at the bootstrap SGTHRS and only lowers the level, by
`min(level, sg_min) − band/8`, when a DIAG shows the free band reached it. A
clean Measure retracts to its start before the Search. The confirming Search
re-traverses the measured prefix; a DIAG in that prefix is a false trip
(lower, retract, search again) and a DIAG past it is the endstop. Before this
change the Search started at the Measure end (the top when the start was the
top) with the remaining cap, so the acceleration ramp ran into the stop and
the first measurement was never checked against a real search.

**The Measure clearance (2026-12-03, hardware).** A home started with the ball
on the endstop, the pre-down 5,333 steps, and the Measure the full 5,333; the
Measure climbed back to the stop. The Search then found the stop one step
inside its confirming prefix and treated it as a false trip, lowered the level
five times and faulted `adjust limit (still tripping)` with the motor left
holding against the stop. The first fix used 1/16 of the pre-down (5,333 →
5,000, 333 steps ≈ 3.1 mm); on hardware it accepted at 5,312/5,314, i.e. only
312–314 steps (≈3 mm) of clearance, which is not mechanically sufficient. The
Measure is now `pre_down − 5 mm in axis steps` (5,333 → 4,800 at
106.67 steps/mm; the same pre-down on a 64 steps/mm spool → 5,013), so the
clearance stays 5 mm whatever the spool. Host coverage: HC17 reproduces the
full-measure fault (known-bad), HC18 accepts the stop with the 5 mm Measure,
HC19 checks the spool conversion. **Measured 2026-12-03:** the 5 mm build
(`measure=4,800`) accepted from the top at 5,314 — 514 steps (≈4.8 mm) past
the prefix — with `ok home_steps=6400` and no adjust. The earlier 1/16 build
(`measure=5,000`) accepted at 5,312/5,314, only ≈3 mm past, which is why the
margin was raised.

**Blank windows from the recorded `SG_RESULT` (current rig, 20 ms samples).**
The `tests/fixtures/homing/current/` files hold the Measure run and the Search
run; `tests/test_homing_replay.cpp` splits them and checks the windows:

| run | cap (steps) | ramp below trip | armed SG | decel tail below trip |
|-----|------------:|----------------:|---------:|----------------------:|
| AX0 Measure | 5,333 | 37 | 210..238 | 35 |
| AX0 Search | 6,370 | 36 | 210..238 | 0 |
| AX1 Measure | 5,333 | 37 | 210..242 | 35 |
| AX1 Search | 6,424 | 37 | 210..242 | 0 |
| AX2 Measure | 5,333 | 35 | 194..256 | 37 |
| AX2 Search | 14,688 | 34 | 192..254 | 0 |

At 2000 step/s and 2000 step/s² the accel blank ends at 1020 ms (1,040 steps)
and the decel zone is `speed²/(2·accel) + 1000` = 2,000 steps. The Measure's
decel tail drops to 0..8 while the armed window is clean; that is why the band
and the confirming window both use only the armed window. The Search trace's
decel tail stays in the free band because that trace is a free run, not the
stop approach; the blank is still applied there.

**Measured 2026-11-10 (M0, 300 mA, free run):** the usable window starts at
~750 step/s. `SG_RESULT` is stable and monotonic above it (1k: 139; 2k: 229;
4k: 353; 17k: 427); below it the value collapses to 0. At 40–50 mm/s the
homing band is 139–164 (40 mm), 228–262 (20 mm), 353–349 (10 mm), all inside
the stable region. Gate `TCOOLTHRS` above ~750 step/s and ignore DIAG at spin-up
and below it. Free run only: a high-speed stall leaves `SG_RESULT` high, so SG
is not a motion sensor. The hard-stop/repeatability half of G4 is still
unmeasured (the rig is not built); do not hard-code the homing threshold yet.

**Implemented 2026-11-15; adaptive threshold 2026-11-20; policy moved above
the BSP 2026-12-04** in `lib/homing` (policy over `fly_bsp::Ops`, one
`homing::Controller` the loop owns) with the pure decision logic in the
host-tested `lib/homing_core`. `rp2040/src/hw_untested/` holds no phase
decision any more; `main.cpp` fills the controller's callbacks. The notes below record the historical
search-only path at their date; the current path is the single Measure/
Retract/Search procedure above. The search runs at the normal run current
(300 mA on the bench) in StealthChop at 2000 µstep/s with
`TCOOLTHRS = 0xFFFFF`. The old `800000/speed_hz` gate (400 at 2000 step/s)
closed StallGuard completely on this rig: **measured 2026-11-20**, 400
produced zero DIAG edges at the stop while `0xFFFFF` produced 69 in 3 s.

The procedure above is the only homing path: CAN HOME, bench `home` and the
span double-home all run it. Geometry uses
`steps/mm = 200·microsteps/circ_mm`; the search cap uses
`(span + 1)·200·microsteps`. There is no separate search-only or free-running
mode subject to a fixed ignored window.

**Measured 2026-11-20** (300 mA, 2000 step/s): AX0 cal 214..248 → thr 208,
`SGTHRS` 104, accept 58,556; AX1 216..238 → 212/106, accept 94,010; AX2
62..124 → 50/25, accept 57,606. All accepted on `pin` (the DIAG level), not
the SG fallback. The old fixed 180 was wrong for AX2, whose free SG is
48..138: it accepted at 1,308 steps. Free dips during long searches (AX1 82,
AX2 44) are shorter than the 10 ms hold. The lower endpoint is free: the 3 cm
pre-down lowers the weight and the up search raises it, so the thread stays
in tension under the weight throughout. The Measure is bounded by
`pre_down − 5 mm`, so the 5 mm clearance holds whatever the start distance.

The TMC2209 `SG_RESULT` read still fails a few percent of the time while
stepping (58 of 1,440 reads on the c100 home, 0 in 1,393 at AX0 after the
bit-bang moved to RAM); the EMA is held through a failed read. `CHOPCONF` is
kept in a firmware shadow because its read fails ~7 of 8 times. The log
prints `sg`, `sg_ema`, `thr = 2·SGTHRS`, `sg_min`, `sg_max`, `sg_fail`,
`pin`, `ev`, `sgs`, `diag` and the `cal` line; the accept prints
`src=pin|ev|sg`.

The finite move is capped at 256,000 steps (80 turns) and 180 s by default;
the per-axis span `N` (endstop-to-endstop rotations, set by the panel or
`span <axis> <turns>`) overrides the cap to `(N + 1) × 200 × microsteps`
(3200 steps per turn at the default 16 microsteps) and the timeout to the
search time plus 10 s. It is a `FastAccelStepper::move()`, not
a continuous run, so the PIO stops at the cap even if the CPU wedges.
Commanded travel comes from the trapezoid (`homing_core::travelAt`).
`getCurrentPosition()` is not called in the search loop, and it is not called
on the accept path: that read drains the Pico PIO RX FIFO and stalls the
loop. `forceStopAndNewPosition` also suspends the next command, so the
backoff move is dropped. The accept stops the generator and rebases with
`setCurrentPosition`. At the 2026-12-04 audit the firmware still called
`forceStopAndNewPosition(0)` on abort. Replacing that call is
`doc/todo/rp2040-e06-stepper-rebase.md`. The normal current and SpreadCycle are restored
and the axis backs off 60 mm. A CAN HOME mask is homed sequentially. The direction is
`up_sign = {-1, +1, +1, -1}` for AX0..AX3 (`lib/homing`, `kAxisUpSign`);
AX3 follows AX0's wiring until measured. The bench procedure parks at the bottom before a flash:
drive down, then disable.

**POSMAP has two consumers.**  The PARAM/POSMAP frame feeds both the node's
RX filter (which motion fields this board owns) and the show engine's
window-activation map.  Keep the two copies in step: if the show engine still
sees every position as unassigned, it buffers the board's motion frames but
never activates an axis, and the 256-window ring overflows as an UNDERRUN
about 7.7 s after play.  The rp2040 `playback::set_posmap()` call from
`can_node::apply_posmap()` is the link.

**Panel double-home.** A HOME frame with mode 1 runs the same measurement on
one axis: home to the top (position zeroed), home again from the opposite
winding direction, and read the commanded position at the second accept
before it is zeroed. The first home starts in the axis mechanical `up_sign`
direction (toward the top) and the second uses the opposite winding; the old
hard-coded `-1/+1` pair only matched axes wired with `up_sign = -1` and
produced a near-zero span on the others. The reverse home's search starts at
the first home's backoff rest and pre-downs `pre_down` along its search
direction (away from the top), so its accept travel is `N − backoff −
pre_down`; the node adds both distances back to recover the full excursion
`N`. An accept larger than the configured travel cap is not a measurement —
the search itself is capped — and the sequence fails there instead of storing
a plausible-looking span.

It then runs the two fast moves and one final home. After the reverse home
the axis rests backoff below the top **in the wind-up wrap**: the thread is
rewound, so rotating in the winding direction raises the load and the
opposite direction pays it out. The fast drop must pay out — from backoff
down to the bottom at `N/2`, i.e. `N/2 − backoff` steps — and the bottom
turnaround flips the wrap, so the fast rise continues in the same motor
direction, now winding up, to `pre_down` below the top: `N/2 − pre_down`
steps. The direction of each fast move is therefore derived from the wrap the
sequence deterministically leaves the axis in, not from "position increases
downward": the hard-coded positive pair was only the payout direction in the
unwound wrap and, after the reverse home, wound the thread up and drove the
ball into the top endstop at full speed (bench 2026-12-29). StallGuard
cannot bound these moves — a stall at fast speed leaves `SG_RESULT` high, so
no sensed stop exists for them — so the bound is arithmetic: each fast move
is at most `N/2` steps, from the measured stroke. The final home is a normal
band-calibrated home: pre-down, Measure, retract, then the forward Search
toward the top in the normal (unwound) wrap; the pre-down/retract are the
normal calibration moves, not a second reverse home. That leaves the axis at
the normal post-home backoff with a well-defined reference, not at the
bottom, and only then stores `N` and sends the type-1 span report. The fast
moves use 0.3 m/s and 0.5 m/s² converted with the axis steps/mm; the larger
spool has the larger load torque, so these stay conservative.
panel stores the reported turns in NVS (`ssspan` key `n`, per board and axis)
and passes `ceil(N)` back in the `max_turns` field of every later HOME, so a
normal home keeps the cap that covers the full excursion. The Motor screen
shows the last `SPAN AXn` turns and thread length. A zero (no successful
double-home for that axis) is shown by the panel as `turns 0` and the node
uses its default 80-turn / 180 s cap; the log line
`no stored span, default search cap` marks that case.

**Doubled-drive span and the bottom origin (measured 2026-11-22).** The upper
stop is the only hard reference. From it, running in one direction lowers the
weight to the bottom turnaround and, without reversing, raises it back to the
same stop. Let `N` be the spool rotations for that full excursion and `C` the
spool circumference: the bottom lies `N/2` rotations from either approach and
the one-way thread length is `L = N·C/2`. Each of those rotations moves the
load by `C`. `L/N = C/2` is the average over the round trip, not the travel
of one revolution (`doc/mechanical_analysis.md`, Doubled drive). `SG_RESULT` is lower on the ascent (gravity-opposed) than on the descent
(gravity-assisted): 2–5 counts on AX0/AX1 and 12–13 on AX2 (table below). The
turnaround step mirrors this (AX1: ≈182 → ≈179), and the second arrival at the
upper stop is a sharp sustained collapse (≈50 or less). The turnaround is **not** a homing
edge. Measure `N` by:

1. home to the upper stop (StallGuard);
2. in the back-off direction, run at the homing speed in StealthChop with
   `TCOOLTHRS = 0xFFFFF`, `SGTHRS` low enough that DIAG stays silent during the
   free run (this only keeps the trace clean; it is not the homing threshold),
   and `monitor <axis> <s> 50` sampling `SG_RESULT`;
3. stop at the sustained collapse; `N = (back-off + run)/3200` rotations;
4. run back `N/2` in the opposite direction. That point is the bottom and the
   origin of the show coordinate: a position `+p` and `−p` from it give the
   same height, with the thread wound in opposite directions. The bench
   console keeps the raw counter at the stop (`home_steps = ±back-off`), so the
   bottom reads `±N/2 × 3200`; the node should zero the counter after the
   pull-back.

Measured with the settled spools (30 / 100 / 125.7 mm circumference):

| Axis | Spool | `N` (turns) | `L` (m) | Notes |
|------|-------|------------:|--------:|-------|
| AX0 | c30, metal thread | 98.69 | 1.48 | 300 mA; post-fix free-mean threshold |
| AX1 | c100, garn | 36.21 | 1.81 | 600 mA; 300 mA free dips to ~140 |
| AX2 | d40 (Ø 40), garn | 28.71 | 1.81 | 300 mA; post-fix free-mean threshold |

The post-fix values are the three clean double-homes on 2026-11-22; `L` is the
one-way thread, `N·C/2`.

**Repeatability, ten homes per axis (measured 2026-11-22).** One initial home
establishes the upper stop; each rated home then alternates the winding
direction and runs the full down-and-up excursion back to that stop, with the
SG trace recorded. `N` is the excursion in turns, `L = N·C/2` the one-way
thread. Ten homes per axis, no faults:

| Axis | Spool | `C` (mm) | clean `N` (turns) | `L` (m) | `L` std (mm) | `L` range (mm) | run-on |
|------|-------|---------:|------------------:|--------:|-------------:|---------------:|--------|
| AX0 | c30, metal thread | 30 | 98.767 ± 0.117 (8/10) | 1.4815 | 1.8 | 5.1 | 2: 1.491/1.492 m |
| AX1 | c100, garn | 100 | 36.095 ± 0.116 (9/10) | 1.8048 | 5.8 | 16.2 | 1: 1.850 m |
| AX2 | d40 (Ø 40), garn | 126 | 28.744 ± 0.017 (10/10) | 1.8109 | 1.1 | 2.8 | 0 |

The mean is over the clean homes; `std` is the sample standard deviation.
These means agree with the single-shot values above (98.69 / 36.21 / 28.71)
within their run scatter. **AX2 is the only axis whose endstop repeatability
is usable as-is** (1.1 mm std, 2.8 mm range). AX0/AX1 are not: two AX0 homes
and one AX1 home ran on past the usual drum angle by 0.6–0.9 turn (10–45 mm of
`L`) before the accept. The extra travel runs at the free SG level and the SG
falls only in the last few samples before the accept: the drum turns on at
the SG level of the free movement while the sphere is already at the stop. It is not a
threshold miss, and the load stop is still detected.
The AX0/AX1 mechanical endstop/drum therefore needs a fix (or a load-side
endstop) before it is a production reference; AX2 can keep the sensorless stop.
One AX0 home was interrupted by a host sleep after the firmware home had
completed; its trace is kept as `run08_sg_incomplete.csv` and the home was
re-measured, so the ten values are from ten completed rated homes plus that
re-measurement. Raw traces and per-run tables:
`doc/bench/homing_repeatability/20261122/`.

**32 µstep trial (measured 2026-11-22).** Re-ran the ten-home series at 32
µsteps (MRES = 3; 4000 µstep/s, 128000 µstep/s², the same physical speed as
2000/64000 at 16). AX0: 10/10 full, 99.046 ± 0.267 turns with four elevated
runs (99.23–99.43); the 16 µstep series gave 98.902 ± 0.302 with two. AX2:
two attempts from a clean top produced four and six false top accepts at
0.57 turn (`src=pin`/`sg`) between the full homes; the full subsets are
28.764 ± 0.007 and 28.806 ± 0.031 turns against 28.744 ± 0.017 at 16 with
10/10 full. AX1 ran four homes (36.79 ± 0.47) before an unrelated thread
break ended the series. 32 µsteps gives no repeatability gain and adds an
AX2 top-slip/false-short mode; the 140 kHz step-rate headroom is not used
(the homing runs at 4000 µstep/s). Stay at 16. Data:
`doc/bench/homing_repeatability/20261122_32ustep/`.

**4 µstep trial (measured 2026-11-22).** Same series at 4 µsteps
(MRES = 6; 500 µstep/s, 16000 µstep/s², same physical speed). AX0: 7/10
recorded before the run was stopped, 99.2–99.8 turns (16: 98.90; 32:
99.05), no false tops but the highest N. AX2: 4/10 false top accepts at
0.57 turn; the full runs are 28.80–28.85 turns against 28.744 at 16 with
10/10 full. AX1 with the new metal thread: **10/10 full, 34.626 ± 0.042
turns (L 1.7313 m, std 2.1 mm, range 6.5 mm), no false tops**; the old
garn 16 µstep AX1 was 36.095 (L 1.80 m, 5.8 mm). The 4 µstep result is
axis/thread-specific: clean on the AX1 metal, but a top-slip/false-short
mode on the AX2 and the highest N on the AX0. The 500 µstep/s is inside
the 20 kHz input and the SG full-step rate; the finer step did not buy
speed. The 16 µstep default stays for AX0/AX2; the AX1 metal is clean at
4. Data: `doc/bench/homing_repeatability/20261122_4ustep/`.

**`SG_RESULT`, descent vs ascent (measured 2026-11-22).** Every rated home
descends from the upper stop to the bottom turnaround and ascends back to the
same stop. Means over the ten homes per axis, split by winding direction:

| Axis | winding | descent SG | ascent SG | ascent−descent | turnaround step | tail mean | tail min |
|------|:-------:|-----------:|----------:|---------------:|----------------:|----------:|---------:|
| AX0 | −1 | 228.1 | 226.5 | −1.6 | −1.2 | 221.5 | 134 |
| AX0 | +1 | 228.3 | 223.5 | −4.8 | −0.6 | 214.4 | 118 |
| AX1 | −1 | 182.8 | 179.0 | −3.8 | −1.9 | 174.0 | 82 |
| AX1 | +1 | 181.9 | 178.3 | −3.6 | −2.5 | 174.1 | 92 |
| AX2 | −1 | 104.6 | 91.7 | −13.0 | −9.9 | 90.8 | 44 |
| AX2 | +1 | 106.8 | 94.6 | −12.2 | −9.4 | 91.3 | 56 |

The ascent is always below the descent, as expected for the gravity-opposed
half: 2–5 counts on AX0/AX1, but 12–13 counts (about 12 %) on AX2. The winding
direction (+1/−1) changes the free level by about 2 counts, so the
descent/ascent split is the direction effect that matters. AX2's larger
asymmetry does not hurt its repeatability: its endstop span is the tightest and
all accepts are `src=pin` with 2–4 ms from DIAG to stop. On AX0/AX1 the
asymmetry is small and the weakness is the endstop run-on above.

The free-region minimum (between the stops, only the sphere's weight on
the thread) is 160 (AX0),
170 (AX1) and 58 (AX2) counts against `thr` 114 / 92 / 50: false-accept
margins of 46 / 78 / 8. `thr` is half the free mean, not a margin to the
minimum, which is why AX1's 170 sits so far above its 92. AX2's mechanics are
the best of the three, but its false-accept margin is the thinnest: the free
dip (58) and the stop collapse (44–56) nearly meet, so the accept relies on
the collapse being sustained rather than on amplitude. Re-check this margin if the AX2 drum,
thread or current changes.

**Recordings as host fixtures (2026-11-22).** The 30 traces back
`tests/test_homing_repeatability.cpp` (fixtures under
`tests/fixtures/homing/repeatability/`). The test derives `thr` from the
recorded free calibration window (`30·3200/C .. 40·3200/C` drum steps) with
`adaptive_sgthrs_free_mean()` and matches the recorded `thr` in 30/30. It
replays the rows with DIAG low, injects one synthetic DIAG at the recorded
`accept` travel, checks that nothing earlier accepts, that the injected edge
does, that `N = accept + backoff − pre_down` matches, and that the three run-on
rows stay classified as run-on. It also injects a DIAG inside the settle,
acceleration blank and deceleration zone and expects `Continue`.
`tests/test_homing_repeatability.cpp` keeps the fixture check.

The trigger is not in the rows. Replaying `homing_core::evaluate` with the sampled
SG (instantaneous or EMA) against `thr` accepted in only 5 of 30 traces (3 with
strict `<`); in the other 25 the sampled SG never reaches `thr`. The accept
follows the last sample by 0–116 steps (median 22; up to 58 ms), and in 25
traces that last sample is strictly above `thr`: the DIAG edge lies in the
20 ms sampling gap. The firmware accepts on the ISR-latched DIAG (`pin`/`ev`)
or a held level; the AX2 log is all `src=pin`. The trace is deliberately
gated at 20 ms (`kSgSampleMs`), not at the ~2 ms SG-only read: a 2 ms
full-search trace needs ~88,000 entries (~0.7 MB) for AX0 and does not fit the
80 kB ring. `TRACE-10X` therefore feeds each row's SG through the production
`sg_trip` and `evaluate`; a row-level trip is the accept, and where no row
crosses the recorded accept is the inter-sample latch and its gap is checked.
To replay the real edge, record `pin`, `ev`, `sgs` and the effective `diag`
with each row (or a row per ISR edge).

**Per-full-step SG and DIAG acceptance (measured 2026-11-22).** `SG_RESULT` is
not constant during a stall. At 1/16 microstepping and 200 full steps/rev the
step is 16 µstep, so at 2000 µstep/s the load torque changes every **8 ms**:
part of each full step pulls the weight up, the rest lets it down. With AX0's
axle stopped (known contact 6,000 steps after the preceding back-off) SG swung
**50..156** between samples against **210..250 free**. The first sample below
the free band was 812 steps (~0.4 s) after contact, and the remaining 6,000
commanded steps were lost with the axle stationary. A home stops at the first
eligible low phase, 812 steps after contact; the test continued to 6,000 to
characterise the stall. The stop's high phase (156) is within 4 counts of
the free ripple trough (160), so only the low phase (50) is separable: the
0.4 s press is inherent to the SG contrast, not a threshold choice. This
stall is distinct from the run-on: the run-on traces run at the free SG
level (~224), i.e. the drum turns without the stop reaction (the sphere is
already at the stop), not a stall. A 50 ms monitor aliases this. One `SG_RESULT` read costs **1.5..1.9 ms** (a full register refresh
8.6..10.7 ms; the 250 kBaud wire time is only ~0.6 ms), so an SG-only loop at
~2 ms resolves the 8 ms period (~4 samples/step).

The threshold must be derived from the **free** movement, not a fixed count.
The implemented rule is `2·SGTHRS = free_mean/2` (`SGTHRS = free_mean/4`),
where `free_mean` is the mean `SG_RESULT` over the 30..40 mm calibration
window. The recorded free means are AX0 226, AX1 183, AX2 100; the free
minima over the 30 homes are 160, 170, 58. Those minima are the sampled low
phase of the 8 ms ripple, not a sustained trough: AX0's sampled free minimum
is 160 in 4/10 runs and 210–214 in the other 6 while its free mean stays
227–229, and the hits are scattered along the ascent every few samples. A
min-based threshold is therefore phase-dependent unless the free minimum is
measured at the 2 ms SG-only rate; the mean is stable. Half the mean
(114 / 92 / 50) sits
below every free dip; the sampled stop minima are 118 / 82 / 44, and the ISR
edge catches the sub-sample dip that crosses the threshold (AX0's sampled stop
stays just above 114). The earlier `free_min − 20 % span` placed the level
only a few counts under a flat free signal (AX1 172–190 → 170) and was crossed
by free dips; a `median − 25 %` variant was still crossed by AX2's 58–62 dip
(`thr` 77). The mean rule is the one that passes all three recorded runs. It is
a fixed fraction of the level, not of the spread, so the margins differ: AX1
has 78 counts to its free minimum and ~10 to the stop; AX2 has 8 and ~6. A
level midway between the sampled free minimum and the stop would be ~126
(AX1), ~51 (AX2) and ~130–139 (AX0), which would balance the two margins; the
mean rule is more conservative on AX0/AX1 and marginal on AX2. An 80 %-of-mean
level is above AX0's and AX2's free minima (160 and 58) and would
false-accept; 80 % of the sampled free minimum is 128 / 136 / 46, which needs
the true 2 ms free minimum to be within margin and leaves AX2 only 2 counts to the
stop.

The 10 ms `stall_hold_ms` in `homing_core` resets whenever `diag` drops
(`diag_seen = false`), so it is a *continuous* requirement. The DIAG pulses of
a real stop repeat every 8 ms with gaps, so a continuous 10 ms hold is never
satisfied and the accept falls back to the slow SG-EMA path — the delayed
press. `stall_hold_ms` is removed. Instead, DIAG is **blanked through the
acceleration ramp** (`accel_blank_ms = speed_hz/accel_hz2 + margin`) and through
the finite move's deceleration tail, so the false positives at speed change
cannot be seen. After those windows the accept is the **first usable DIAG edge
(0→1) or the live level held high on that poll**; there is no hold, duty count
or majority test. The level is read on every Search/Measure poll because a stop
that keeps DIAG high after the window-open latch clear raises no new edge
(`doc/todo/hostgate-05`). The legacy `stall_ms·2 ≥ elapsed_ms` and free-time
gates are removed with it.

**Bench SG trace (2026-11-22).** `homing.cpp` keeps the last search in a
position-stamped ring: 10,000 entries of `(commanded travel, SG_RESULT,
2·SGTHRS)`, one per successful 20 ms read (~50/s, 200 s), cleared at each axis
home. `home log` dumps `traveled,sg,thr`; `home log clear` resets it. The ring
costs 80,000 B, taking static RAM to ~110 KB (42 %); the remaining 256 KiB app
RAM stays for stack/heap (`doc/memory_map.md` §6). The recorded runs are kept
under `tests/fixtures/homing/post_fix/` and `pre_fix/` with per-axis JSON
parameters. `post_fix` is the passing baseline (three clean double-homes,
N = 98.69/36.21/28.71); `pre_fix` keeps the failing AX1/AX2 runs (AX1 home 1
false-accepts at 1,368 steps, AX1/AX2 home 2 stop at the bottom, N =
18.20/14.50). The host test `tests/test_homing_trace.cpp` computes
`N = (last_travel + backoff − pre_down)/3200` from each home-2 trace, requires
`post_fix` to match the rig span and keeps `pre_fix` as the known-bad baseline.

**Timing:** home one axis at a time or four in parallel per board; run boards
in parallel over CAN. The official sensorless-homing reference uses
**40 mm/s**; at that speed a 2.0 m search is 50 s. The 60 s figure
(`FR-MOT-019`) is a target, not a limit on the search (`FR-MOT-010`). Use
40–50 mm/s and verify StallGuard repeatability; the earlier 0.1 m/s figure
is faster but may be too fast for reliable StallGuard.

The official config drops the current to 0.7× run current during homing. This
firmware instead stays at the run current and adapts the SG threshold, so a
per-axis low current and a raised-current retry are not needed.

`FR-MOT-009` requires exactly one position-reference endstop per axis; a hard
stop plus StallGuard is the detection method. If a physical sensor is ever
required, the Fly-Micro4 needs one endstop input per axis; the board routes
DIAG, not separate endstops, so that would be a wiring or carrier change.

The node needs a persistent per-axis calibration (steps/mm, drum radius,
winding scale, home offset, `SGTHRS`, homing current). Reserve a flash
sector or use a small key-value store; document the wear/erase strategy.

### 5.8 Fault handling and precaution

| Fault | Response |
|-------|----------|
| CAN sample timeout | Decelerate to rest, hold, report |
| Buffer underrun | Same; do not extrapolate indefinitely |
| Sync timeout | Hold last position; stop after a bounded time |
| DIAG stall/overtemp | Hold that axis/board, report; do not silently retry into a jam |
| Lost steps suspected | Re-home that axis; if repeated, fault the board |
| Bus-off/wiring | can2040 has no automatic bus-off; detect via error/timeout and hold/stop |
| Node reset | Drivers disable; master re-homes; log |
| Firmware update | UF2 over USB-C gives recovery but not rollback. `NFR-MAINT-004` also requires integrity verification and rollback on failure: add A/B images or a known-good image with a hash check if the requirement is enforced |
| E-stop | Hardwired power removal; all nodes lose drive power |

The CAN protocol is **not** a precaution function. The red button removes drive
power (`FR-MOT-011`); software only provides orderly stops.

#### 5.8.1 Local status LED (D5, GPIO8)

`FR-MON-005` requires a local OK/fault indication. The Fly-Micro4 has one free
single-colour LED, **D5 on GPIO8**, active high. D1–D4 are heater and fan
indicators tied to the `HEAT0`, `BED`, `FAN0` and `FAN1` drive nets; they are
not free status outputs. The RGB header on GPIO11 is a connector only: no RGB
LED is fitted and no WS2812/PIO driver is used. This LED is the local
maintenance indicator, separate from the operator-facing global indicator
(`FR-MON-006`).

The pattern is table-driven and non-blocking. It must not delay CAN, stepping
or the main loop. Timings are `on/off` in milliseconds.

| State | Pattern | Period | Meaning |
|-------|---------|-------:|---------|
| Boot | 500 on, then off | one-shot | self-test / firmware started |
| Unidentified | 100/200, 100/200, 1400 off | 2 s | no board ID yet |
| Idle, primed | 50 on, 1950 off | 2 s | OK, alive, waiting |
| Homing | 250 on, 250 off | 0.5 s | busy homing/startup |
| Playing | 50 on, 9950 off | 10 s | OK, running |
| Holding | 100/200 × 3, 1100 off | 2 s | controlled stop, awaiting command |
| Fault | 100 on, 100 off | 0.2 s | fault, latched |

The mnemonic is **1 pulse = OK, 2 flashes = no board ID, 3 flashes =
stopped, slow blink = homing, fast blink = fault, solid 0.5 s = boot, slow
heartbeat = running**. Healthy states stay quiet; only exceptional states draw
attention.

State mapping:

- Reset: `Boot` → `Unidentified`. The board ID is RAM
  (`Fly_Micro4_addressing.md` §2), so every cold start begins unidentified.
- `ASSIGN` received: `Unidentified` → `Idle`.
- `HOME`: `Idle` → `Homing` → `Idle` or `Fault`.
- First motion window: `Primed` → `Playing`.
- Stop, lost master or buffer underrun: `Playing` → `Holding`.
- Any fault, bus-off or driver fault: → `Fault`, latched until reset or an
  explicit fault clear.
- `Fault` overrides every other state.

Implementation requirements:

- `status_led::init()` configures D5; `status_led::set(state)` selects a
  pattern and restarts it; `status_led::set_mc_state(state)` maps the type-3
  status state; `status_led::clear_fault()` releases the fault latch;
  `status_led::tick(now_ms)` advances the pattern from the main loop. No
  `delay()`, no PIO and no hardware timer.
- `set(Fault)` latches. Other states are ignored until `clear_fault()` or a
  reset.
- A 5–10 ms tick resolution is sufficient; the shortest pulse is 50 ms.
- Do not drive the LED from the CAN ISR or the FastAccelStepper callback. Set
  the desired state from the protocol/main-loop context.
- The existing “flash on every CAN frame” behaviour in `main.cpp` is not part
  of this scheme and is removed.
- Timing tolerance is ±20%. The pattern table is pure and can be host-tested
  if the engine is moved into `lib/`.

#### 5.8.2 Node loop and the runtime endstop

One iteration is `fly_loop::iterate(ops, runtime, homing, state)` in
`lib/fly_loop`. It gathers the facts through the BSP and the lib modules,
runs `fly_loop::poll`, applies the effect list in order, and returns the
pace. `main.cpp` supplies only a `Runtime` of adapters (CAN, USB console,
log sink, MCU temperature) and `loop()` is the call to `iterate` plus
`delayMicroseconds`. The 250 µs / 1 ms choice is pacing and is the return
value. The host test `IT1`/`IT2` runs one iteration without Arduino; the
effect order is `doc/todo/hostgate-08`.

One iteration, in order:

- A DIAG guard runs only while homing is idle, and it runs before playback,
  sine, and homing poll. `fly_precaution::guard_on_diag` is pure. It takes the
  latch mask and the mask of axes that are running. It does not take
  callbacks, and playback, sine, and span are not BSP operations.

  | Field | Meaning |
  |-------|---------|
  | `abort_mask` | Running axes whose latch is set. The wiring aborts those steppers. |
  | `invalidate_mask` | The same axes. The wiring clears those home bits. |
  | `stop_generators` | True when `abort_mask` is non-zero. Stop playback and sine, cancel span. |
  | `fault` | True in that same case. Node state becomes `FAULT`. |

  An edge on an axis that is not running is an empty action. The policy
  does not read position.
- `tmc2209::poll` is absent while homing is busy.
- While a bootloader entry is pending, the only effect is
  `fly_precaution::bootloader_step` (`doc/katapult_whitepaper.md` §3).
- Supply loss is sampled once a second, and only when the drivers were
  ready and nothing is homing, spanning, playing, running sine, or
  stepping. The effect is disable every axis, clear ready, and
  `WAIT_DRIVER`. A later sample with supply present clears the lost flag
  and sets ready to 0 so the idle retry brings the drivers up. It does not
  enable the axes.
- `MOTOR_DISABLE` cancels homing, span, playback, and sine, then disables
  the mask. `MOTOR_ENABLE` does not cancel.
- A jog or move-to stops playback and sine, plans the move, and enables
  exactly the axes it plans to move before starting them: `begin()`
  disables every output at boot, and HOME and sine auto-enable, so a manual
  command auto-enables its own axes too — otherwise the state machine runs
  and the counter counts while the ball hangs. The enable never fires for
  an unready driver, and a frame with no plan enables nothing.
- A HOME frame stops playback and sine, then starts span or homing.
  `HOMING` is set only when that start is accepted. A rejected home leaves
  the previous state.
- `STOP` and re-identify apply `fly_node::plan_stop` in order: cancel span,
  cancel homing, stop playback, stop sine, stop axes. Re-identify does not
  disable the drivers.
- `derive_node_state` runs at the end of the same iteration and is the
  state that is sent. A home, a fault, or a hold stored earlier in the
  iteration survives only when derive agrees.
- With no board id the three heartbeats are reset and nothing is sent.

`fly_node` stays the pure planners. `fly_loop` is the composition. Do not
grow a second copy of either in `main.cpp`.

### 5.9 Bring-up tests (before the full build)

1. **PIO coexistence:** can2040 + FastAccelStepper on one board, 4 axes,
   1 Mbit/s traffic, 30 kstep/s. Check for PIO claim failures, CAN errors and
   step jitter on a logic analyser.
2. **`FasTimed` timing:** 2 ms chunks, 4 axes, sweep 0.1–1.2 m/s; verify tick
   sums, direction pauses, underrun/error status.
3. **CAN load:** 30-node traffic generator (or 30 boards) at 1 Mbit/s; measure
   error frames and worst-case latency at 40 % and 60 % load.
4. **Sync:** two boards, scheduled LED/step event, scope skew; target ≪ 1 ms.
5. **Termination:** the bus ends are the Waveshare CAN jumper at 120 Ω and the
   last Fly-Micro4 with J3 inserted; every other Fly board leaves J3 open (no
   120 Ω). R39/R58 stay fitted — no desoldering. Measure the differential
   waveform and the common-mode shift.
6. **Homing repeatability:** 20 cycles per axis, StallGuard threshold sweep.
7. **Thermal/current:** 120 motors holding, 30 A at 24 V; measure board and
   enclosure temperatures.

### 5.10 PlatformIO project layout

```
rp2040/                          # firmware-only
├── platformio.ini
└── src/hw_untested/             # hardware binding and thin wiring
    ├── main.cpp                 # gathers facts, applies fly_loop effects
    ├── fly_bsp_hw.cpp           # fills fly_bsp for this board
    ├── bsp_rp2040.cpp           # GPIO, systick, IRQ
    ├── homing.cpp               # applies homing_core through the BSP
    ├── stepper_axes.cpp         # FastAccelStepper
    ├── can_node.cpp             # can2040
    ├── bench_console.cpp        # USB. Silent until armed (§5.6.1)
    └── *_bsp.cpp                # one hardware fill per lib module

lib/                             # every decision, host-tested
├── motion_core/                 # frames, steps, ids
├── homing_core/                 # phase, ring, calibration (§5.7)
├── fly_node/                    # plans, heartbeat, node-state ladder
├── fly_loop/                    # loop composition (§5.8.2). Added by the audit.
├── fly_precaution/                  # guard_on_diag, bootloader_step
├── tmc_wire/  tmc_uart_bits/  tmc_regs/  tmc_init/  tmc2209/
├── diag_latch/  span_measure/  sine/  playback/  bench_core/
└── fly_bsp/                     # the ops struct. Header only.

tests/                           # host harness, motion_core_tests
```

There is no `rp2040/src/app_tested/`. No `.cpp` under `rp2040/src/` sits
outside `hw_untested/`. Policy includes one header and nothing from the Pico
SDK, Arduino, FastAccelStepper, or `hardware/gpio.h`. A branch that decides
motion, current, a register value, or a phase does not live in
`hw_untested/`. A file whose coverage excuse is “Arduino” or “too hard to
test” is moved, not waived.

`rp2040/platformio.ini` finds `lib/` through `lib_extra_dirs = ../lib`. The
host harness is CMake, one executable `motion_core_tests`, in `tests/`. The
required source list and the coverage report are `doc/host_test_coverage.md`;
coverage is informational and does not close a gate. Do not fold
`span_measure` into `homing_core`,
do not add `lib/motion_plan`, and do not convert the sine `float` math to
integer.

`platformio.ini` outline:

```ini
[env:fly_micro4]
platform = raspberrypi
board = pico                  ; confirm flash size/variant for the Fly-Micro4
framework = arduino
board_build.core = earlephilhower
build_flags =
    -DPICO_RP2040
    -DCFG_TUSB_MCU=OPT_MCU_RP2040
lib_deps =
    ; the repository's ../FastAccelStepper already contains FasTimed;
    ; vendor that commit (or a pinned fork), do not track master
    https://github.com/.../FastAccelStepper.git#<commit-with-FasTimed>
    https://github.com/KevinOConnor/can2040.git#<commit>
    ; the TMC2209 wire is lib/tmc_wire on lib/bsp (§5.6.2);
    ; no TMC library is linked
```

**Pin map.** Board pin assignment, DIAG routing and the official Klipper
reference are in `boards/Fly-Micro4/Fly_Micro4_pinmap.md` and
`boards/Fly-Micro4/Fly_Micro4_klipper_reference.cfg`. Record the verified pins in
`board_pins.h`.

---

## 6. PC simulation and designer tool

### 6.1 Goals and use cases

1. **Author** artistic patterns: timelines, keyframes, procedural fields,
   layers, blends, transitions. The authoring surface is an animation-data
   file, not a chat box.
2. **Preview live.** The running 3-D view reloads that file when it changes,
   without restarting the camera or the playhead.
3. **Validate** every reload against the installation: travel, speed,
   acceleration, jerk, step rate, CAN load, buffer depth, quantization.
4. **Export** only a take whose report is clean, as a pattern file for the
   installation, or stream it to a bench over USB-CAN.
5. **Verify** that the preview and the hardware replay the same motion, using
   the same core and golden traces.


Non-goals: lateral/pendulum dynamics, physical ball dynamics for the final
piece, audio analysis, or a general 3-D animation package. The simulation
models vertical position only, consistent with the mechanical assumption that
lateral swing is suppressed.

### 6.2 Architecture options

| Option | Pros | Cons | Verdict |
|--------|------|------|---------|
| **Shared C++ core + WASM + Three.js web app** | One motion implementation; OS-agnostic in a browser; excellent 3-D and UI; easy distribution; deterministic | WASM build step; browser USB access needs a local bridge | ✅ **Recommended** |
| Python + Qt/ModernGL + pybind11 core | Fast prototyping; scientific stack; same core | Packaging macOS/Windows is painful; UI/3-D less polished | ✅ Fallback if the designer prefers Python |
| Native C++/Qt + OpenGL | Same core; native performance | Build/distribution and UI effort; slower iteration | ⚠️ Only if a native look is required |
| Godot/Unity | Great 3-D/UI | Heavy, licensing, duplicates the motion core | ❌ Not for the reference tool |
| Pure Python, independent math | Easiest first demo | Duplicates the core; drift between preview and firmware | ❌ Only as a test oracle |

**Recommendation:** make the portable core the single source of truth and build
the designer tool as a web app. If a native executable is wanted, wrap the same
web UI in Tauri; do not rewrite the motion core.

### 6.3 Shared core

```
motion_core/
  include/motion/
    units.h          # µm, µs, Q16.16 helpers
    sample.h         # Sample { t_us, pos_um }
    trajectory.h     # per-axis ring of absolute samples
    playback.h       # Horner evaluation of p0, v0, a0, j
    step_planner.h   # µm -> step deltas, fractional accumulator
    protocol.h       # CAN frame pack/unpack
    limits.h         # travel, velocity, accel, step rate
  src/...
  tests/             # native unit/property tests
```

Expose a small C ABI for WASM:

```c
int  mc_trajectory_push(int axis, int type, int64_t t_start_us,
                        int64_t tseg_us, const mc_segment_t* seg);
int  mc_eval(int axis, int64_t t_us);            /* µm, -1 while idle */
int  mc_step_chunk(int16_t out_steps[4], uint16_t* ticks,
                   int64_t t_us, int32_t chunk_us);
int  mc_pack_frame(int type, const mc_segment_t* seg, uint8_t out[8]);
int  mc_unpack_frame(const uint8_t in[8], int len, int expect_type,
                     mc_segment_t* seg);
```

The firmware links the same sources. The simulation calls `mc_eval` for
rendering and `mc_pack_frame` to show/emit the exact wire bytes. Host tests run
the same functions. This is the contract that makes “simulated and real motion
match” (`FR-SIM-001`) testable rather than aspirational.

Host tests are C++17, built with CMake as the executable `motion_core_tests`,
and they use one `ASSERT` macro. The WASM build is Emscripten (`emcc -std=c++17`).
The clock double, the debounce interval, and the test order are in
`motion_streaming_tdd.md` §0.1.

### 6.4 Pattern model

Keep the authoring model separate from the wire format:

- **Layers** with a generator and parameters. Version 1 implements:
  - `keyframes`: time, position offset; linear interpolation, no easing.
  - `sine` / `travelling_wave`: amplitude, period, wavelength, direction
    (travelling_wave only), phase, axis (`col` or `row`).
  - `interference`: sum of two waves with separate periods, wavelengths,
    phases and axes.
  - `spiral`, `ripple`, `cascade`, `random_walk`; `random_walk` is seeded and
    `spiral`/`ripple` use the group centre.
  - `expression`: deferred; not part of version 1.
- **Groups**: all, rows, columns, rings, checkerboard, masks; the same layer
  can be limited to one group. Group fields are in §6.9.
- **Blend/transition**: crossfade over ~1 s (`FR-PAT-008`); never a position
  jump.
The tool bakes layers to per-axis absolute samples at the chosen cadence
(the configured `1/Δt` rate). The bake is deterministic: same inputs → same
bytes. The limits below are the installation's, read from the same `limits.h`
the firmware uses. A pattern that only looks right in an unconstrained
preview is not a pattern this tool accepts for export.

| Limit | Value the tool enforces | Source |
|-------|-------------------------|--------|
| Travel | 0–2000 mm. No coordinate outside the 16-bit wire range | `FR-MOT-005`, §4.2 |
| Nominal fast tier | peak ≈ 0.44–0.59 m/s, acceleration ≈ 1.0–1.5 m/s² | `ASM-015` |
| Optional short effects | peak ≈ 0.8–1.3 m/s, acceleration ≈ 2–4 m/s² | `ASM-015` |
| Ordinary choreography | ≤ 0.3 m/s; the fast tiers are the ceiling, not the default | `ASM-015` |
| Thread tension | commanded downward acceleration stays below `g` | `FR-MOT-012` |
| Continuity | no position jump; a blend takes ~1 s | `FR-PAT-008`, `FR-MOT-006` |
| Wire sample | 16-bit full-range position, 0.04 mm/s speed; message period `N·Δt` | §4.2 |
| Bus | sustained load inside §4.6, below 60 % at 1 Mbit/s, 11-bit frames | §4.6 |
| Steps | 25.46 steps/mm; a 2 ms chunk stays within 128 steps | §5, Appendix A |
| Grid | 100–120 balls, 10×10 or 10×12, four axes per Fly-Micro4 | §2.1 |
| Time | one timeline; nodes stay within 1 ms | `FR-SYNC-001` |
| Degrees of freedom | vertical position only | §2.3 |

The preview may show a violating take, with the offending ball and time
marked. Export and live CAN playback stay disabled until the report is clean.
The tool does not silently clamp a ball into range: clamping would hide the
designer's request and can move a sphere the pattern did not name.

### 6.5 3-D view and UX

- 10 × 10 / 10 × 12 grid at the real pitch, 3 m ceiling, 3 m floor, chrome
  spheres (environment map), soft shadows.
- Instanced rendering: 120 spheres is trivial for WebGL2/WebGPU at 60 fps.
- Timeline with play/pause, scrub, speed, loop, markers; per-ball selection and
  inspector; velocity/acceleration colour maps; trails optional.
- Camera presets (front, side, top, audience eye) and free orbit.
- Overlay diagnostics: min/max position, peak speed, peak step rate, CAN load,
  buffer depth, interpolation error.
- Fidelity toggles:
  - **Ideal:** continuous curve.
  - **Wire:** quantize to the selected format before display.
  - **Steps:** quantize to microsteps and show the step grid.
  This makes the 16-bit quantization visible before the hardware exists.

### 6.6 Export and live streaming

**Installation export** (`.hbp`, one HBP2 file). The sim watches
`.anim.json`, not this file (§6.9). A clean report is what produces it:

```
HBP2 header        # version, grid, cadence, window, codec, calibration, sha256
block table        # block offsets, sizes and CRC32
frames             # precomputed 8-byte cubic frames, window-major
```

The body is already the wire stream: `p0:u16, v0:s16, a0:s16, j:s16`, one frame
per motor per `N·Δt`. There is no raw 32-bit trajectory in the playback file.
`duration_ms` is the authored take; `playback_ms` is a whole number of windows
and may be up to one window longer. A short final window is padded to the full
`N·Δt` and finishes at rest, so the master can stop without a jump.
The block table makes the file streamable on the panel and allows a bad block
to stop the show rather than corrupt it. The `codec` field is `none` today;
a block codec can be added without changing the frame layout.

Include the exact sample format, cadence, axis order and calibration so the
file is self-describing. The embedded master reads HBP2 blocks from SD into a
PSRAM chunk cache ahead of the window; it never relies on continuous SD
streaming during playback and never fits or bakes motion. The cache sizing is
in `memory_map.md`.

**Live streaming:** a local bridge process (Python or Node) owns the USB-CAN
adapter; the web app talks to it over WebSocket. Do not try to drive a USB-CAN
adapter directly from browser JavaScript.

- Cross-platform adapter: CANable 2.0 in **slcan** mode (serial) or a PEAK
  PCAN-USB with its driver; `python-can` supports both.
- Linux production: SocketCAN (`can0`) with a Raspberry Pi or PC master.
- The bridge also implements the master scheduler: `1/Δt` sample ticks, sync
  frames, buffering, status logging, and a precaution stop.
- For the installation, prefer an **embedded master** (RP2040/ESP32/Raspberry
  Pi) that plays the `.hbp` file without a PC. The PC is for authoring and
  bench work; a desktop OS is not a real-time controller.

### 6.7 Verification

| Level | What | Pass criterion |
|-------|------|----------------|
| Unit | Interpolator, monotone limits, step accumulator, frame pack/unpack | Host tests, property tests |
| Golden trace | Pattern → samples → chunks; compare host vs firmware dump | Bit-identical chunk stream |
| Single node HIL | 4 motors, `N·Δt` messages with configurable `Δt`, scope on STEP/DIR | Step times within one 62.5 ns tick of the core prediction; no underrun |
| Sync | 2+ nodes, scheduled event, scope | Skew ≪ 1 ms (target < 100 µs) |
| Bus | 30 nodes / traffic generator at 40–60 % | No error frames; bounded latency; buffer never empty |
| Visual | Slow-motion camera vs simulation | No visible step, jerk or seam |
| Fault injection | Kill a frame, a node, the master, the bus | Controlled stop/hold; no jump; protected |

The golden trace is the key artifact: it turns “the sim looks right” into a
reproducible comparison. The host-only sequence for that trace is
`motion_streaming_tdd.md`. Scope, homing repeatability, and bus electrical
checks stay on a bench.

### 6.8 Project layout

```
simulation/
├── package.json
├── vite.config.ts
├── index.html
├── src/
│   ├── main.ts
│   ├── viewer/               # Three.js scene, instancing, materials
│   ├── timeline/             # authoring UI
│   ├── patterns/             # watch .anim.json, bake, write .report.json
│   ├── diagnostics/          # CAN load, step rate, limits from limits.h
│   ├── wasm/                 # core bindings
│   └── bridge/               # WebSocket client for CAN playback
├── wasm/
│   └── build.sh              # emcc -I../../lib/motion_core
└── patterns/                 # .anim.json sources, generators, reports, .hbp exports
```

The core stays in `lib/motion_core` (repository root) so PlatformIO builds it
directly via `lib_extra_dirs = ../lib` and the simulation includes it by path.
If the project later prefers a root `core/`, move it once and update both build
files; do not fork the code.

### 6.9 Live animation file

The simulation is a live view of an animation-data file. Saving the file
updates the running preview.

| File | Role |
|------|------|
| `patterns/<name>.anim.json` | Authoring source. Schema version 1, below. This is the file the sim watches |
| `patterns/<name>.report.json` | Written on every bake: violations with ball, time, limit, measured value, allowed value. Empty `violations` means the take may be exported |
| `patterns/<name>.hbp` | One HBP2 playback file with precomputed wire frames. Written only from a clean report |
| `patterns/<name>.py` | Optional generator. A person or an agent runs it; it writes the `.anim.json`. The checker and the sim read only the JSON |

Version 1 is a JSON object. Every number is an integer. A missing required
field, or a numeric field that is not an integer, fails the parse.

| Field | Required | Values |
|-------|----------|--------|
| `version` | yes | `1` |
| `grid` | yes | `[cols, rows]`: `[10, 10]` or `[10, 12]` |
| `dt_ms` | yes | `10`, `11`, or `15` |
| `n` | yes | `3` or `4` |
| `duration_ms` | yes | length of the take, in milliseconds |
| `tier` | yes | `ordinary`, `nominal`, or `optional` |
| `base_um` | no | rest position of every ball, default `1000000` (1.000 m). For a 1000 mm machine span author the pattern around 500 mm (`500000`) and check the sampled range against `[margin, margin + span]` |
| `layers` | yes | array of layer objects |

All layer offsets are added to `base_um`, so layers sum. Every field is an
integer. An unknown `op` or a non-integer number fails the parse.

#### Layer fields

These fields are accepted on any layer. A field that does not apply to the
selected `op` is ignored.

| Field | Required | Used by | Default | Meaning |
|-------|----------|---------|---------|---------|
| `op` | yes | all | — | `keyframes`, `sine`, `travelling_wave`, `interference`, `spiral`, `ripple`, `cascade`, `random_walk` |
| `amplitude_um` | no | sine, travelling_wave, interference (wave 1), spiral, ripple, cascade, random_walk | `0` | signed peak offset in µm |
| `period_ms` | no | sine, travelling_wave, interference (per wave), spiral, ripple, cascade, random_walk | `0` | wave period or random-walk waypoint interval; `≤ 0` disables time variation (random_walk returns 0) |
| `wavelength_cols` | no | sine, travelling_wave, interference (per wave), spiral, ripple | `0` | spatial wavelength in columns; `≤ 0` makes all balls move together |
| `phase_deg` | no | sine, travelling_wave, interference, spiral, ripple | `0` | phase offset in degrees, reduced modulo 360 |
| `phase_deg` | no | cascade | `0` | **delay in ms per diagonal step**; `≤ 0` means 1 ms |
| `axis` | no | sine, travelling_wave, interference (wave 1) | `"col"` | `"col"` uses the column index, `"row"` uses the row index |
| `direction` | no | travelling_wave | `1` | negative reverses the spatial direction; ignored by sine |
| `seed` | no | random_walk | `0` | 32-bit PRNG seed |
| `amplitude2_um` | no | interference | `0` | peak offset of the second wave |
| `period2_ms` | no | interference | `0` | period of the second wave |
| `wavelength2_cols` | no | interference | `0` | spatial wavelength of the second wave |
| `phase2_deg` | no | interference | `0` | phase of the second wave |
| `axis2` | no | interference | `"col"` | axis of the second wave |
| `keys` | no | keyframes | `[]` | array of `{ "t_ms": int, "pos_um": int }`, sorted by `t_ms`, linearly interpolated and clamped at the ends |
| `group` | no | all | all balls | restrict the layer, see below |

#### Group fields

`group` limits a layer to a subset of balls and also supplies the centre for
`spiral`, `ripple` and `ring`. If `group` is omitted, every ball is included.

| Field | Required | Default | Meaning |
|-------|----------|---------|---------|
| `kind` | no | `"all"` | `all`, `row`, `column`, `ring`, `checkerboard`, `mask` |
| `index` | row/column only | `0` | row or column number |
| `center` | spiral/ripple/ring | `[0, 0]` | `[col, row]` wave or ring centre |
| `radius` | ring only | `0` | Chebyshev distance from `center` |
| `parity` | checkerboard only | `0` | `0` = even `(col + row)`, `1` = odd |
| `balls` | mask only | `[]` | explicit ball indices, `row × cols + col` |

`spiral` and `ripple` use `group.center` even when `kind` is `all`. The
default centre is the top-left corner, so set `center` explicitly.

#### Op formulas

`A` is `amplitude_um`, `T` is `period_ms`, `λ` is `wavelength_cols`, `φ` is
`phase_deg`, and `i` is the column or row selected by `axis`.

| `op` | Offset at time `t` |
|------|--------------------|
| `sine` | `A · sin(2π(t/T + i/λ) + φ)` |
| `travelling_wave` | `A · sin(2π(t/T + direction·i/λ) + φ)` |
| `interference` | wave 1 with `(A, T, λ, φ, axis)` plus wave 2 with `(A2, T2, λ2, φ2, axis2)` |
| `spiral` | `A · sin(2π(t/T + r/λ) + φ)`, where `r = floor(√((col−cx)² + (row−cy)²))` |
| `ripple` | same radial formula as `spiral` in version 1 |
| `cascade` | `A · sin(2π·(t − (col+row)·delay)/T)`, `delay = phase_deg > 0 ? phase_deg : 1` ms |
| `random_walk` | seeded per-ball waypoints every `T`, smoothstep between them, scaled by `A` |
| `keyframes` | linear interpolation of `keys`; clamped before the first and after the last key |

`spiral` and `ripple` are aliases today; a later version may add an angular
term to `spiral`. The radial distance is Euclidean and truncated to an integer
before the spatial phase is computed. `cascade` reuses `phase_deg` as a delay,
not as a phase; `wavelength_cols` is not used by cascade.

The checked-in parity file is `patterns/golden_sine.anim.json`:

```json
{
  "version": 1,
  "grid": [10, 12],
  "dt_ms": 10,
  "n": 3,
  "duration_ms": 1000,
  "tier": "ordinary",
  "layers": [
    {
      "op": "sine",
      "amplitude_um": 50000,
      "period_ms": 5000,
      "wavelength_cols": 10,
      "axis": "col"
    }
  ]
}
```

A layer from each op family (each object goes in the top-level `layers`
array):

```json
[
  { "op": "travelling_wave", "amplitude_um": 80000, "period_ms": 6000,
    "wavelength_cols": 10, "axis": "col", "direction": -1, "phase_deg": 0 },
  { "op": "interference", "amplitude_um": 70000, "period_ms": 7000,
    "wavelength_cols": 10, "phase_deg": 0, "axis": "col",
    "amplitude2_um": 50000, "period2_ms": 11000, "wavelength2_cols": 6,
    "phase2_deg": 120, "axis2": "col" },
  { "op": "spiral", "amplitude_um": 60000, "period_ms": 8000,
    "wavelength_cols": 4, "phase_deg": 0,
    "group": { "center": [4, 5] } },
  { "op": "ripple", "amplitude_um": 50000, "period_ms": 5000,
    "wavelength_cols": 3, "phase_deg": 0,
    "group": { "center": [4, 5] } },
  { "op": "cascade", "amplitude_um": 70000, "period_ms": 4000,
    "phase_deg": 120 },
  { "op": "random_walk", "amplitude_um": 40000, "period_ms": 3000,
    "seed": 1234 },
  { "op": "keyframes", "keys": [
      { "t_ms": 0, "pos_um": 0 },
      { "t_ms": 1000, "pos_um": 50000 },
      { "t_ms": 4000, "pos_um": -50000 }
    ] }
]
```

Peak speed for the sine parity file is `0.05 m × 2π / 5 s ≈ 0.063 m/s`,
inside the ordinary tier. Other cadences are this file with `dt_ms` in
{10, 11, 15} and `n` in {3, 4}. A violation case raises `amplitude_um` until
the selected tier is exceeded. The host test may run
`tests/fixtures/write_sine.py` to produce a version-1 file. Passing that `.py`
path to the checker is a parse error.

- Watch the `.anim.json` (mtime, then a content hash). Debounce bursts by
  50 ms, rebake on a worker, and swap the trajectory in place.
- Keep the camera, the selection and the playhead. The new samples apply from the current time forward; the view does not jump back to t = 0 on every save.
- A file that does not parse keeps the last good take on screen and shows the parse error. The previous report stays, with the parse error appended, so a watcher can see that the reload failed.
- The **Wire** and **Steps** fidelity toggles in §6.5 apply to the reloaded take, so quantization and the step grid stay visible while the file is being edited.
- `Δt` and `N` are fields of the file. Changing them rebakes the whole take; they are not animated parameters inside a playing pattern (§4.2).

### 6.10 Who edits the file

A designer can edit the JSON by hand. The usual programmatic path is a Python
script that writes the JSON: waves, interference, a seeded cascade, a
spreadsheet of keyframes. The same script is what an agent edits.

An agentic coder (OpenCode CLI, or any agent that can read and write files in
this repository) is the LLM interface. It is not built into the viewer.

- The agent reads `.anim.json` and `.report.json`, changes the JSON or the
  Python generator, and runs the generator if there is one.
- The running simulation picks up the new JSON and rewrites the report.
- The agent stops when `violations` is empty, or when the designer accepts the
  picture. It does not declare success from the script's own printout.
- The agent does not emit CAN frames, step pulses, node IDs or firmware. The
  shared core is the only packer. Playback to hardware still goes through the
  bridge in §6.6, and only after a clean report.
- No model API key lives in the browser. The agent brings whatever model it is
  configured with. The installation does not depend on a provider.

This splits the work the way the hardware already does. The file is the
pattern. The core checks it against the bus and the mechanics. The viewer
shows the result while it is running. The agent is another editor of the file.

---

## 7. Interfaces and contracts

| Contract | Definition |
|----------|------------|
| Time | `int64` µs. Master, local, and eval time are §4.9. Sync carries `t_us_low`, `dt_us`, `n`, and `seq` (§4.5) |
| Position | int32 µm in the core; wire format is 16-bit full-range (0–2000 mm; 65535 = 2000 mm; LSB 0.0305 mm) |
| Axis order | Drive0–Drive3 are local axes 0–3. The motor field is assigned in `Fly_Micro4_addressing.md` §2 (field 63 is skipped). Grid position 0–119 is a host map from `(uuid, axis)` and is unknown to the board |
| Sample | Absolute position at a timeline tick; no deltas in the baseline |
| Playback | One cubic per message: `p0, v0, a0, j`. Integer Horner, §4.7 |
| Step chunk | 2 ms, `|steps| ≤ 128`, `ticks ∈ [3200, 65535]` at 16 MHz |
| Fault | Hold/decelerate, report, never jump; E-stop is hardware |
| Identity/addressing | `Fly_Micro4_addressing.md` |
| Pattern file | Version-1 `.anim.json` is the watched source (§6.9). `.hbp` is the baked export. `.report.json` is the limit report |

Any change to the wire format, interpolation or step limits must update the
shared core, the host tests and this table together.

---

## 8. Risks and mitigations

| Risk | Impact | Mitigation |
|------|--------|------------|
| Classic CAN bandwidth | 10 ms message rate impossible; `N·Δt` fits | Choose `N` (3/4) and `Δt` (10/11/15) by load test; per-node A if needed |
| 30.5 µm quantization at very slow speed | Audible/visible ripple | Speed field + limited cubic; measure at the slowest intended speed |
| PIO block conflict | CAN or steppers fail to initialize | Init can2040 first; hard 4-axis limit; assert at boot |
| `FasTimed` experimental | API/behavior change | Pin/vendor; wrap behind a small interface; fallback custom chunker |
| Direction reversals | DIR pause, lost steps, noise | Monotone cubic, deadband/hysteresis, rare reversals, account for pause |
| CAN termination | Over-termination, reflections, errors | Two 120 Ω ends only (baseline table): Waveshare jumper and last Fly-Micro4 with J3; all other boards open (no 120 Ω). Scope test |
| 2-pin CAN without GND | Common-mode shift | Common 24 V/ground star; keep motor return separate; measure |
| Node reset | Four balls drop/descend | Accept per FR-MOT-011; watchdog cause log; re-home |
| can2040 no bus-off | Silent bus fault | Error counters/timeouts, heartbeat, hold/stop |
| PC not real-time | Starved buffer during show | Embedded master for the installation; PC only for authoring/HIL |
| Simulation drift | Preview ≠ hardware | Shared integer core, golden traces, HIL |
| Homing repeatability | Position offset per ball | StallGuard calibration; physical endstop fallback |
| Pin map/revision mismatch | Damage or wrong motion | Verify schematic/silkscreen; `board_pins.h`; meter check |

---

## 9. Roadmap

| Phase | Deliverable | Exit criterion |
|-------|-------------|----------------|
| W0 | Bench one Fly-Micro4 + 4 motors + USB-CAN | can2040 + FAS coexist; 4 axes step correctly; termination understood |
| W1 | Protocol + shared core + host tests | `motion_streaming_tdd.md` host gate: golden traces pass; worst-case chunk/tick asserts |
| W2 | One node HIL | `N·Δt` messages, 4 axes, sync < 1 ms, homing, fault injection |
| W3 | 8 nodes / 32 axes | 40–60 % bus, PSU/thermal/termination validated |
| W4 | 30 nodes / 120 axes | Full pattern, visual/noise test, 60 s homing |
| W5 | Designer tool | Live reload of `.anim.json`; export blocked while `.report.json` lists violations; sim/hardware match |
| W6 | Installation | Embedded master, logging, scheduled operation, maintenance |

**Immediate next steps**

1. Confirm the Fly-Micro4 revision: CAN pins, step/dir/en pins, flash size,
   termination resistors, DIAG routing.
2. Order one USB-CAN adapter (slcan preferred for cross-platform) and a logic
   analyser.
3. Keep the cubic coefficient frame in §4.2. Choose the segment length
   `N·Δt` (Δt of 10, 11, or 15 ms) by a bench quantization and jitter test
   on one ball at the slowest intended speed.
4. Stand up the shared core and the host tests in `motion_streaming_tdd.md`
   before writing firmware. That list is the work that needs no board.
5. Prototype the web viewer with a synthetic 120-ball sine field; add the WASM
   core once the API is stable.

---

## 10. Appendix A — formulas and numbers

```
Steps/mm (40 mm drum on the stepper shaft, ratio 1, 200 steps/rev).
Microstepping is TBD; this block is the 1/16 worked case:
  3200 / (π × 40 mm) = 25.4648 steps/mm
  step = 39.27 µm

Step rate:
  f = v × 25.4648 steps/mm
  0.6 m/s → 15.28 kstep/s
  1.2 m/s → 30.56 kstep/s

FasTimed chunk steps:
  steps = f × chunk_s
  1.2 m/s, 2 ms → 61.1   (OK)
  1.2 m/s, 4 ms → 122.2  (OK)
  1.2 m/s, 5 ms → 152.8  (over 128)

CAN frame (standard, 8 B):
  ~111 bits + stuffing ≈ 130 bits → 130 µs @ 1 Mbit/s
  ceiling ≈ 7.7 kframes/s, ~61 kB/s payload

Bus load:
  frames/s = 120 / (N·Δt)
  load = frames/s × 130 bits / 1e6
  N=3, Δt=10 ms → 4,000 → 52 %
  N=3, Δt=11 ms → 3,636 → 47 %
  N=3, Δt=15 ms → 2,667 → 35 %
  N=4, Δt=10 ms → 3,000 → 39 %
  N=4, Δt=11 ms → 2,727 → 35 %
  N=4, Δt=15 ms → 2,000 → 26 %
  10 ms message rate → 12,000 → 156 %  (not feasible)
  30 nodes × 1 frame / 10 ms = 3,000 → 39 %  (per-node alternative)

16-bit full-range position:
  z = code / 65535 × 2000 mm     code 0 = 0 mm, code 65535 = 2000 mm
  LSB = 2000 mm / 65535 = 0.0305 mm = 0.001526 % FS
  code = round(z / 2000 mm × 65535)

Drift (35 ppm):
  20 ms → 0.7 µs
  100 ms → 3.5 µs
```

## 11. Appendix B — references

- `../FastAccelStepper/`: `FasTimed.h`, `FasNAxis.h`, `src/pd_pico/`,
  `examples/NaxesTimed/`, `extras/doc/FasTimed.md`.
- can2040: Kevin O'Connor, RP2040/RP2350 software CAN 2.0B, up to 1 Mbit/s,
  one PIO block per interface.
- `controller_analysis.md`: platform survey, CAN termination/grounding, PIO
  limits, custom carrier.
- `mechanical_analysis.md`: speed envelope, drum/step rate, resolution.
- `system_requirements.md`: `FR-MOT-*`, `FR-SYNC-001`, `FR-ARCH-001`,
  `FR-SIM-001`.
- Mellow Fly-Micro4 schematic: `boards/Fly-Micro4/Fly-Micro4-schematic.pdf`;
  confirm the exact revision before assigning pins.
- Official Mellow Fly-Micro4 pin map and Klipper reference:
  `boards/Fly-Micro4/Fly_Micro4_pinmap.md`,
  `boards/Fly-Micro4/Fly_Micro4_klipper_reference.cfg`.
- Node identity and CAN-ID allocation: `Fly_Micro4_addressing.md`.
- Host TDD plan (no hardware): `motion_streaming_tdd.md`.
