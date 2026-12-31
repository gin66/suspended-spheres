# System Requirements — Suspended Spheres

> Formal system-level requirements specification for the 100–120-ball kinetic sculpture.

---

## 1. System Scope

A real-time kinetic art installation comprising 100–120 individually-controlled hollow chrome-finished plastic spheres (Ø 60–80 mm, ≤ 50 g) suspended in a grid. Each sphere is driven independently by a motor via thread wound on a motor-driven spool. The system produces synchronized wave patterns, interference effects, and choreographed visual displays.

The system comprises two parts: (a) a PC-side pattern development and 3D simulation environment, and (b) the physical motor installation. These may be delivered as separate tools; patterns are authored on the PC and uploaded to the installation.

This document states **behaviour and constraints**. Specific design choices — controller part numbers, microstep ratio, sync interval, oscillator grade, endstop sensor, enclosure material, bus variant — are made in the analysis documents and are not requirements here.

**Top-level safety requirement:** the installation shall be inherently safe — no ball motion, drop, or component failure shall be able to injure a person. Safety shall be achieved by the physical design (containment, masses, speeds, guards), not by relying on a safety-rated stop system.

### 1.1 Notation

| Symbol | Meaning |
|--------|---------|
| `m` | ball mass ≤ 50 g (CON-002) |
| `g` | gravitational acceleration = 9.81 m/s² |
| `s` | height above the lower extreme of travel |
| `v` | vertical speed |
| `a` | vertical acceleration |
| `F` | thread / drive force |
| `T` | drum torque |
| `r` | drum radius |

---

## 2. Stakeholders

| Stakeholder | Interest |
|-------------|----------|
| **Artist/Designer** | Visual quality, pattern diversity, aesthetic appeal |
| **Systems Engineer** | Reliability, maintainability, safety |
| **Mechanical Engineer** | Structural integrity, vibration, wear |
| **Electrical Engineer** | Power distribution, signal integrity, EMI |
| **Software Consultant** | Review of LLM-generated firmware; real-time control, pattern generation, communication protocol |
| **Facility Manager** | Safety, maintenance, power consumption |
| **Viewers/Visitors** | Visual experience, interactivity |

---

## 3. Functional Requirements

### 3.1 Motion Control

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-MOT-001 | The system shall independently control the vertical position of all balls (100–120) simultaneously. | MUST |
| FR-MOT-002 | Position quantization at the drum shall be ≤ 50 µm linear (ASM-014), so individual steps are not perceptible at any commanded speed. | SHOULD |
| FR-MOT-003 | The system shall produce continuous vertical motion over the full travel at commanded speeds up to the nominal fast envelope and, where provided, the optional short-effect envelope (ASM-015), with smooth acceleration. No free-fall mode is required. | MUST |
| FR-MOT-005 | Each ball shall operate within a usable vertical travel of ~2000 mm (2 m). | MUST |
| FR-MOT-006 | The system shall support S-curve (jerk-limited) motion profiles. | SHOULD |
| FR-MOT-008 | The system shall hold each ball at rest against gravity without slipping, with a holding-force capability of at least 2× the ball weight (F ≥ 2mg ≈ 1.0 N). Drum torque is a design outcome (T = F × r). | MUST |
| FR-MOT-009 | The system shall provide exactly one position-reference endstop. Its location (upper or lower) and detection method are design choices; it shall be detected on every homing attempt and shall not false-trigger during commanded motion. | MUST |
| FR-MOT-010 | The system shall perform an automatic homing sequence on power-up: move to the reference endstop, record the home position, return to a precaution offset. If the stop is not detected within the travel cap, the system shall stop and report a fault. With no stored turn count that cap is a doubled end-to-end run long enough for a one-way stroke of the 3 m ceiling (NFR-PHYS-002). The offset shall keep all balls clear of the stop and of the lower extreme of travel. | MUST |
| FR-MOT-019 | Homing should complete within 60 s. That time is a target. A search that is still inside its travel cap is not a fault for taking longer. | SHOULD |
| FR-MOT-011 | The red stop button shall remove power from the drives. After power removal the balls shall either be held by the drives' de-energised detent torque or descend to the lower limit of travel; no powered action is required. This is an operational stop, not a safety-rated function. | MUST |
| FR-MOT-012 | During ordinary motion the thread shall remain in tension and shall not go slack, including through control transients. Across the operating envelope the commanded downward acceleration stays below g (ASM-015). | MUST |
| FR-MOT-015 | A digital/PC stop command shall halt all motion at the next control opportunity, decelerating within the configured limits, and shall retain each ball's position so that no re-homing is required. | MUST |
| FR-MOT-017 | Homing uses no range and no valid stroke. A single home sets the zero point; with a stored range, that zero is the valid stroke. A double home measures the range, and that range is the valid stroke. Animation, sine and any command that moves more than one motor stay inside the stroke, and they are refused when any motor they would move has no range. The one exception is a manual command to a single motor (jog or move-to): with no range it runs as requested and a person supervises it; with a range it stays inside that motor's stroke. When every motor in a show has a range, the animation is playable: a take that fits the stroke plays as authored, and a take larger than the stroke is scaled down to the stroke. A motor whose range was measured by a double home accepts any streamed animation request, including an arbitrary one, and the commanded motion stays inside that range and inside the configured maximum speed and maximum acceleration (ASM-015). While an animation plays, each motor reduces its position and speed difference from the animation with a time constant of about 4 s. That time is not a deadline: if the animation ends or changes sooner, the new difference is reduced the same way. The 2000 mm authoring scale is never a stroke. | MUST |
| FR-MOT-018 | The node shall be stateless: it carries no persistent memory. The show controller is the only persistent store and shall keep every node updated — position map, geometry and span facts — on node (re)boot/reconnect and before playback, so a node that rebooted never runs on defaults while a stored truth exists. | MUST |
| FR-MOT-016 | A driver fault held for 1 s (DIAG asserted while not homing) shall decelerate every axis to a confirmed standstill, then disable the motor drivers to remove the heat, reject all further motion and animation until power is cycled, and report the fault to the show controller. Drivers shall not be disabled while an axis is still moving. This is an operational stop, not a safety-rated function. | MUST |
| FR-MOT-020 | The direction polarity that defines UP motion shall be configurable per local motor axis (0–3) in persistent panel configuration and pushed to the node. Toggling it shall reverse that axis's DIR-pin polarity without changing the stored zero, stroke, position map, or the other axes. | MUST |

<!-- Comment — panel/fly streaming contract (operator raw input, 2026-12-31):
     The panel reads continuously the playlist a1, a2, a3 and, for each frame,
     takes it from a1 or a2 or a3 depending on the play position; the frame is
     thrown at the fly, and the fly makes the best out of it. The frame may be
     random noise or contain out-of-bounds errors. It is the fly's task to:
       1. try to animate it, and
       2. for sure not bump into the endstop, not overrun the bottom, not
          accelerate too fast, and not go too fast.
     This is a behaviour statement, not a requirement: the formal behaviours
     live in the rows above — FR-MOT-017 (the stroke, the speed/acceleration
     limits and the ~4 s tracking loop) and FR-MOT-018 (the stateless node
     fed by the panel). -->

### 3.2 Pattern Generation

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-PAT-001 | The system shall reproduce arbitrary user-defined position-vs-time waveforms for all balls, within the speed envelope (CON-003) and the drive's acceleration capability, synchronised across the grid (FR-SYNC-001). Waveform types (sine, standing, spiral, cascade, keyframe choreography, etc.) are not separately specified. | MUST |
| FR-PAT-005 | The system shall support real-time control of motion from a PC (waveforms/parameters streamed in real time). Audio-reactive behaviour, if required, is implemented on the PC side. | SHOULD |
| FR-PAT-008 | Pattern transitions shall be smooth (no discontinuous position jumps), blended over ~1 s (ASM-012). | MUST |
| FR-PAT-009 | The system shall allow runtime pattern switching without stopping motion. | SHOULD |

### 3.3 Synchronization

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-SYNC-001 | All balls (100–120) shall be synchronized to the global timeline such that, at any instant, every ball's executed position corresponds to the same global time within 1 ms. | MUST |
| FR-SYNC-002 | The system shall support buffered motion commands executed on the synced timeline. | MUST |
| FR-SYNC-004 | Inter-controller communication latency shall be ≤ 5 ms (worst case) at the system's chosen node count. | MUST |
| FR-SYNC-005 | The system shall compensate clock drift between controllers so that FR-SYNC-001 holds, without causing a visible position discontinuity. | MUST |

### 3.4 Communication

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-COMM-004 | The system shall define message types for: move commands, status reports, homing, stop, pattern commands, global sync, error/diagnostic reports, and alive/heartbeat. | MUST |
| FR-COMM-005 | The control architecture shall be modular: the number of controller nodes, the balls per node, and the bus segmentation are design choices determined by the implementation. | MUST |
| FR-COMM-006 | The system shall provide a host interface for pattern upload and monitoring. The transport is a design choice. | SHOULD |
| FR-COMM-007 | Each controller shall have a unique, persistent identity that maps it to its grid position and to the balls it controls. The mapping shall survive power cycles and form part of the persistent configuration (IR-SOFT-003). | MUST |

### 3.5 Local Trajectories

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-ARCH-001 | Each ball's trajectory shall be executed locally at a rate sufficient to meet FR-SYNC-001 and FR-MOT-002, independent of the master's command rate. | MUST |
| FR-ARCH-002 | The master-to-controller command load shall be independent of the local control/step rate: increasing microstepping or the local update rate shall not increase network traffic. | MUST |

### 3.6 Monitoring & Diagnostics

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-MON-001 | The system shall report per-ball position, velocity, and error status on request or on failure (e.g. carried in the alive/heartbeat message), not continuously. | MUST |
| FR-MON-003 | The system shall log error events (overcurrent, stall, communication loss) with timestamps on the global timeline. | MUST |
| FR-MON-004 | The system shall provide a monitoring interface for the operator. | SHOULD |
| FR-MON-005 | The system shall indicate controller health locally with a visible OK/fault indication. | MUST |
| FR-MON-006 | The system shall provide a global visual status indicator, visible to the operator, showing at least: operable/ready, error/fault, and preparation (homing/start-up) mode. | MUST |
| FR-MON-007 | Each controller board shall have a locally actuable reset button that restarts that board without removing it from the installation and without affecting other controllers. | MUST |
| FR-MON-008 | Each controller shall detect a missing or defective DIAG (StallGuard/endstop) connection. A DIAG line held asserted while the driver status registers report no fault shall be reported as a DIAG jumper/wiring suspect on serial, in the health frame and on the operator interface, without latching a driver fault or stopping motion. A genuine fault (over-temperature, power-stage short, or unreadable status) shall still trip per FR-MOT-016. The suspect shall clear when the line returns inactive. | MUST |

### 3.7 User Interface

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-UI-001 | The system shall provide a PC-based pattern development environment: authoring, preview through the simulation, and upload to the installation. | MUST |
| FR-UI-002 | The system shall allow runtime adjustment of pattern parameters (speed, amplitude, frequency). | SHOULD |
| FR-UI-003 | The system shall provide a prominent hardware power-off stop button. | MUST |
| FR-UI-004 | The system shall support scheduled operation (start/stop times, pattern rotation). | OPTIONAL |

### 3.8 Simulation

| ID | Requirement | Priority |
|----|-------------|----------|
| FR-SIM-001 | The system shall provide a PC-based 3D simulation of the installation, in addition to the physical piece, that reproduces the ball motion from the same pattern/motion data for preview and development without the hardware. Simulated and real motion shall match within the visual limits. | SHOULD |

---

## 4. Non-Functional Requirements

### 4.1 Reliability

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-REL-001 | Mean time between failures (MTBF): ≥ 1000 hours. | SHOULD |
| NFR-REL-002 | The remaining balls shall continue operating if a controller fails (degraded mode). | SHOULD |
| NFR-REL-003 | Single controller failure shall not affect operation of other controllers. | MUST |
| NFR-REL-004 | Thread failure (breakage) on one ball shall not cause cascading failures. Continuous detection is not required; a break can be inferred during homing when the step count exceeds the travel of the thread now installed before the reference is found (see FR-MOT-010). A search that stops on a turn count stored for a thread that has since been exchanged is the thread-exchange case (NFR-MAINT-002), not this inference. | MUST |
| NFR-REL-005 | Power loss recovery: the system shall re-home all balls on power restoration (per FR-MOT-010). | MUST |
| NFR-REL-006 | On loss of the master or network, each controller shall bring its axes to rest within the configured deceleration limits (or hold if already at rest) and retain its position reference; recovery shall not require re-homing unless the controller was reset. | MUST |

### 4.2 Safety

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-SAFE-009 | The installation shall be inherently safe: no ball motion, drop, or component failure shall be able to injure a person. This is the top-level safety requirement and takes precedence over the operational stop functions. | MUST |
| NFR-SAFE-001 | The system shall contain any detached ball and its hardware within the piece, by secondary cables, an enclosure, or another means. The requirement is containment, not a particular device. | MUST |
| NFR-SAFE-004 | Per-motor overcurrent protection shall be provided. | MUST |
| NFR-SAFE-005 | The system shall include warning signage, and access interlocks that stop motion when an enclosure is opened. | MUST |

| NFR-SAFE-007 | All exposed metal parts shall be bonded to protective earth (grounded). | MUST |
| NFR-SAFE-010 | The system shall be designed against fire: the supply shall have overcurrent and short-circuit protection, and enclosure, cable, and decorative materials shall be fire-retardant where practical. Unattended operation shall only be permitted with these protections in place. | MUST |

### 4.3 Environmental

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-ENV-001 | Operating temperature: 10 °C – 40 °C. | SHOULD |
| NFR-ENV-002 | Operating humidity: 20 % – 80 % RH (non-condensing). | SHOULD |
| NFR-ENV-004 | Noise level: ≤ 45 dB(A) at 1 m. | SHOULD |

### 4.4 Maintainability

**Use case — thread exchange.** The thread on one motor is replaced. The stored turn count, and the stroke derived from it, were measured on the thread that came off. A longer replacement sits past that count, so a home or a double home still capped by it reaches the cap before the endstop and the new length is never stored. A shorter replacement leaves a stroke longer than the new thread, so show motion would be commanded through the new turnaround. The operator clears that motor's stored turn count. Until a double home measures the replacement, that motor has no range.

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-MAINT-001 | Individual ball/station replacement shall be possible without removing other balls. | SHOULD |
| NFR-MAINT-002 | Thread exchange. Replacing the thread on one motor retires that motor's stored turn count and the stroke derived from it. The operator shall be able to clear that motor's stored turn count. After the clear, and until a new double home measures the replacement, that motor has no range (FR-MOT-017). A search that reaches its turn-count cap before the endstop shall stop, and the operator interface shall report that the endstop was not reached because of the turn-count limit. | MUST |
| NFR-MAINT-003 | Diagnostic mode shall allow individual ball testing. | SHOULD |
| NFR-MAINT-004 | Software update shall be possible in the installed position, without removing boards. A USB (or equivalent bootloader) path shall be available for bring-up. Updates shall have integrity verification and rollback on failure. | MUST |
| NFR-MAINT-005 | The spare-parts list shall be documented and commercially available. | MUST |
| NFR-MAINT-006 | A failed controller/station module shall be exchangeable within 10 minutes. | MUST |

### 4.5 Physical

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-PHYS-001 | Ball count: 100–120 (120 baseline; 100 acceptable). Arrangement and pitch are proposals pending designer confirmation — see NFR-PHYS-008 and ASM-009. | MUST |
| NFR-PHYS-002 | The installation shall fit under a 3 m ceiling with ~2 m vertical travel (FR-MOT-005). | MUST |
| NFR-PHYS-003 | Sphere: hollow chrome-finished plastic ornament, Ø 60–80 mm, mass ≤ 50 g. | MUST |
| NFR-PHYS-004 | Total weight of all balls: ≤ 120 × 50 g = 6 kg. | MUST |
| NFR-PHYS-007 | Position-scale variation over travel shall not exceed 50 µm per grid pitch (ASM-014), so height does not visibly distort the pattern. Single-layer winding or calibrated compensation are both acceptable means. | MUST |
| NFR-PHYS-008 | Installation footprint ~3 × 3 m (3 × 3.5 m possible). Proposed pitch ~300 mm horizontal (10 columns) and ~250–300 mm vertical (10–12 rows). Engineering proposal pending designer approval (ASM-009). | SHOULD |

### 4.6 Cost

| ID | Requirement | Priority |
|----|-------------|----------|
| NFR-COST-001 | Total parts/BOM cost for the installation and its PC tooling shall be ≤ 4,000 €, excluding labour and installation. | MUST |

---

## 5. Interface Requirements

### 5.1 Mechanical Interfaces

| ID | Requirement | Priority |
|----|-------------|----------|
| IR-MECH-002 | Suspension thread: breaking strength ≥ 10× the maximum operating force (≥ 5 N), and elongation ≤ 100 µm at the maximum static load (≈ 0.5 N) over the suspension length. Material and diameter are design choices. | MUST |

### 5.2 Electrical Interfaces

| ID | Requirement | Priority |
|----|-------------|----------|
| IR-ELEC-001 | Motor supply voltage: 24 V DC nominal (preliminary, depends on motor selection; see ASM-007). | SHOULD |
| IR-ELEC-002 | Average system power consumption shall fit the available supply (design budget ≤ 1200 W; preliminary, depends on motor selection). | SHOULD |
| IR-ELEC-004 | The grounding and bonding scheme shall prevent ground loops and common-mode noise between motor power returns, controller logic ground, and any signal or clock reference. Motor power and signal grounds shall be separated as the drive requires. | MUST |

### 5.3 Software Interfaces

| ID | Requirement | Priority |
|----|-------------|----------|
| IR-SOFT-003 | Configuration: persistent storage of grid layout and calibration data. | MUST |
| IR-SOFT-004 | Logging: event log accessible to the operator. | SHOULD |

---

## 6. Constraints

| ID | Constraint | Priority |
|----|-----------|----------|
| CON-001 | 100–120 balls and ~2 m usable vertical travel; installation footprint ~3 × 3 m (3 × 3.5 m possible) under a 3 m ceiling. Grid arrangement and pitch are proposals (ASM-009). | MUST |
| CON-002 | Ball mass: ≤ 50 g each — fixed. | MUST |
| CON-003 | Motion is primarily slow and smooth. The nominal fast setting completes the ~2 m stroke in 4–5 s; short optional effects may complete it in 2–3 s; most choreography is much slower. Speeds and accelerations are bounded by ASM-015. Free-fall is not required. | MUST |
| CON-006 | Exactly one position-reference endstop; its location (upper or lower) and implementation are design choices. The stop is the position reference. | MUST |
| CON-008 | The control architecture shall be modular; controller grouping, node count, and bus segmentation are design choices. | MUST |
| CON-009 | Indoor installation — no weatherproofing required. | MUST |
| CON-010 | Visual quality: motion must appear smooth to the human eye (no visible stepping). | MUST |

---

## 7. Assumptions

| ID | Assumption |
|----|-----------|
| ASM-001 | Balls are suspended from a rigid overhead frame. |
| ASM-003 | Air resistance is negligible across the envelope for a 60–80 mm hollow sphere: at 0.3 m/s the drag force is ≲ 0.15 mN; at the 1.2 m/s optional ceiling it is ≲ 2.1 mN (well under 0.5 % of ball weight). |
| ASM-004 | Thermal effects on thread strength are within material limits at operating temperatures. |
| ASM-005 | The installation environment is stable (no significant vibration or air currents). |
| ASM-006 | Viewers are at 0.5–3 m distance from the sculpture. |
| ASM-007 | Power is available: 24 V DC, ~1200 W continuous (preliminary, depends on motor selection). |
| ASM-009 | Grid form and pitch are not yet fixed by the designer; a 10 × 10 (100) or 10 × 12 (120) layout within ~3 × 3–3.5 m at ~250–300 mm pitch is an engineering proposal pending designer approval. |
| ASM-011 | S-curve (jerk-limited) profiles at the slow operating speeds are assumed to appear smooth; to be verified by a visual test. |
| ASM-012 | A smooth transition from the old to the new pattern over ~1 s is assumed to look good and be acceptable for live changes; to be verified visually. |
| ASM-013 | A replacement module is available in stock, so module exchange time (≤ 10 min) is the binding recovery metric. |
| ASM-014 | Ball vertical displacements up to 50 µm are visually acceptable (imperceptible at the viewing distances of ASM-006); to be verified by a visual test. |
| ASM-015 | Speed envelope: the **nominal fast setting** completes the ~2 m stroke in 4–5 s (peak ≈ 0.44–0.59 m/s at ≈ 1.0–1.5 m/s²). **Optional short effects** complete it in 2–3 s (peak ≈ 0.8–1.3 m/s at ≈ 2–4 m/s²); the 2 s end is a stretch, not required for acceptance. Most choreography is much slower (≤ 0.3 m/s). Every tier must still meet the 50 µm resolution of ASM-014. The optional tier is welcome only if it does not materially increase cost. |
| ASM-016 | The supporting structure (substantial steel beams) is designed and verified by the designer; the control system imposes static and slow-motion loads, with a worst case of ≈ 0.7 N per ball (≈ 83 N total) at the optional 4 m/s² tier. |

---

## 8. Verification & Test

| ID | Test | Verifies |
|----|------|----------|
| T-SMOOTH-001 | Run the fastest acceleration/deceleration transitions and observe visually that no jerk or stepping is perceived. | FR-MOT-002, FR-MOT-006, ASM-011 |
| T-VISUAL-001 | Move a ball in 50 µm increments and observe from the closest viewing distance (0.5 m) whether the displacement is perceptible. | ASM-014, FR-MOT-002 |
| T-THERMAL-001 | Host tests drive the held-DIAG state machine through classification, deceleration, driver disable and command lockout. The DIAG level cannot be produced on the bench, so this host evidence is the verification. | FR-MOT-016 |
| T-DIAG-001 | Hold a DIAG line high while the driver registers are clean; assert the node reports a DIAG jumper/wiring suspect on serial, health frame and panel without a fault latch, clears when the line goes low, and still trips on OT/short/unreadable status. | FR-MON-008 |
| T-MOTOR-DIR-001 | Toggle one axis's DIR-pin polarity, persist and reload the configuration, assert the DIRPOL frame reaches the node and that axis reverses while the other axes, zero, stroke and position map stay unchanged. | FR-MOT-020 |
| T-MAINT-001 | Clear one motor's stored turn count and assert that motor has no range. Feed a double-home result that stopped on the turn-count cap and assert the operator interface reports that the endstop was not reached because of the turn-count limit. | NFR-MAINT-002, FR-MOT-017 |
| T-MOTION-001 | Host repro of the stroke rule (todo/40, todo/41), in three separate states. A case starts in unhomed, range defined, or animating; it does not have to cross all three. Unhomed replays StallGuard and the endstop from a recorded trace or from synthetic data, and homing still runs. Range defined checks the single-motor bound and the panel refuse. Animating streams arbitrary requests to a double-homed motor and asserts every commanded sample stays inside the measured range, the maximum speed, and the maximum acceleration. The animating case also injects TMC UART error states, including overtemperature, because a bench run does not overheat. Animation, sine and a multi-motor command issue no steps when any motor they would move has no range. A single-motor manual command with no range runs as requested. A take that fits plays in authored millimetres; a larger take is scaled into the stroke. The repro must fail on the code that plays the 2000 mm scale as the stroke (todo/18 incident #2). The repro lives in three files: `tests/test_fly_stroke.cpp` (FS: node-level planner refusals and bounds), `tests/test_panel_stroke.cpp` (PS: the panel load path sends the take extent instead of refusing), `tests/test_e2e_stroke.cpp` (ES: end-to-end over a virtual CAN bus, including TMC overtemperature injection). `tests/test_show_endstop.cpp` (SE1) records that incident against the earlier clamp; it is not this oracle. | FR-MOT-017 |

---

## 9. Glossary

| Term | Definition |
|------|-----------|
| **Jerk** | Rate of change of acceleration; limited for visually smooth motion |
| **Quantization** | Smallest commanded position increment at the drum |
| **S-curve** | Jerk-limited motion profile with smooth acceleration transitions |
| **Precaution** | Installation-protection mechanism (motion bounds, stops, DIAG gates, supply and thermal policy); "safety" is reserved for personal safety |

---

*Document version: 6.0 — `FR-MON-008` adds DIAG jumper/wiring suspect
detection without a fault latch; `FR-MOT-020` specifies the per-axis DIR
polarity switch. Terminology: installation-protection rules use
"precaution"; "safety" is reserved for personal-safety requirements
(§1, §4.2). Version 5.9 had made `FR-MOT-019` a 60 s homing target and
removed the clock from `FR-MOT-010`.*
