# 45 — Derive max speed, max acceleration and max stroke from the DRUM parameter

Status: open. Overlaps the open work on moving arbitrary constants from the
Fly code to panel config, and touches the stroke rule and the take
scale-down; it replaces neither.

## Rule (operator instruction, 29 Dec 2026)

> When the drum parameter is sent from panel to the fly node, then this
> shall be used to derive max acceleration (steps/s²) and max speed (steps/s)
> and max stroke (2 m / perimeter × steps/rotation).

The drum value is the single input from which the node derives its motion
limits for that axis:

1. **max acceleration** — steps/s²
2. **max speed** — steps/s
3. **max stroke** — `2 m / perimeter × steps/rotation`

No separate speed, acceleration or stroke figure is configured, guessed or
hardcoded on the node while a drum value is known. The drum parameter is the
installation fact; everything else follows from it.

## Current state

- The panel packs one `MC_PARAM_DRUM` (type 6, param 2) frame: four 12-bit
  circumferences in 0.1 mm, `mc_pack_param_drum`
  (`lib/motion_core/include/motion_core.h:356-363`,
  `lib/motion_core/src/motion_core.cpp:583`). Panel side:
  `send_drum()` (`esp32gui/src/commission.cpp:269-292`), config store
  `drum_circumference_0p1mm` plus a per-position override
  (`esp32gui/src/config_store.cpp:167`, config v3 in
  `esp32gui/include/config_store.h`). Valid range 200…4000 (0.1 mm),
  `pc_drum_circumference_valid` (`lib/panel_core/src/panel_core.cpp:72`);
  0 means "firmware default".
- The node applies it in exactly one place: `apply_drum()`
  (`rp2040/src/hw_untested/can_node.cpp:245`) sets steps/mm through
  `can_core::drum_steps_per_mm_q16` →
  `mc_steps_per_mm_q16_from_circumference_0p1mm`
  (`lib/motion_core/src/motion_core.cpp:1700`). Steps per rotation is baked
  there as 3200 = 200 × 1/16; the frame carries no microstep count.
- The motion limits that should be derived are still compile-time, in the
  linear domain, and are not per-axis:
  `MC_TRANSITION_V_MAX_UM_S` 300 mm/s and `MC_TRANSITION_A_MAX_UM_S2`
  1.5 m/s² (`motion_core.h:711`), `MC_STOP_DECEL_UM_S2` 1.5 m/s²
  (`motion_core.h:842`), `MC_ACCEL_FLOOR_UM` −9.81 m/s²
  (`motion_core.cpp:1096`), `MC_HOME_MIN_TURNS` 35
  (`motion_core.h:313`, derivation stated as 2 × 2 m / (40 mm × π)), and the
  bench defaults `kDefaultSpeedMmS` 20, `kJogAccelStepsS2` 2000,
  `kMoveToDurationMs` 2000 (`fly_node.h:71-73`). On the panel side a second,
  unrelated speed source already exists: `cfg->test_speed_mm_s`
  (`esp32gui/src/main.cpp:167`), used by the bench motion command.
- Fault reporting already has the bits a clamp needs: `MC_STATUS_FAULT`,
  `MC_STATUS_FAULT_ACCEL`, `MC_STATUS_FAULT_OUT_OF_RANGE`
  (`motion_core.h:233-236`) and the frame-level `MC_FAULT_RANGE`,
  `MC_FAULT_ACCEL` (`motion_core.h:663-666`). A derived limit that binds
  reports through these, not through a new code.
- Max stroke today is a *measured* fact, not a derived one: a double home
  stores `L_i`, `L_min` comes from geometry
  (`doc/motion_streaming_whitepaper.md` §geometry). The drum can
  bound it; it cannot measure it.

## Open questions to settle before coding

- **The /2.** The rule as stated is `2 m / perimeter × steps/rotation`.
  `doc/mechanical_analysis.md` §4 says the drive is doubled:
  `L = N × C / 2`, load travel per turn `C`, and the endstop-to-endstop run
  measures twice the thread length in revolutions. Confirm against
  `doc/mechanical_analysis.md` §4 and the geometry section of the
  whitepaper whether the stroke cap is `2000 mm × steps_per_mm` (thread
  paid out) or half that (load travel), and record the derivation in
  `doc/mechanical_analysis.md`. Getting this wrong by 2× on a stroke cap is
  an error of the class that drove the 2000 mm-as-stroke incident.
- **Microsteps.** Steps/rotation is 3200 only at 1/16. Either the DRUM frame
  carries the microstep count, or the node uses the microstep count the
  driver was actually configured with (`tmc2209::microsteps`) and the
  derivation is done in step space there. Decide and state it; do not bake
  1/16 into the derivation.
- **Where the linear limits come from.** Max speed and max acceleration in
  steps/s² are `linear limit × steps_per_mm`. The linear envelope itself is
  ASM-015 (nominal 0.44–0.59 m/s at 1.0–1.5 m/s², short effects 0.8–1.3 m/s
  at 2–4 m/s², tier `TIER_ORDINARY`/short in `lib/pattern_core`). The tier
  stays the panel's choice; the drum supplies the conversion to steps. State
  which tier the derived cap enforces.
- **Fallback.** A circumference of 0 means "not set". The node keeps its
  present behaviour in that case and says so, rather than inventing a limit
  A fallback is allowed; a silent magic number is not.

## Work

1. Settle the four questions above and write the derivation, with numbers,
   into `doc/mechanical_analysis.md` (§4 speed and step rate, §8 drum) and
   the geometry section of `doc/motion_streaming_whitepaper.md`. SI units,
   0.1 mm is the wire scale; the internal domain follows the core's move off
   µm, which mm precision serves for the visual effect. The document and
   the code comments cite requirements and section numbers only, never this
   task or any other task item.
2. `lib/motion_core`: a pure derivation from (circumference 0.1 mm, steps per
   rotation) to the three limits — max speed steps/s, max acceleration
   steps/s², max stroke steps — where steps per rotation is
   `200 × microsteps`, the microstep count being per-axis driver state and
   not a constant. Integer, int32 where it fits, no new compile-time speed
   or acceleration constant. The conversion uses the same
   `steps_per_mm_q16` the movement planners already use, so one drum change
   moves steps/mm and the three limits together.
3. Node: apply the derived limits per axis in the same place `apply_drum()`
   applies steps/mm, so a new DRUM frame cannot leave the old limits behind.
   Enforce them on the paths that already exist: transition duration
   (`mc_transition_duration`), the lost-master stop decel
   (`mc_stop_decel_steps_s2`), jog and move-to (`lib/fly_node`), and the
   homing search cap (replaces `MC_HOME_MIN_TURNS`).
4. A command that asks for more than a derived limit is clamped to it and
   reported through the existing fault bits. It is not executed as asked and
   it does not over-travel.
5. The drum-derived stroke **bounds** the stroke, it does not define it. A
   measured range from a double home still wins and still is the valid
   stroke (`FR-MOT-017`); with no measured range the drum-derived figure is
   the authoring cap, never a claim that the motor is homed. No node moves
   because a drum value arrived.
6. Panel: keep the one drum field. Add max speed and max acceleration as
   commission/config values with documented defaults, stored beside
   `drum_circumference_0p1mm` in the config record, and send them with (or
   beside) the DRUM frame — the drum supplies the mm↔step conversion, these
   two supply the linear envelope. Remove any panel-side setting that
   duplicates a derived value (`cfg->test_speed_mm_s` included, or make it
   one of the two), and show the derived limits in the commissioning readout
   so the operator can check them.
7. Derive and store in mm, not µm. Millimetre precision serves the visual
   effect during movement; keep the Q16.16 steps/mm internally because the
   step conversion needs the fraction, but the limits themselves are
   millimetre quantities.
8. Tests first, against production code — no double that reimplements the
   conversion. A host repro that fails on today's tree: with a DRUM frame at
   a known circumference, the derived steps/mm, max speed, max acceleration
   and max stroke are the ones the derivation in `doc/mechanical_analysis.md`
   gives, and a command that asks for more than them is clamped and reported
   rather than run. Include the 2× case (a 40 mm and an 80 mm circumference
   must differ by exactly 2×), the circumference = 0 fallback, the
   microstep-count decision, and a test that the replaced compile-time
   defaults are gone. Keep the existing stroke-rule oracles (SE1, E-SGN, FS,
   PS, ES) green.

## Acceptance

- No compile-time maximum speed, maximum acceleration or stroke constant
  remains in `lib/` or `rp2040/src` while a drum value is known; the ones
  that survive carry a comment saying why they are constants, and a value
  with no drum frame behind it falls back explicitly rather than silently.
- Changing the drum circumference on the panel changes the node's derived
  steps/mm, max speed, max acceleration and max stroke, with no firmware
  edit; the change is visible in the commissioning readout and asserted in a
  host test.
- A streamed command that asks for more than the derived speed or stroke is
  clamped to the derived limit and reported through the existing fault bits,
  never over-travels.
- `./tests/run.sh` is green, including the new repro failing on the tree
  before step 2, and the host harness asserts the production conversion
  rather than a test double.
- `pio run` (rp2040) and `pio run -d esp32gui -e esp32usb` compile.
- A double-homed motor with a measured range shorter than the derived cap
  still stops at its measured range, and one longer than it is still held at
  the cap.
- `doc/mechanical_analysis.md` carries the derivation, and the /2 question
  is answered in writing.

## References

- `doc/mechanical_analysis.md` §4 motor speed and step rate, §8 drum and
  winding.
- `doc/system_requirements.md` ASM-015, FR-MOT-002, FR-MOT-003, FR-MOT-012,
  FR-MOT-017, FR-MOT-018, CON-003.
- `doc/motion_streaming_whitepaper.md` geometry, `MC_PARAM_DRUM`.
- `esp32gui/src/commission.cpp:269-292` (`send_drum`),
  `esp32gui/include/config_store.h` (config record).
- `lib/motion_core/include/motion_core.h:356-363, 700-713, 804-845` (drum →
  steps/mm, the streamed profile caps, the fault bits).
- `lib/fly_node/include/fly_node.h:65-73` (jog and move-to limits to
  replace).
- Related open work, cited by subject rather than by number: moving
  arbitrary constants from the Fly code to panel config; the stroke rule and
  the take scale-down (`FR-MOT-017`); the int32 and millimetre domain of the
  shared core.
