# 38 — Magic constants in the Fly code; move arbitrary values to panel config

Status: open. Reported 28 Dec: "there are magic constants like
MC_HOME_MIN_TURNS. This is no good. Search the fly code base for any
magic/arbitrary constant and remove them or replace by config value from
panel."

## Inventory

The Fly firmware is the code under `lib/` (`fly_node`, `motion_core`,
`fly_loop`) plus the wiring in `rp2040/src/hw_untested/`.  Two kinds of
constants live there:

**A. Protocol/fixed constants — NOT candidates for panel config.**  These
are frame-format facts (CAN-id bits, frame types, field widths) that both
sides must agree on; moving them to config would let one side disagree with
the other.  Keep as `MC_*` / `MC_BOARD_*` / `MC_TYPE_*` / `MC_CMD_*` /
`MC_STATUS_*` defines:

- `MC_ID_MAX`, `MC_MOTION_BIT`, `MC_WINDOW_MAX`, `MC_BOARD_COUNT`,
  `MC_BOARD_ALL`, `MC_AXES_PER_NODE`, `MC_MOTOR_FIELD_SKIP`,
  `MC_MOTOR_FIELD_MAX` (`motion_core.h`)
- `MC_TYPE_*`, `MC_STATUS_*`, `MC_CMD_*`, `MC_HOME_MODE_*`,
  `MC_HOME_FLAG_*`, `MC_PARAM_*`, `MC_POS_UNASSIGNED` (`motion_core.h`)

**B. Machine/installation/arbitrary values — the actual targets.**  These
are derived from this particular installation (stroke, drum, speed) or are
pure engineering guesses, and are either wrong when the installation
differs or are simply magic:

- `MC_HOME_MIN_TURNS 35u` (`motion_core.h:313`, used in
  `fly_node.cpp:226/244` as a floor on the home search cap, also in
  `commission.cpp:1359`).  Derivation is stated in the header comment:
  worst case 2 × 2 m stroke / (40 mm × pi) = 31.8 turns, rounded up.
  Depends on stroke length and drum circumference — installation facts.
- `MC_STEPS_PER_MM_Q16 1668861` (`motion_core.h:777`) — the default
  steps/mm from a guessed drum circumference.  Installation fact (already
  pushed by the panel via the DRUM param; the compile-time default is the
  fallback when no DRUM frame arrived).
- `MC_STEPS_PER_MM_Q16_MIN 100000`, `MC_STEPS_PER_MM_Q16_MAX 20000000`
  (`motion_core.h:784/785`) — sanity bounds on the steps/mm input.
- `kJogSafetyMarginMm 5` (`fly_node.h:65`) — how far a homed jog stops
  short of an endstop.  Installation/precaution fact.
- `kDefaultJogMm 10`, `kDefaultSpeedMmS 20` (`fly_node.h:67/68`) — bench
  command defaults; arbitrary.
- `kJogAccelStepsS2 2000` (`fly_node.h:69`) — jog accel.  Arbitrary.
- `kMoveToDurationMs 2000` (`fly_node.h:70`) — full-stroke MOVE_TO
  duration.  Installation fact.
- `kTmcBootRetries 3`, `kTmcBootRetryMs 50`, `kTmcIdleRetryMs 1000`,
  `kCanBootWaitMs 2000` (`fly_node.h:115-121`) — bring-up retry policy.
- `kTelemetryPeriodMs 1000`, `kBoardPhaseMs 33`, `kHealthPhaseMs 500`,
  `kPositionPhaseMs 250` (`fly_node.h:184-187`) — telemetry scheduling.
- `MC_TICKS_PER_S 16000000`, `MC_MIN_CMD_TICKS 3200`,
  `MC_MAX_STEPS_PER_CHUNK 128` (`motion_core.h:14-16`) — tick-rate and
  chunk-size limits.  `MC_TICKS_PER_S` is tied to the RP2040 clock (fixed
  by hardware); the other two are profile-generation policy and belong to
  the panel's stream configuration.

`rp2040/src/hw_untested/bench_console.cpp:38` (`kBenchAccel 2000`) and
the `gap_recorder.h` constants are bench-only and follow the same rule
(derive/forward from config, not bake in).

## Work

1. Decide the contract with the panel for each item in B: which values
   become a commission/param frame the panel sends to the node (the node
   keeps the value as a fallback default until a frame arrives), which
   become an explicit panel-side commissioning field, and which stay as a
   compile-time default (the protocol ones in A).  Do not invent a config
   channel that the node ignores — every forwarded value must be applied
   and used on the node, or the panel must own the rule outright and the
   node constant must be deleted.
2. Node (`lib/fly_node`, `lib/motion_core`): replace the magic constants
   with an explicit "installation config" input the panel supplies.  The
   node-side default must be either derived from the frame (span, drum,
   steps/mm) or clearly flagged as a fallback, never a silent magic
   number.
3. Panel (`esp32gui` commission/param send path, UI): add the config
   fields where the node no longer guesses, keep defaults documented in
   the UI.
4. Tests: every value that moves to config needs a host test asserting
   the frame is applied (`commission.cpp` path) and that the node refuses
   or falls back explicitly when it is missing.

## Acceptance

- No arbitrary numeric constant left in the fly code without a comment
  stating where it comes from and why it is a constant; installation-
  derived values are no longer hardcoded in `lib/`.
- A change to stroke length, drum circumference, jog margin or telemetry
  period is made in the panel, not by editing `lib/`.
- `./tests/run.sh` passes; the node still refuses motion on unknown
  geometry (todo/36 / FR-MOT-017/FR-MOT-018).

## References

- `doc/system_requirements.md` FR-MOT-017/FR-MOT-018.
- `todo/36-geometry-push-on-reboot.md`, `todo/37-span-search-unreliable.md`.