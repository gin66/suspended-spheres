# 46 — Uniform stepper direction: DIR-pin polarity instead of a per-motor `up_sign` flag

Status: resolved — uniform direction landed via the per-axis DIR-pin
polarity change; no `up_sign`/`axis_up_sign` occurrences remain in
production code (lib/, rp2040/, esp32gui/, tests/). Operator confirms fixed.

## Rule (operator, 29 Dec 2026)

- The stepper direction up/down is for **all steppers identical**. No
  per-motor sign exists anywhere in the software.
- A stepper that needs the opposite direction gets its **DIR pin inverted**
  in FastAccelStepper (`setDirectionPin(dirPin, dirHighCountsUp = false)`,
  already supported — `FastAccelStepper.h:147`, applied to the queue at
  `FastAccelStepper.cpp:318`).
- The normal/inverted DIR-pin setting **per motor is stored and configured
  by the panel**, like every other per-axis wiring fact.

## Current state (29 Dec audit)

Occurrence count of `up_sign` / `axis_up_sign` (includes docs and task
files): lib/ 98 in 17 files, tests/ 74 in 18, esp32gui/ 54 in 46, rp2040/
31 in 30, doc/ 27 in 22, tools/ 16 in 3, done/+todo/ 12 in 5 — ~312
occurrences. Production code+tests baseline: ~369 kLOC (`lib`, `tests`,
`rp2040`, `esp32gui`).

How the sign is wired in today:

- Hard-coded wiring assumption in the shared core:
  `lib/homing/include/homing.h:71` —
  `kAxisUpSign[4] = {-1, +1, +1, -1}`.
- Panel: `axis_up_sign[PC_MAX_AXES]` (0 = default, 1 = +, 2 = −) in
  `esp32gui/include/config_store.h:50`, validated by
  `pc_config_v2_axis_direction` (`lib/panel_core`), snapshot in
  `esp32gui/ui/ui_model.h:263`, set by the MOTOR screen DIR+/DIR− buttons
  (action codes 5/6, `esp32gui/src/main.cpp:211`).
- Wire: the HOME frame carries `direction` (0/1/2,
  `lib/motion_core/include/motion_core.h:303`); the node applies it to
  `plan.up_sign` (`lib/fly_node/src/fly_node.cpp:288`) and to
  `homing::set_axis_up_sign` for the selected axes
  (`lib/fly_loop/src/fly_iterate.cpp:344`).
- The sign then multiplies every step quantity: the homing search/backoff/
  crawl/retract plans (`lib/homing_core/src/homing_core.cpp:450-1013`),
  `homing.cpp` detect travel (693, 715), span measure
  (`lib/span_measure/src/span_measure.cpp:98-287`), the sine's `down_sign`
  (`lib/sine/src/sine.cpp:151`), the motion-core position payout
  (`motion_core.h:512-642`), bench_core and the bench console `cosine`
  command (`rp2040/src/hw_untested/bench_console.cpp:92,522`).
- The stepper BSP sets the DIR pin with the default polarity for every axis
  (`rp2040/src/hw_untested/stepper_axes.cpp:80`).

## Work

1. **Panel config.** Replace `axis_up_sign` (0/1/2) with a per-axis DIR-pin
   polarity (0 = normal, 1 = inverted). Migrate stored config v2 values —
   old `1`/`2` map onto the polarity bit under the new uniform convention;
   the mapping is recorded in `doc/`. The config CRC/version handling must
   not silently accept an unmigrated value. DIR+/DIR− keep their buttons and
   their meaning for the operator ("this motor's up is inverted"), but they
   now store polarity, not a software sign.
2. **Node side.** Apply the polarity at axis setup via
   `setDirectionPin(pins.dir, dirHighCountsUp)`; drop the polarity state
   from `fly_node` sign fields. Polarity joins the facts the panel pushes on
   node boot/reconnect and before play (geometry, posmap, span — FR-MOT-018
   path), so an axis is never homed with unknown polarity. A polarity change
   while an axis is homing or moving is refused; applied otherwise, and the
   axis keeps its stored range.
3. **Remove the sign from every motion path.** `homing::Config.up_sign`,
   `up_sign_override`, `axis_up_sign[]`, `kAxisUpSign`; the sign
   multiplications in `homing_core` (all step plans become plain positive
   magnitudes in the uniform direction); `span_measure::start_home` sign;
   `sine::start` sign parameter; the `up_sign` parameters of the
   motion-core payout/position APIs; the HOME frame `direction` field;
   bench_core and bench console. The position convention (top = 0, positive
   downward) stays — it is uniform now, not per-motor.
4. **Tests.** Rebuild the sign-based tests around the uniform direction.
   The todo/18 oracles SE1 (`tests/test_show_endstop.cpp:211`) and E-SGN
   (`tests/test_motion_edges.cpp:299`) assert behaviour, not mechanism —
   they stay green unchanged. New host tests: polarity config reaches the
   stepper boundary inverted-only-for-inverted; homing refused before the
   panel pushed polarity; stored-config migration accepts/migrates old
   values and rejects garbage. The virtual-CAN e2e (todo/40-41 harness,
   30-board fleet) runs with at least one axis configured inverted.
5. **Docs.** `doc/system_requirements.md`: the direction/polarity
   requirement todo/27 asked for is stated here — per-axis DIR-pin polarity
   stored by the panel, all steppers driven identically. Keep the ID and
   text in sync per the no-requirement-IDs-outside-docs rule. Update the
   motion-streaming whitepaper (HOME frame, param push), the controller
   analysis and the panel UI docs where the sign appears. Docs reference
   requirements and sections, never task files.

## Acceptance

- `up_sign` / `axis_up_sign` no longer occur in production code
  (`lib/`, `rp2040/`, `esp32gui/`, `tests/`); the docs carry at most one
  historical note of the old name.
- No motion, homing, span or sine API takes a direction sign; the only
  direction fact is the per-axis DIR-pin polarity in the panel config.
- Bench: DIR+/DIR− on the panel invert that axis's DIR pin; the inverted
  axis homes and moves exactly opposite the others while all software paths
  treat it identically; stored config survives reboot; polarity reaches the
  node on reconnect before any homing.
- `./tests/run.sh` green, `esp32gui/host` screen harness layout audit
  clean, `pio run` (rp2040) and `pio run -d esp32gui -e esp32usb` compile.
- Size and quality: the operator expects the code+tests to shrink ~5 %
  (≈ 18 kLOC of the 369 kLOC baseline) and to gain clarity. Measure the LOC
  before/after and report the delta; the shrink is the expected
  consequence of deleting the sign plumbing, not a target to chase.

## References

- `lib/homing/include/homing.h:71,92,217` (hard-coded sign table).
- `esp32gui/src/main.cpp:211-226` (DIR+/DIR−), `esp32gui/include/config_store.h:50`.
- `lib/motion_core/include/motion_core.h:291-303` (HOME frame `direction`).
- `rp2040/src/hw_untested/stepper_axes.cpp:80`,
  `FastAccelStepper.h:147` / `FastAccelStepper.cpp:288-318` (pin polarity).
- `doc/system_requirements.md` FR-MOT-017/018 (panel keeps the node
  updated; the push path polarity joins).
- The sign-multiplication sites: `lib/homing_core/src/homing_core.cpp:450`,
  `lib/homing/src/homing.cpp:288,693,715`, `lib/span_measure/src/span_measure.cpp:98`,
  `lib/sine/src/sine.cpp:95-151`.