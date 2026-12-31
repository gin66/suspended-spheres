# Missing DIAG must prevent homing and motor movement

Status: open (reported 28 Dec)
Group: precaution / motion gate

## Requirement (28 Dec, Jochen, verbatim)

"Missing DIAG must prevent homing/motor movement !"

## Why — the failure the gate prevents

- DIAG is the StallGuard stop-detection path: homing accepts on the DIAG
  level/edge (todo/05), and motion aborts on DIAG during playback/sine (the
  DIAG guard).
- Jumper missing / wiring fault → the line floats HIGH via the board pull-up
  (todo/15 bench-verified: `diag=1000 lvl=1000`; with the jumper in the
  driver holds it LOW, `diag=0000`).
- With DIAG stuck HIGH, homing's level gate can accept at the first sampled
  point after the blank window → wrong zero at best, a crashed carriage at
  worst; motion runs with no stall protection at all.

## Gate source

`thermal.suspect_mask` (fly_precaution → fly_precaution after todo/32;
fly_precaution.cpp:90-98): set per axis when DIAG is held HIGH with clean, valid
registers after the 1 s hold (`kThermalHoldMs = 1000`); cleared when the line
goes LOW (jumper re-inserted, fly_precaution.cpp:25-27). Healthy idle boards read
LOW (todo/15: `diag=0000` at idle), so there is no false gate. The same mask
already rides the health frame (byte[2] high nibble) and shows as SUSPECT on
the panel (todo/15; prominent alert per todo/31).

Open decision — boot window: suspect needs ~1 s (timing + hold) after boot,
so a home issued in the first second with the jumper out is not gated.
Option: additionally gate on the raw live level (`facts.diag_present_mask`,
fly_iterate.cpp:535) for axes that are idle (stst, not homing) — closes the
window; risk: a legitimate post-stall hold could gate a re-home until it
decays. Recommendation: suspect_mask only, accept the ~1 s window (manual
commands; bring-up precedes motion), revisit on bench evidence.

## Enforcement points (mapped 28 Dec)

1. `handleHome` (fly_iterate.cpp:276) — CAN/panel HOME frame: refuse before
   `homing::start` when `home.axis_mask & gate`; message names the axes
   ("home refused: tmcN DIAG missing — check jumper/wiring"; "precaution:"
   wording per todo/32).
2. `handleJog` / `handleMoveTo` (ALIGN MOTORS, position moves): refuse/skip
   gated axes.
3. Playback/sine/span start frames: refuse when the target axes intersect the
   gate.
4. Bench console: `bench_ops::homeStart`/`spanRun` (bench_ops.cpp:10-27) and
   the console motion commands reach `homing::start`/`span_measure::start`
   directly — gate at the console layer or pass the gate mask in; the bench
   console must not bypass the gate (AGENTS.md: it drives the same
   implementation, not a second one).
5. Panel: surface the refusal (LOG + the todo/31 alert);
   `commission_home_all_poll` must not misread a refusal as
   offline/deadlined (it sends `send_stop_board()` on an offline judgement,
   commission.cpp).

Semantics decision: per-axis skip + name (consistent with the todo/09 reject
pattern — "beginAxis skips … naming the axis, and the queue continues") vs
whole-command refusal. Recommendation: skip + name.

## Recovery

Jumper re-inserted → line LOW → thermal_step clears suspect
(fly_precaution.cpp:25-27) → motion allowed again. No power cycle — unlike the
thermal latch, which the latched state already enforces globally
(fly_iterate.cpp:491-508).

## Requirement sync

- doc/system_requirements.md: add the requirement (DIAG-missing refusal of
  homing/motion) with a new ID; todo/27 already asks for the DIAG jumper
  detection requirement — keep the two in sync (detection reports; this gate
  enforces).
- Cite the ID from this todo and from todo/15/28.

## TDD plan (host, no hardware)

- tests/test_fly_iterate.cpp: drive suspect_mask via the thermal_sample stub
  (s_diag_level_mask already exists, tests/test_fly_iterate.cpp:33); assert:
  1. HOME frame on a suspect axis → refused, `homing::start` not called,
     message logged.
  2. Jog/move-to on a suspect axis → refused; healthy axes in the same mask
     still run (skip + name).
  3. Playback/sine/span start with a suspect axis in scope → refused.
  4. Suspect cleared (line LOW) → the same commands run.
  5. Bench path: homeStart/spanRun gate test (bench_core tests).
- Regression: the existing IT3/IT4 DIAG tests, FS* thermal tests and FL/FN
  loop tests stay green.

## Acceptance

- A node with a pulled DIAG jumper refuses home/jog/move/play/sine/span on
  that axis, with a named-axis message on serial and a panel-visible state;
  re-inserting the jumper re-enables without a power cycle.
- Host tests green; fly_micro4 + esp32can_bench build; the refusal is visible
  on the panel (todo/31).