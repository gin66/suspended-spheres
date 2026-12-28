# DIAG accepts only via level, never an edge

Status: resolved (code + bench doc 24 Dec; re-verified 28 Dec on v0.1.105)
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

Every accepted home in the traces shows ev=0 abort=0 diag=0 on every log
line, yet accepts happen anyway.

- `home 1` accept t=2843 travel=4686 (ev/abort/diag all zero).
- `home 0` accept t=3268 travel=5536 (same, all zero).
- `lvl=` toggles 1↔0; the level gate in pollSearch seems to be doing
  all detection.

## Hypotheses

1. The DIAG rising-edge latch never fires because the signal is
   active-low on this wiring (driver pulls DIAG low) while diag_latch.c /
   tmc2209 is watching for kEdgeRise.
2. DIAG pulses are too short to be latched at the poll rate, so only
   a held level is seen.

## Next step

Confirm DIAG polarity on the Fly-Micro4 (active high vs active low) and
whether diag_latch should watch kEdgeFall, or whether the held-level path is an intentional workaround.

## Resolution (24 Dec session)

- Polarity is documented from the bench: `doc/tmc2209_characterization.md`
  records DIAG as "Active high, rising-edge latched in the GPIO ISR" - the
  active-low hypothesis is refuted by measurement.
- The level path is deliberate, not a workaround gap: `PhaseInput.diag_level`
  is sampled every Search/Measure poll and gated exactly like the edge (accel
  blank + settle + decel tail), because a stop that holds DIAG high after the
  window-open clear raises no new edge (`homing_core.cpp` pollSearch/
  pollMeasure). The one-shot `diag_clear` when the window opens discards
  pre-window edges without losing a held level.
- `diagForEval` still combines latch + SG abort for the edge path.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- Polarity is a documented bench fact, not a guess: the bring-up defaults
  table in doc/tmc2209_characterization.md records DIAG "Active high,
  rising-edge latched in the GPIO ISR"; the 2026-11-10/15 bench sessions
  (doc/bench/tmc2209/) logged real DIAG STALL events (775 in one 30 mA
  log), so the active-low hypothesis stays refuted by measurement.
- Level path is deliberate and gated exactly like the edge: `level_stop`
  in pollSearch/pollMeasure requires `diag_level` past the accel blank and
  settle steps (homing_core.cpp), with the rationale in the code comment —
  a stop holding DIAG high after the window-open clear raises no new edge.
  The window-open `diag_clear` discards pre-window edges.
- Trace semantics explain the original symptom: the log's `diag=` field is
  `diagForEval(latched, sg_aborted)` — the edge path only. A held-level
  stop (or a plain SG/stop accept) never increments `ev/abort/diag`, so
  "accepts with all three zero" is the expected signature, not a defect.
- Host tests pin both halves: HC13 (held level inside the open window
  aborts at exactly the accel blank, no edge, StopWait + rebase) and HC15
  (pre-window level discarded, no abort), plus further level-path cases;
  656/656 pass on this tree.
- Today's v0.1.105 bench traces (todo02/todo03 logs) are consistent with
  the semantics: `lvl=` toggles, accepts land with the edge counters at 0.

No code change; no new HW run needed (polarity already measured on the
bench; behaviour pinned by host tests against the production core).
