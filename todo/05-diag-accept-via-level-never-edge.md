# DIAG accepts only via level, never an edge

Status: resolved (code + bench doc, 24 Dec)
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
