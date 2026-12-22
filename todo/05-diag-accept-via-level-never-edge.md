# DIAG accepts only via level, never an edge

Status: open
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
