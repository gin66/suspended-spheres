# AX1 FWD does not work; BACK works — the ALIGN MOTORS direction BUTTONS

Status: open (26 Dec reframed: it is the panel UI, not the motion layer;
console motion verified healthy both directions — HW button test pending,
blocked on a Fly power cycle after the 26-Dec DIAG probe latched the
thermal latch)
Group: panel-ui (esp32gui UI); ties to todo/19

## Reframe (26 Dec, user)

The 22-Dec report was about the **direction buttons on the panel's ALIGN
MOTORS screen**, not console motion. That is the screen todo/19 fixed (the
assign panel covered the DIR row and ate the taps) — and todo/19 was only
verified with the host PNG audit, never on the real panel. So todo/17 is
the HW confirmation of todo/19's fix, axis by axis.

## Console evidence (26 Dec, Fly v0.1.97) — motion layer healthy

- `move 1 -200 400`: pos 0 → −200, carriage moved **down** (user observed).
- `move 1 +200 400`: pos −200 → 0, carriage moved **up** (user observed).
- Signs match `kAxisUpSign[1] = +1` (+ = up/search, − = down/backoff),
  consistent with todo/04's backoff semantics.
- The 22-Dec report predates the current firmware; no console-level FWD
  failure reproduces. The fault lives in the UI layer (button taps), which
  todo/19's layout fix addresses — pending on-panel verification.

## HW verification plan (after Fly power cycle)

1. Panel on ALIGN MOTORS: tap each axis's FWD/BACK buttons, watch the motor
   (or use the bench `press <name>` hook and time command → action → flush).
2. All four axes × both directions must jog; a dead button reproduces the
   original report. Record which axes needed todo/19's layout fix to work.
3. If a button still fails after todo/19: dump the UI snapshot state for the
   screen (disabled flag? wrong axis mapping? action handler?).