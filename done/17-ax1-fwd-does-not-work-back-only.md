# AX1 FWD does not work; BACK works — the ALIGN MOTORS direction BUTTONS

Status: resolved (28 Dec: real-panel HW verification complete — user tapped
FWD/BACK on all four axes × both directions, all jog; confirms todo/19's
global layout fix end-to-end)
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

## HW verification 28 Dec (real panel, v0.1.105) — complete

The user tapped the FWD/BACK direction buttons on the panel's ALIGN MOTORS
screen for **all four axes × both directions (the full 8-combo sweep)** and
confirmed every combination jogs the carriage. No dead button; the original
"AX1 FWD does not work" report does not reproduce.

- This is the real-panel confirmation todo/17 existed for: todo/19's fix was a
  global layout change (the assign panel covered the DIR row on every axis),
  host-audited 24 Dec but never run on the panel until now. With the full
  sweep passing, the fix is confirmed end-to-end on hardware.
- The motion layer was already proven healthy independently (26-Dec console
  evidence above: `move 1 ±200` jogs both directions, signs match
  kAxisUpSign[1]). Motion layer + UI layer together = FWD/BACK works.
- The old blocker (Fly power cycle after the 26-Dec DIAG probe latched the
  thermal latch) is long cleared: the board runs v0.1.105 and ran `home 0` +
  `timeuart` cleanly on 28 Dec.
- Evidence: user report (consultant on the bench, real panel, 28 Dec). No
  serial capture was taken during the tap sweep; the confirmation is the
  physical button test the plan called for.