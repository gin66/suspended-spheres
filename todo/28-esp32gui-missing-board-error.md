# esp32gui: missing board ID in the paired list must flag an error condition

Status: open (report 28 Dec; HW repro pending)

Group: esp32gui (commission / known-board list)

## Observed

The esp32gui has been "paired" with known board IDs (the `s_known` table in `commission.cpp`, persisted via `cfg->boards[i]`). If one of these known board IDs is missing from CAN — e.g. detected after a couple of seconds — the panel does not flag it as an error condition.

## Hypotheses

1. The known-board list is only consulted for assignment/lookup; absence of a known board is not checked against the live CAN node table.
2. The panel has no health/status path that compares the paired list against the online node set.

## Next step


- Add a check in the esp32gui that compares the paired known-board list against the CAN-online node set (after a short detection window, e.g. ~2 s).
- If a known board is missing, flag it as an error condition on the panel (visible status/alert).
- If the missing board is final, allow it to be deleted from the paired list; the state returns to green.
- Do NOT treat missing boards that simply reach 120 motors (i.e. the grid is not full) as an error — only a paired board that went missing is an error.
