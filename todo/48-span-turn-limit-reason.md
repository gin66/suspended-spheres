# 48 — Double-home failure shows the turn-count limit

Status: open.

## Use case

Thread exchange (`NFR-MAINT-002`, requirements v5.8). A double home whose
search reaches the turn-count cap before the endstop stops and faults.
Today every such failure is the same report: span status 1, and the motor
screen prints `SPAN AXn failed`. The homing reason `travel limit before
stop` stays on the node. A broken thread (`NFR-REL-004`) and a cap left
over from the old thread look the same.

## Work

1. The span report distinguishes a search that stopped because the
   turn-count cap was reached. Status 0 stays success, status 2 stays
   cancel, and the generic failure stays status 1. This cause gets its
   own status. The node already knows the cause (`FaultReason::TravelLimit`
   while the search cap is the turn count). `span_measure` currently folds
   that into status 1.
2. The motor screen states the reason in these words: the endstop was not
   reached because of the turn-count limit. Other failures keep their own
   wording.
3. A failed report does not store a new turn count. That part already
   holds; the repro keeps it.

## Acceptance

- A double home that exhausts the turn-count cap before the endstop shows
  that the endstop was not reached because of the turn-count limit.
- A timeout, a cancel, and a stall that is not this cap do not show that
  sentence.
- The stored turn count is unchanged.
- Host repro: the span report carries the distinct status, and the motor
  screen text is that sentence. The repro fails while every fault is
  status 1 and the screen prints `SPAN AXn failed`.

## References

- `doc/system_requirements.md` `NFR-MAINT-002`, `NFR-REL-004`,
  `T-MAINT-001`.
