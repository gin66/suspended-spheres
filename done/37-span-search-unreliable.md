# todo/37 — Span search is unreliable: stall detection only works on the winding side

Status: resolved — operator reports span search is reliable now; the earlier
observations were consequences of the solved coordinate-system/wiring and
mechanical-understanding issues, not an outstanding search defect. Original
bench note: found 28 Dec (v0.1.107 node, v0.1.106 panel) while re-testing
todo/18.  Operator: "AX0 double home has worked this time. This
gives impression of not being reliable."  Correct — the trace proves it.

## Observed failure signatures

1. **Start at top, span search descends**: the search passes the bottom stop
   zone with no stall (`sg≈218..262` vs `thr=180`), faults
   `home: tmc0@0 fault=travel limit before stop` at the travel cap, and the
   axis holds torque with the weight pressed at the stop ("weight held at
   endstop", twice).
2. **Start at bottom**: phase 1 stalls immediately at the bottom
   (`sg=12`, winding against the weight); the run completes and stores the
   span.  Same code, opposite outcome — success depends on the starting
   position and string slack.

## Root cause (corrected 28 Dec after operator review)

Operator correction: in double-home the **unwinding runs first to the bottom**,
then the **winding runs against gravity to the endstop** — so the final stop is
always a stall-side stop and SG detection is not the weak side.  The weak side
is the **travel cap**: the search cap is the *stored* span in turns
(`commission.cpp:1352` reads `span_store_get` = 2475 -> `max_turns = 25`;
node `fly_node.cpp:225` -> `homing_core.cpp:401-405`, cap =
`(span_turns + 1) × 200 × microsteps`).  The stored turns were measured under
one hang state and one drum circumference; the true stop-to-stop distance can
exceed it (bench spans vary 1433–1525 mm across axes).  When the true distance
is a hair more than the cap, the winding search exhausts the cap just before
the endstop -> `FaultReason::TravelLimit` ("travel limit before stop",
`homing_core.cpp:665/766`) -> torque held with the weight at the stop.
When the stored value happens to cover the distance, the run succeeds.
Same code, coin flip — the 106-era successes and today's faults are the same
measurement flipping a coin.

## Fix plan (each item with a host repro per AGENTS.md)

1. **Cap must cover the true distance with margin.**  Derive the search cap
   from the stored span *plus* a margin that covers the measured span range
   (bench spans 1433–1525 mm) and drum-circumference uncertainty; a cap that
   can land short of the true stop is a config error to log and grow, not a
   fault to hold through.
2. **Never hold torque at a faulted stop.**  On any span-search fault the axis
   backs off a few mm and the drivers disable (FR-MOT-016 spirit).
3. **Travel cap sanity:** the cap must be derived with a margin that covers
   the measured span range (bench spans 1433–1525 mm) and the drum
   circumference actually in use; a cap that can land short of the true stop
   is a config error to log, not a fault to hold through.
4. **Panel:** HOME ALL X2 retries a failed axis once before reporting failure.

## Host repro (write first, fails against current code)

A `homing_core`/`span_measure` scenario whose true stop distance is a hair
above the stored-turn cap: current code must fault `TravelLimit` and hold;
fixed code must either grow the cap with margin, accept the capped position
with a warning, or back off + disable — never hold torque at the stop.
Pattern: `tests/test_show_endstop.cpp` (SE1).

## References

- todo/18 (incident history, lessons), FR-MOT-017/018, RISK.md #22.
- Bench traces 28 Dec: `travel limit before stop` at travel ≈ 80000 from a top
  start; bottom-start run stores the span after an immediate `sg=12` stall.