# 51 — Double home (HOME x2): fast move in the wrong direction, full speed into the endstop

Status: resolved (30 Dec) — found 29 Dec 2026 on the bench with v0.1.111;
root-caused and host-verified 30 Dec 2026; bench HOME x2 on v0.1.112 passed
under operator supervision (all acceptance items met).

Group: homing / span measurement

## Observed

Bench, v0.1.111 (panel + fly), 29 Dec 2026 ~21:51, AX0, HOME x2 from the
panel (span cap 200 turns). Evidence:
`doc/bench/2026-12-29-double-home-runaway/` (panel and fly console captures).

Mechanics (corrected 29 Dec 2026 — do not re-litigate the endstop layout):
the upper stop is the only hard homing reference. The bottom is where the
spool is completely unwound — a mechanical turnaround, **not** a StallGuard
endstop; from there any spool rotation winds back up, and the weight is
simply pulled up to the endstop. HomeA winds one direction until it hits the
upper endstop. HomeB winds the opposite direction: unwind → bottom out →
wind back up → hit the *same* upper endstop. So both homes accept at the
same top stop, and HomeB's accept travel is the full excursion `N`.

What the capture shows, in order:

- HomeA (first home, toward the top): fine. Homes to the upper endstop, SG
  collapse, accept, backoff, ok.
- HomeB (second home, opposite winding): fine. It runs the full excursion and
  accepts at the same upper endstop; this accept is the span measurement.
- **Then the final movement ran into the endstop.** The fly log shows one
  continuous run of ~80 000 steps over ~40 s at the homing speed
  (~2000 steps/s) with SG never collapsing during the run (free, sg≈214–256 >
  thr=180) until the mechanical stall at the endstop produced
  `accept t=40896 travel=80792`. The double home then "completed" and
  reported a span (`turns 24.80 status 0`); the panel stored it
  (`board 0 axis 0: 24.80 turns stored`, warning `L=1528.6 mm < L_min+B`).

The symptom, stated plainly: **after two correct homes, a final full-speed
movement made endstop contact.** Where the endstops sit is secondary; the
final movement hitting the endstop is the fault. Which move that final
movement is (a fast move vs. the final home) and why it ran the excursion is
the open question — see Evaluation status.

- Operator's split, three bugs:
  1. the fly did not prevent running into the endstop,
  2. the fast move was in the wrong direction,
  3. the host suite was green — there is no HOME x2 test.

## Evaluation status (29 Dec 2026)

- Host repro written first: `tests/test_span_home_x2.cpp` (SX1–SX4) runs the
  production `span_measure` sequencer over the production `homing` policy on a
  simulated world (`tests/span_world.{h,cpp}`).
- **Repro world bug found and fixed.** `span_world.cpp::tick()` integrated
  every move as a down-move: `homing_core::travelAt()` returns a positive
  distance and the commanded sign was used only for the magnitude cap, so an
  up-move was driven down and the double home could not be represented. Fixed
  to re-apply the move direction to the integrated delta. Before this the
  repro was red for the wrong reason (nonsense geometry, garbage span).
- After the fix the repro was **red** (SX2: commanded moves leave the track),
  but its world was still a linear track with a top stop *and* a bottom stop,
  and its HomeB homes to the bottom stop. That does not match the real
  mechanism (single upper endstop; HomeB returns to the top; the bottom is an
  unwound turnaround, not a stop). The world model and the invariants were
  reworked to the corrected mechanics (30 Dec 2026): the world tracks the
  weight on `[0, N/2]` plus the wrap (which software direction pays the
  thread out), the bottom is a turnaround that flips the wrap rather than a
  stop, and endstop contact lives in press/slam records instead of clamping
  the track.
- The earlier reading "the measured span is the runaway travel" is not
  confirmed: HomeB (the span measurement) was observed to be correct, so the
  span value and the final endstop run are assessed separately.

## Root cause (30 Dec 2026)

The reworked repro localises the fault exactly, and the bench log confirms
it: the fly log has **three** accepts, not two — `travel=8426 pos=-8426`
(HomeA, search −1), `travel=78092 pos=+78092` (HomeB, search +1, the correct
span measurement) and `travel=80792 pos=-80792` (the final home's search,
the ~80 000-step run at homing speed).

1. **The fast moves were hard-coded to software + ("position increases
   downward"), which is only the payout direction in the unwound wrap.**
   After HomeB the axis rests backoff below the top **in the wind-up wrap**
   (HomeB wound the thread up on its way back to the top stop), so software +
   winds up. FastDown (+N/2) and FastUp therefore wound the thread up and
   drove the ball into the top endstop at full speed — the full-speed
   endstop contact in the symptom. StallGuard cannot bound this: a stall at
   fast speed leaves `SG_RESULT` high, so no sensed stop exists for a fast
   move.
2. **The final home inherited that state.** It started at the pressed top, in
   the wind-up wrap, and its −1 search (payout there) paid out the full
   stroke, turned around at the bottom and wound back up — the ~80 000-step,
   ~40 s run at homing speed ending in `accept travel=80792`. The "final
   movement" the operator saw is this search, not a fast move.
3. **Secondary:** the excursion accounting under-counted by the backoff
   (accept + pre-down = N − backoff, not N), and a runaway accept was clamped
   into a plausible-looking stored span instead of failing.

## Fix (30 Dec 2026, host-verified)

- The fast moves are now derived from the wrap the sequence deterministically
  leaves the axis in: FastDown pays out `N/2 − backoff` steps (negative
  software steps after HomeB), the bottom turnaround flips the wrap and
  FastUp continues in the same direction, winding up `N/2 − pre_down` steps.
  Both are bounded by the measured stroke (≤ N/2) — the bound is arithmetic,
  because SG cannot bound a fast move.
- Excursion = accept + pre_down + backoff = N; an accept above the configured
  travel cap fails the sequence instead of storing a plausible span.
- `tests/test_span_home_x2.cpp`: SX1 completes; SX2 no fast endstop contact
  and no shaft wound past a meeting of the upper stop, from four starts;
  SX3 measured turns = the physical stroke (25.00 on the 80000-step world);
  SX4 final rest at the backoff below the top in the normal wrap. Red against
  the runaway tree (fast_presses=2, slams=2, shaft_max≈158800), green against
  the fixed tree; full suite green (694 tests).
- `tests/test_endstop_place.cpp` covers the corrected world mechanics
  (turnaround is not a stop, wrap flips, the one upper endstop is the only
  homing reference); `tests/test_span_measure.cpp` oracles updated to the
  corrected signs and accounting (SM12 is now "a runaway accept fails").
- Whitepaper §"Panel double-home" updated: excursion derivation, wrap-aware
  fast-move direction, the SG blind spot for fast moves.

## Why the host suite was green

- No test runs the double-home sequence over a physical world.
  `tests/test_span_measure.cpp` drives the sequencer over a scripted fake:
  SM8 sets `last_accept` by hand and asserts the fast moves `+16000` /
  `+15950` — the oracle encodes move magnitudes with no track, no endstops
  and no direction semantics. A move that leaves the track is not expressible
  in the fake, so a wrong-direction full-speed move passes.
- The homing library tests script SG/DIAG at the BSP boundary; none chains
  the span measurement (double home) end to end.

## Work

1. Host repro, test first: a HOME x2 test that calls the fly's double-home
   routine — the production `span_measure` sequencer over the production
   `homing` policy — on a simulated mechanical world that matches the real
   mechanism. The corrected world: a single upper endstop
   is the only StallGuard homing reference; the bottom is the completely
   unwound spool — a mechanical turnaround, not a stop; the weight follows
   the net spool winding and any rotation from the unwound bottom winds back
   up to the endstop. The world integrates commanded moves with the same
   trapezoidal travel model the homing policy uses; a move pushed into the
   upper stop stalls the axis — SG collapses, DIAG asserts, the motor keeps
   counting (slip), as the TMC2209 does. Invariant, stated from the symptom:
   the sequence completes and **no non-homing movement makes full-speed
   endstop contact**; the exact invariants (measured turns = physical stroke,
   final rest position) are finalised once the root cause localises the
   offending move. Red against the current tree.
   **Done (30 Dec 2026):** world reworked to the spool mechanics (wrap
   state, bottom turnaround), invariants SX1–SX4 finalised (see Fix).
2. Fix the sequence and its directions so the double home is physically
   consistent: the fast moves between the homes are bounded by the measured
   stroke and travel toward the intended stop.
   **Done (30 Dec 2026):** wrap-aware fast moves, bounded by N/2 each
   (see Fix).
3. Protection: decide and document where the bound lives so a full-speed
   phase can never drive past an endstop — the sequencer derives bounded
   moves from the measured stroke; the mechanical stall is the last resort,
   not the plan.
   **Done (30 Dec 2026):** the bound is arithmetic in the sequencer
   (≤ N/2 from the measured stroke, direction from the wrap); a runaway
   accept above the travel cap fails. Documented in the whitepaper
   §"Panel double-home".

## Acceptance

- The HOME x2 host repro is red against the tree that ran away on the bench
  and green against the fixed tree; the full suite stays green.
- Bench: HOME x2 on one axis completes with measured turns equal to the
  physical stroke (one documented steps/mm conversion) and no full-speed
  endstop contact.
- The stored turn count of a runaway double home must not look plausible:
  a reported span far outside the configured travel cap is a failure, not a
  measurement.

## Close-out (2026-12-30)

- Fix committed as 1d46d9a, tagged v0.1.112 (local, not pushed); fly
  flashed from the tagged commit (`version 0.1.112 build 1798597493 dirty
  0` on the console).
- Acceptance item 1: the repro is red against the runaway tree (SX2:
  fast_presses=2, slams=2, shaft_max≈158810 from every start) and green
  against the fixed tree; full suite 694 green.
- Acceptance item 2: bench HOME x2 on the v0.1.112 node passed under
  operator supervision (30 Dec 2026) — the sequence completes, the measured
  span is the physical stroke, and no fast move makes endstop contact.
- Acceptance item 3: an accept above the configured travel cap fails the
  sequence instead of storing a plausible span (host: SM12).

## References

- `doc/bench/2026-12-29-double-home-runaway/` — panel and fly console
  evidence.
- `doc/system_requirements.md` FR-MOT-010 (travel cap faults),
  FR-MOT-017 (range rule).
- `doc/motion_streaming_whitepaper.md` — geometry, double-home measurement.
- `lib/span_measure/src/span_measure.cpp` — the sequence under test.
- `tests/test_span_home_x2.cpp` — the host repro (SX1-SX4).