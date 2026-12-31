# 55 — Show convergence anomaly and intermittent FOLLOWING fault (deep/first-show seeds)

Status: resolved — root-caused in `fire_adjustment` (oscillating fixed
point and stale end-hold beyond the 5 s streamed horizon), fixed with host
repro B7, HW-verified on v0.1.117 (full sine sweep, correct take ends, no
fault/MISS/endstop). Also exposed and fixed the JSON parser optional-key
defaults and the missing geometry push on ASSIGN. Original report: Separated from todo/34 (the resend storm) — the
fault run had no MISS/resend activity, so the storm mechanism is not
involved.

## Observed (bench, 30 Dec 2026)

Setup: 4-axis bench, all axes homed in-session, show `sine_1p45m.hbp`
(120 balls / 1200 windows / 36000 ms; take extent 1460 mm ≤ global
l_min 2000 mm → plays 1:1 as authored), POSMAP board 0 = 0 22 44 66,
DRUM 0 0 0 0, **DIRPOL board 0 = 0 0 1 1** (axes 0/1 normal, axes 2/3
inverted). Node mm→counter mapping verified at 25.465 steps/mm (see
todo/56).

- Run 1 (first show after homing): axes 2/3 finished at the take's absolute
  end positions (implied final 1052.8 / 213.5 mm node-mm vs take end
  1059.6 / 218.8 mm — err −6.8 / −5.3 mm). **Axis 0 finished at 1656.2 mm
  node-mm ≈ 2×take-end − seed** (2×853.4 − 57.85 = 1648.9, err 7 mm) — a
  mirror-like overshoot past the take max (1460 mm). **Axis 1 finished at
  316.1 mm, not the take end 1451.8 mm.**
- Run 2 (seeded from run 1's deep positions): one intermittent
  `fault board 0 state 5 flags 0x20` (MC_STATUS_FAULT /
  MC_STATUS_FAULT_FOLLOWING) at 11.6 s into the show; **no MISS or resend
  before it**; show stopped (commission_stop_all).
- Run 3 (after run 2's fault + STOP): all four axes finished at the take's
  absolute end positions (err ≤ 7.5 mm) — including axes 0/1.

Background CAN behaviour (present in every run, storm-era runs included —
pre-existing bench characteristic): fly can2040 RX stalls (`err`, ~2% of
frames), panel TWAI bus errors (~4–6% of frames). The show miss/resend net
is the precaution net for such losses.

## Candidate causes

- First-show seed/convergence state on axes 0/1 (homed earlier / different
  session state; axes 2/3 were homed immediately before run 1).
- DIRPOL asymmetry (0 0 1 1): axes 0/1 differ in polarity from axes 2/3 —
  check the effect on seed/convergence sign.
- Convergence timing: axis 1's gap (≈1395 mm node-mm) against the 36 s show
  — a slow adjustment could still be running at finish or diverge.
- CAN frame loss (RX stall / bus error) at an unlucky moment — run 2's
  fault and run 1's axis 0/1 finishes could both be that.
- Fault path: B6 stuck-adjustment precaution (`lib/show_core/src/show_node.cpp`
  ~line 306: `transition_end_us != 0 && now > transition_safety_us`) vs
  `mc_trajectory_push` failure (~line 393 → FOLLOWING status). The
  axis-internal MC_FAULT_JOIN/RANGE/ACCEL bits are not visible to the
  panel — node-side instrumentation is needed.

## Work

1. Reproduce or bound: repeat the show from homed and from deep seeds;
   count the fault / wrong-finish rate.
2. Instrument the node (per-window position log at sync / activation /
   adjustment, or report the axis-internal fault bits and
   `following_error[]` through health) to identify the fault path and why
   axes 0/1 finished wrong in run 1.
3. Check the DIRPOL asymmetry's effect on seed/convergence sign.
4. Decide: fix (host-tested), or document as bounded bench noise with
   evidence.

## Acceptance

- Fault / wrong-finish rate measured over N shows; root cause identified
  (path + axis + trigger); either a host-tested fix or a bounded
  documentation with evidence.

## References

- `lib/show_core/src/show_node.cpp` (fault paths, adjustment),
  `lib/playback/src/playback.cpp` (seed/mapping),
  `lib/fly_loop/src/fly_iterate.cpp` (`seedHomedAxes`).
- todo/34 (resend storm — fixed; different failure mode),
  todo/56 (steps/mm calibration — position domain).
- Handover 30 Dec 2026 (runs 1–3 evidence).