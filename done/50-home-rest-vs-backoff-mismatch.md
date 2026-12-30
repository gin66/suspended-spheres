# 50 — Home rest position does not match the configured backoff

Status: resolved — operator confirms the home rest matches the configured
backoff on the bench (single documented steps/mm conversion, 1528 steps =
60 mm at 25.465 steps/mm); no separate conversion discrepancy remains.

Group: homing / position conversion

## Observed

After a panel home of all four axes on the bench rig (v0.1.110, 29 Dec):

- fly console `pos`: 1468-1475 steps (two re-homes, 1471-1475 then 1468);
- fly console `home status`: configured backoff `home_steps = 1528`;
- panel shows +47.8 / +47.9 mm where the drum conversion of the rest
  position differs by ~0.1 mm from the expectation (parked delta).

The rest is 60 steps short of the configured backoff. Two steps/mm spaces
are visible in the numbers: the observed rests match ~24.55 steps/mm while
`home_steps = 1528` matches ~25.46 steps/mm (= 3200 / 125.7). The same
split sits behind the parked 0.1 mm delta.

## Assumption (operator, 29 Dec)

Either the stop/clear position is called wrong — the backoff is computed or
converted in the wrong q16 space (the two steps/mm figures above), or the
position where homing clears the stop is not where the code thinks — or
FastAccelStepper has a bug and loses or misreports the position around the
stop and retract.

## Work

1. Host repro or derivation: recompute `home_steps` and the home-position
   payout from the configured geometry and microsteps; check whether 1528
   and the observed rests come from two different steps/mm (q16) spaces.
2. Bench: one axis, `home status` before and after a home; compare the
   commanded retract with the reported rest; repeat with the microstep
   setting changed to separate conversion error from FastAccelStepper
   position tracking.
3. If the conversion is clean, suspect FastAccelStepper position handling
   at the stop/retract boundary and test against the bench spool/drum.

## Acceptance

- The configured backoff and the measured rest agree within the measured
  stop jitter, with one documented steps/mm conversion, or the discrepancy
  is root-caused (wrong q16 space, wrong clear position, or a
  FastAccelStepper behaviour) and fixed.
- The parked +0.1 mm panel delta is resolved by the same finding or
  explicitly separated from it.

## References

- `doc/mechanical_analysis.md` (thread, drum, steps/mm).
- `doc/motion_streaming_whitepaper.md` (position payout).
- todo/37 (span search unreliable) — related position/jitter topic.