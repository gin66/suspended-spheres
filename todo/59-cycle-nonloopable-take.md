# 59 — CYCLE must work for takes that do not end where they start

Status: open (operator, 30 Dec 2026: "sine_30s does not end where it starts.
This may be valid for nearly all animations, so the 4 s transition kicks in.
=> CYCLE ignored is wrong.")

Group: esp32gui-show (CYCLE / loop boundary)

## Observed

- Up to v0.1.117 a repeating take was restarted only when
  `show_hbp_loopable()` was true; otherwise `begin_take()` logged
  `CYCLE ignored` and the show ended at the take end.
- Nearly no real animation ends exactly where it starts, so CYCLE was
  effectively unusable on the bench.
- v0.1.118 streams a repeating take continuously (absolute window indices,
  no STOP / refill gap) and treats the end→start discontinuity as a normal
  boundary gap through the existing adjustment rule. Not yet HW-verified;
  the warning still says "loop boundary re-adjusts".

## Requirement

- CYCLE is never ignored for a non-loopable take. The take repeats through
  the 4 s transition rule at the loop boundary: balls must not jump from the
  take end to the take start; the boundary gap is absorbed smoothly inside
  the allowed speed/acceleration, with no STOP, no pause and no fault.
- A take that *is* loopable still wraps seamlessly (no transition needed).
- The same rule applies to the standalone CYCLE mode and to a repeating
  playlist item; multi-item playlist boundaries still reload the next item.
- Host repro: a non-loopable take repeats and the loop boundary emits a
  gapped/adjusting transition, not a raw jump and not a STOP. On the bench:
  sine_30s in CYCLE runs for at least several loops with smooth boundary
  motion, no fault, no MISS/resend storm and all axes repeat the same
  absolute end/start positions every loop.

## Acceptance

- Host test covering non-loopable CYCLE: stream continues across the
  boundary with an adjustment (fails against the CYCLE-ignored code).
- HW: sine_30s CYCLE for >= 3 loops shows no halt, no STOP, no fault; the
  boundary transition stays inside the stroke and speed limits. The log no
  longer reports CYCLE ignored.
