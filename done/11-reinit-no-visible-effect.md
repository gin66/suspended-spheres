# reinit prints "requested" but no visible effect

Status: resolved (code 24 Dec; HW-verified 28 Dec on v0.1.105 — reinit
re-runs bring-up and prints the ready mask)
Group: bench-console (bench console interpreter)

## Observed

Bench run:

- `reinit` → "reinit requested", nothing else follows in the excerpt.
  The command is supposed to stop, re-run TMC bring-up and leave axes
    disabled ("axes stay disabled").
- A subsequent help still prints the full command list; whether TMC
  bring-up re-ran and what ready-mask resulted is not visible.

## Next step

Verify take_reinit_request() → re-init flow (rt_tmc_begin) and print
the resulting ready mask; check that axes are indeed disabled after reinit.

## Resolution (24 Dec session)

- The reinit effect chain is explicit in `fly_iterate.cpp`: abort homing,
  stop all axes, drivers off, then `rt_tmc_begin`, and the result is printed:
  "reinit: TMC ready=0x%02X; axes stay disabled". The ready mask is also in
  the node state (`reinit_state`) and the fault LED clears on all-ready.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- Code chain in fly_iterate.cpp: ReinitAbortHoming -> ReinitStopAllAxes ->
  ReinitDisableAllAxes -> ReinitTmcBegin (ready mask -> `state.tmc_ready`,
  `reinit_state(ready)`, fault LED clear on all-ready, printed line).
- Host test IT8 (test_fly_iterate.cpp) pins the order and the state:
  homing aborted, every axis stopped once, drivers disabled, `tmc_begin`
  called once, node IDLE on kTmcAll and WAIT_DRIVER on a partial mask.
- HW (doc/bench/todo11_reinit_20261228.log): `reinit` re-ran the full
  bring-up for all four drivers (SENDDELAY … SGTHRS, each "ready"),
  printed "tmc: init done ready=0xf/0xf" and "reinit: TMC ready=0x0F;
  axes stay disabled"; the follow-up `status` shows all four drivers
  ready online at the bring-up defaults (run_ma=300, sgthrs=40), axes
  disabled and stationary. The effect is now fully visible.
- Side evidence for todo/33: the same log shows tmc1's init read already
  at DRV_STATUS=0x800800c0 (ola/olb set) right after a fresh bring-up with
  the motor stationary — the sticky state is driver-internal, not
  motion-induced. Added to todo/33.
