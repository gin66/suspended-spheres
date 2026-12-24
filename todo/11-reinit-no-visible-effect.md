# reinit prints "requested" but no visible effect

Status: resolved (code, 24 Dec)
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
