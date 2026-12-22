# reinit prints "requested" but no visible effect

Status: open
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
