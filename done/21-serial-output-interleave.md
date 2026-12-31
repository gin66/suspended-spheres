# Serial output interleaves / loses newline framing

Status: resolved (2026-12-31: host fix + HW re-test on Fly v0.1.129 build
1798736023; tmc_serial buffer and fly_log 320-byte sink both framed; repeated
`status 0` beside CAN-stats burst produced complete lines ending diag=0 and
separate can rx lines).
Group: bench-console (bench console interpreter)

## Observed (Fly v0.1.97, bench console)

The `status 0` dump and the periodic CAN-stats line interleave on the shared
USB CDC with no framing between writers:

```
... sg_result=0/80 tstep=104857can rx=312 tx=4577 err=2 drop=0
```

- `tstep=1048575` lost its last digit mid-number — the CAN-stats writer cut
  in between two `Serial.print` calls of the same dump line.
- The CAN-stats line carries no leading newline, so it merges with whatever
  the previous writer left open.

Both writers are core-0 (`rt_console_stats` in `main.cpp:191-197` and the
console commands), so this is same-core framing/buffering, not the core
split (core 0 = bit-bang/console, core 1 = CAN — compliant, see
`main.cpp:3-9`).

## Consequence

- Cosmetic on the bench, but it breaks automated log parsing: a filter on
  `can rx` silently ate the truncated dump lines during the 26-Dec session
  ("status prints nothing" was a parser artifact, not a console bug).

## Next step

Decide the framing rule (e.g. every emitter line ends with `\n` and starts
fresh, or a single serialized output queue with per-line atomicity) and
apply it to `fly_log`/`rt_console_stats` and the console prints; re-check
with `status N` next to a CAN-stats burst.