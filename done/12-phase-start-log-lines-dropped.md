# Phase start lines dropped when Serial TX has no room

Status: resolved (code + HC17 24 Dec; HW-confirmed 28 Dec — every home
start on v0.1.105 printed its full header)
Group: bench-console (bench console interpreter)

## Observed

On the cancelled/restarted home, output starts mid-phase:

- Lines begin at t≈500 with sg values already present; the
  `home: … pre_down steps=1273 measure=1146 settle=1059` header
  never appears.

## Cause (likely)

homing.cpp's emit() drops log lines when Serial.availableForWrite()
< 256 during heavy logging. A missing header makes the start of a
home unreadable.

## Next step

Decide whether phase-start lines should be queued / flushed before
further logging, or dropped with a visible marker.

## Resolution (24 Dec session)

- Critical lines (phase start/transition, accept, ok) go through
  `emitCritical`: when TX room is short the line is held in a 4-entry FIFO
  (oldest dropped on overflow) and flushed at the top of later polls, ahead
  of the new work; `HC17` pins the hold-then-flush behaviour and `HC12` pins
  that a room-less console drops non-critical lines without blocking.
- Phase transitions additionally get their own critical line (todo/14), so a
  home start can no longer read as a mid-phase fragment.

## Re-verification 2026-12-28 (v0.1.105 build 1798450108)

Reopened 27 Dec (batch); re-verified clean, resolution above stands:

- Code: `emitCritical` holds the line in the 4-entry FIFO when `logRoom`
  is short (overflow drops only the oldest) and, when room exists, calls
  `flushPending` before the new line — held critical lines are delivered
  ahead of later work; the plain `emit` path drops non-critical lines
  without blocking (homing.cpp).
- Host tests pin it: HC17 (held critical phase-start line delivered on a
  later poll once room opens, "before the phase step"), HC12 (room gates
  non-critical lines), HC18 (phase transitions announced — todo/14).
  656/656 pass.
- HW across the whole 28-Dec session (todo02/todo03/todo08/todo10/todo11
  logs): the cancel-then-restart repro — the original fragment scenario —
  printed the full `pre_down steps=1273 measure=1146 settle=1059` header
  on every start plus the `phase=retract/stopwait/crawl/backoff`
  transitions; the 4-axis panel HOME ALL and every focused home did the
  same. No header-less mid-phase stream appeared in any run today.
