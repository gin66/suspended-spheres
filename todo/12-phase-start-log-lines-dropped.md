# Phase start lines dropped when Serial TX has no room

Status: resolved (code + HC17, 24 Dec)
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
