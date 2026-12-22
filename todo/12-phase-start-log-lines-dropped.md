# Phase start lines dropped when Serial TX has no room

Status: open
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
