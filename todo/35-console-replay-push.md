# Bench console: push SD-installed commands/images over serial without re-typing

Status: open
Group: bench tooling

## Observed

- 2026-12-28 bench (todo/18 HW session): the Fly bench console accepts
  commands only by typing them over USB serial; an image installed on the
  panel's SD (or a panel-side config change) cannot be replayed or applied
  from the console without re-typing each command. Two serial bridges had
  to be scripted by hand (/tmp/panel_serial_bridge.py,
  /tmp/fly_serial_bridge.py) to run a single repro session.

## Scope

1. A `replay <file>` / `push <name>` console verb (bench-only, never in the
   production image) that reads a script of console commands from the SD
   card or from a host-provided transfer and echoes each result.
2. Optionally mirror panel-side state changes (span stored, geometry
   changed) to the console log so a bench session can be reconstructed
   from one log.

## Acceptance

- A bench session can be driven from a single checked-in script and
  reproduced verbatim; the production image still contains no recorder or
  replay code (release_gate.h unchanged).