# Bench console: push SD-installed commands/images over serial without re-typing

Status: done (host + HW verified 2026-12-31, v0.1.124)

Close-out:
- Bench console verbs: `play <file> [cycle|on|off]`, `stop`, `cycle
  on|off` and `replay <file>` (script from /sdcard/scripts/, no nesting),
  plus `put <name>` — the host-provided transfer that receives a checked-in
  script over serial (lines echoed, a lone '.' ends it), so the SD card
  never has to be opened. `stop` is honoured even while the console is
  unarmed (stopping is the protecting direction).
- Checked-in script: tools/bench_scripts/sine30s_cycle.txt (cycle on +
  play sine_30s.hbp), pushed with `put` and replayed verbatim.
- Host: test_panel_console.cpp PC1-PC4 assert the verbs, the runner and
  the bench-only gate (release_gate.h unchanged); 712 tests pass.
- HW (v0.1.124): put transferred 647 bytes with per-line echo; replay ran
  both script lines; play/stop/cycle exercised across four motion sessions
  (one 122 s CYCLE run + three controlled runs), all started/stopped
  cleanly with zero [E] lines.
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