#!/usr/bin/env python3
"""Capture panel + Fly serials during a panel-orchestrated HOME ALL (todo/08).

Writes tagged lines to the log file; exits early a few seconds after the
panel prints "ALL complete" (or after the max wait).
"""
import serial
import sys
import time

PANEL = "/dev/cu.usbmodem5C930881801"
FLY = "/dev/cu.usbmodem11343101"
LOG = sys.argv[1] if len(sys.argv) > 1 else "doc/bench/todo08_home_all_panel_20261228.log"
MAX_S = int(sys.argv[2]) if len(sys.argv) > 2 else 240

panel = serial.Serial(PANEL, 115200, timeout=0.2)
fly = serial.Serial(FLY, 115200, timeout=0.2)
time.sleep(0.3)
# Arm the panel console (inert until an explicit line); nudge the fly console.
panel.reset_input_buffer()
panel.write(b"\nenable\n")
time.sleep(0.3)
panel.read(4096)
fly.reset_input_buffer()
fly.write(b"\n")
time.sleep(0.2)
fly.read(4096)

out = open(LOG, "w")
t0 = time.time()
done_at = None
while time.time() - t0 < MAX_S:
    for name, ser in (("PANEL", panel), ("FLY", fly)):
        chunk = ser.read(8192)
        if not chunk:
            continue
        for line in chunk.decode(errors="replace").splitlines():
            if name == "PANEL" and "lv_task" in line:
                continue  # flush-timing noise
            out.write(f"[{name}] {line}\n")
            out.flush()
            if "ALL complete" in line:
                done_at = time.time()
    if done_at and time.time() - done_at > 5:
        break
    time.sleep(0.02)

out.write(f"[CAPTURE] ended after {time.time() - t0:.1f}s "
          f"({'ALL complete seen' if done_at else 'timeout'})\n")
out.close()
panel.close()
fly.close()
print("capture done:", LOG)
