#!/usr/bin/env python3
"""Passive dual-port capture: log panel + Fly serials, send nothing but the
arm line. The operator presses HOME ALL on the panel by hand."""
import serial
import sys
import time

PANEL = "/dev/cu.usbmodem5C930881801"
FLY = "/dev/cu.usbmodem11343101"
LOG = sys.argv[1]
MAX_S = int(sys.argv[2]) if len(sys.argv) > 2 else 600

panel = serial.Serial(PANEL, 115200, timeout=0.2)
fly = serial.Serial(FLY, 115200, timeout=0.2)
time.sleep(0.3)
panel.reset_input_buffer()
panel.write(b"\n")
fly.reset_input_buffer()
fly.write(b"\n")
time.sleep(0.3)
panel.read(4096)
fly.read(4096)

out = open(LOG, "w")
t0 = time.time()
home_start = None
home_done = None


def log(tag, line):
    out.write(f"[{time.time():.3f}][{tag}] {line}\n")
    out.flush()


def drain(tag, ser):
    got = b""
    while True:
        chunk = ser.read(8192)
        if not chunk:
            break
        got += chunk
        if len(got) > 65536:
            break
    for line in got.decode(errors="replace").splitlines():
        if "lv_task" in line:
            continue
        log(tag, line)
        return


log("harness", "passive capture started; waiting for HOME ALL")
while time.time() - t0 < MAX_S:
    for name, ser in (("panel", panel), ("fly", fly)):
        chunk = ser.read(8192)
        if not chunk:
            continue
        for line in chunk.decode(errors="replace").splitlines():
            if "lv_task" in line:
                continue
            log(name, line)
            if "ALL start mode" in line:
                home_start = time.time()
                log("harness", "HOME ALL start seen")
            if "ALL complete" in line:
                home_done = time.time()
                log("harness", "HOME ALL complete seen")
    if home_done and time.time() - home_done > 5:
        break
    time.sleep(0.05)

log("harness", f"ended after {time.time() - t0:.1f}s "
    f"(start: {home_start is not None}, complete: {home_done is not None})")
out.close()
panel.close()
fly.close()
print("capture done:", LOG)