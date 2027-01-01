#!/usr/bin/env python3
"""HOME ALL on the bench: navigate the panel UI to the HOME ALL screen,
press HOME ALL (mode 0), capture both serials until 'ALL complete'."""
import serial
import sys
import time

PANEL = "/dev/cu.usbmodem5C930881801"
FLY = "/dev/cu.usbmodem11343101"
LOG = sys.argv[1]
MAX_S = int(sys.argv[2]) if len(sys.argv) > 2 else 300

panel = serial.Serial(PANEL, 115200, timeout=0.2)
fly = serial.Serial(FLY, 115200, timeout=0.2)
time.sleep(0.3)
panel.reset_input_buffer()
panel.write(b"\nenable\n")
time.sleep(0.4)
panel.read(4096)
fly.reset_input_buffer()
fly.write(b"\n")
time.sleep(0.3)
fly.read(4096)

out = open(LOG, "w")
t0 = time.time()


def log(tag, line):
    out.write(f"[{time.time():.3f}][{tag}] {line}\n")
    out.flush()


def drain(tag, ser, limit=8192):
    got = b""
    while True:
        chunk = ser.read(limit)
        if not chunk:
            break
        got += chunk
        if len(got) > 65536:
            break
    text = got.decode(errors="replace")
    for line in text.splitlines():
        if "lv_task" in line:
            continue
        log(tag, line)
    return text


# Navigate: SETUP hub -> AXIS HOME row -> HOME ALL button.
log("harness", "press setup")
panel.write(b"press setup\n")
time.sleep(1.0)
drain("panel", panel)
log("harness", "touch AXIS HOME row (356,201)")
panel.write(b"touch 356 201 60\n")
time.sleep(1.0)
drain("panel", panel)
log("harness", "touch HOME ALL button (95,82)")
panel.write(b"touch 95 82 60\n")
time.sleep(1.0)
drain("panel", panel)

done_at = None
all_start_seen = False
while time.time() - t0 < MAX_S:
    for name, ser in (("panel", panel), ("fly", fly)):
        text = drain(name, ser)
        if "ALL start mode" in text:
            all_start_seen = True
        if "ALL complete" in text:
            done_at = time.time()
    if done_at and time.time() - done_at > 4:
        break
    time.sleep(0.05)

log("harness", f"ended after {time.time() - t0:.1f}s "
    f"(start seen: {all_start_seen}, complete: {'yes' if done_at else 'no'})")
out.close()
panel.close()
fly.close()
print("home-all capture done:", LOG, "complete" if done_at else "TIMEOUT")