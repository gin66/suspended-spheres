#!/usr/bin/env python3
"""CAN-on / outputs-on 10-minute UART soak.

Baseline stats+temp, play sine_60s.hbp cycle, print-only stats every 30 s
and temp every 60 s for 600 s, then stop and record. Aborts on a panel
show/node fault, a driver going offline, can err, or can rx stalling.
A single rd_fail does not abort; the delta is recorded."""
import re
import serial
import sys
import time

PANEL = "/dev/cu.usbmodem5C930881801"
FLY = "/dev/cu.usbmodem11343101"
LOG = sys.argv[1]
SOAK_S = int(sys.argv[2]) if len(sys.argv) > 2 else 600

PANEL_FAULT = re.compile(r"fault board|\[E\]\[show\]|node fault during show")
FLY_FAULT = re.compile(r"ready=0|playback fault|can err=[1-9]|\bot=1\b|\botpw=1\b|thermal|estop",
                       re.IGNORECASE)
RX_RE = re.compile(r"can rx=(\d+)")
STATS_RE = re.compile(r"tmc(\d)@(\d): ready=(\d).*?rd_fail=(\d+) "
                      r"rd_nostart=(\d+) rd_stoplow=(\d+) rd_diag=(\d+) "
                      r"rd_badframe=(\d+) wr=(\d+) wr_ok=(\d+) wr_fail=(\d+)")
TEMP_RE = re.compile(r"mcu_temp_c=(\d+)")

panel = serial.Serial(PANEL, 115200, timeout=0.2)
fly = serial.Serial(FLY, 115200, timeout=0.2)
time.sleep(0.3)
panel.reset_input_buffer()
panel.write(b"\nenable\n")
fly.reset_input_buffer()
fly.write(b"\n")
time.sleep(0.4)
panel.read(4096)
fly.read(4096)

out = open(LOG, "w")
t0 = time.time()
abort = None
last_rx = None
last_rx_change = time.time()
rx_max = 0
stats_marks = []   # (t, {axis: (rd_fail, rd_stoplow, rd_badframe, wr_fail)})
temps = []


def log(tag, line):
    out.write(f"[{time.time():.3f}][{tag}] {line}\n")
    out.flush()


def pump(tag, ser, check=True):
    global abort, last_rx, last_rx_change, rx_max
    chunk = b""
    while True:
        more = ser.read(8192)
        if not more:
            break
        chunk += more
        if len(chunk) > 65536:
            break
    for line in chunk.decode(errors="replace").splitlines():
        log(tag, line)
        if not check or abort:
            continue
        if tag == "panel" and PANEL_FAULT.search(line):
            abort = f"panel fault: {line.strip()}"
        elif tag == "fly":
            if FLY_FAULT.search(line):
                abort = f"fly fault: {line.strip()}"
            m = RX_RE.search(line)
            if m:
                n = int(m.group(1))
                if n != last_rx:
                    last_rx = n
                    last_rx_change = time.time()
                    rx_max = max(rx_max, n)
    return


def ask_fly(cmd):
    fly.write(b"\n" + cmd.encode())


def read_until_quiet(ser, cap=16384, quiet_s=0.4, max_s=5.0):
    """Read a command response: the fly console answers on its own cadence
    (250 ms iterate while playing, 1 s when idle), so a fixed sleep misses
    late replies. Read until no data arrives for quiet_s seconds."""
    buf = b""
    deadline = time.time() + max_s
    last = time.time()
    while time.time() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk[:cap]
            last = time.time()
        elif time.time() - last >= quiet_s:
            break
        else:
            time.sleep(0.05)
    return buf.decode(errors="replace")


def snap_from(text):
    snap = {}
    for m in STATS_RE.finditer(text):
        ax = int(m.group(1))
        snap[ax] = tuple(int(m.group(i)) for i in (4, 5, 6, 7, 8, 11))
    return snap


log("harness", "===== setup =====")
ask_fly("stats")
base_text = read_until_quiet(fly)
for line in base_text.splitlines():
    log("fly", line)
base = snap_from(base_text)
stats_marks.append((time.time(), base))
ask_fly("temp")
temp_text = read_until_quiet(fly, cap=4096)
for line in temp_text.splitlines():
    log("fly", line)
    m = TEMP_RE.search(line)
    if m:
        temps.append((time.time(), int(m.group(1))))
panel.write(b"\nstatus\n")
time.sleep(1.5)
for line in panel.read(16384).decode(errors="replace").splitlines():
    log("panel", line)

log("harness", "===== play sine_60s.hbp cycle =====")
panel.write(b"play sine_60s.hbp cycle\n")
t_play = time.time()
rx_at_play = last_rx if last_rx is not None else 0
stream_checked = False

next_stats = t_play + 30
next_temp = t_play + 60
while time.time() - t_play < SOAK_S and not abort:
    now = time.time()
    if now >= next_stats:
        ask_fly("stats")
        next_stats += 30
        text = read_until_quiet(fly)
        for line in text.splitlines():
            log("fly", line)
        snap = snap_from(text)
        if snap:
            stats_marks.append((now, snap))
        continue
    if now >= next_temp:
        ask_fly("temp")
        next_temp += 60
        for line in read_until_quiet(fly, cap=4096).splitlines():
            log("fly", line)
            m = TEMP_RE.search(line)
            if m:
                temps.append((now, int(m.group(1))))
        continue
    pump("panel", panel)
    pump("fly", fly)
    if not stream_checked and time.time() - t_play > 12:
        stream_checked = True
        if rx_max < rx_at_play + 5000:
            abort = (f"play not streaming: can rx {rx_at_play} -> {rx_max} "
                     "12 s after play (playback refused or no stream)")
    if last_rx is not None and time.time() - last_rx_change > 20:
        abort = f"can rx stalled at {last_rx} for >20 s during play"
    time.sleep(0.05)

elapsed = time.time() - t_play
if not abort:
    log("harness", "===== stop =====")
    panel.write(b"\nstop\n")
    time.sleep(2.0)
    for line in panel.read(16384).decode(errors="replace").splitlines():
        log("panel", line)
else:
    log("harness", f"===== ABORT: {abort} ===== stop =====")
    panel.write(b"\nstop\n")
    time.sleep(2.0)
    pump("panel", panel, check=False)
    pump("fly", fly, check=False)

ask_fly("stats")
final_text = read_until_quiet(fly)
for line in final_text.splitlines():
    log("fly", line)
final = snap_from(final_text)
ask_fly("temp")
for line in read_until_quiet(fly, cap=4096).splitlines():
    log("fly", line)
    m = TEMP_RE.search(line)
    if m:
        temps.append((time.time(), int(m.group(1))))

log("harness", "===== summary =====")
log("harness", f"play duration {elapsed:.1f}s, abort={abort}")
log("harness", f"can rx max {rx_max}, final {last_rx}")
for ax in sorted(final):
    b = base.get(ax, (0, 0, 0, 0, 0, 0))
    f = final[ax]
    log("harness", f"axis {ax}: rd_fail +{f[0]-b[0]} rd_nostart +{f[1]-b[1]} "
        f"rd_stoplow +{f[2]-b[2]} rd_diag +{f[3]-b[3]} rd_badframe +{f[4]-b[4]} "
        f"wr_fail +{f[5]-b[5]}")
if temps:
    ts = [t for _, t in temps]
    log("harness", f"mcu_temp_c min {min(ts)} max {max(ts)} final {ts[-1]}")
log("harness", f"stats blocks {len(stats_marks)}, temps {len(temps)}")
out.close()
panel.close()
fly.close()
print("soak done:", LOG, "abort:", abort)