#!/usr/bin/env python3
"""Take a batch of bench-console `gaplog` captures over serial.

Sends each command, collects everything up to the `gaplog end` marker, and
appends the raw console text (echo included, exactly as the decoder expects)
to the output file, separated by `### cmd:` markers.  One summary line per
capture is printed so a long run can be watched.

Plan syntax: semicolon-separated entries `command[:count]`, e.g.

    --plan "gaplog 0:20;gaplog 0 250:20;gaplog 0 250 6C:20"

Usage:
    python3 tools/gaplog_capture.py --port /dev/cu.usbmodem11343101 \
        --out doc/bench/gaplog_v01100_run1.txt \
        --plan "gaplog 0:20;gaplog 0 250:20;gaplog 0 250 6C:20"
"""

import argparse
import re
import sys
import time

import serial


def drain(ser, quiet_s=0.3):
    """Read until the port has been quiet for quiet_s."""
    out = b""
    deadline = time.time() + quiet_s
    while time.time() < deadline:
        chunk = ser.read(4096)
        if chunk:
            out += chunk
            deadline = time.time() + quiet_s
    return out.decode("ascii", errors="replace")


def capture_once(ser, cmd, timeout_s):
    """Send cmd, collect lines up to 'gaplog end' (or timeout)."""
    drain(ser)
    ser.write((cmd + "\n").encode("ascii"))
    text = ""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        chunk = ser.read(4096)
        if not chunk:
            continue
        text += chunk.decode("ascii", errors="replace")
        if "gaplog end" in text:
            break
    return text


def summary(text):
    """One-line summary of a capture: ok/val/failure codes/words."""
    fields = re.findall(
        r"(ok=\d|val=\w+|rf=\d+|dn=\d+|dl=\d+|db=\d+|words=\d+|sd=\d+|"
        r"reg=\w+|gap_ms=\d+)", text)
    return " ".join(fields) if fields else "(no header)"


def parse_plan(plan):
    """'cmd:count;cmd:count' -> [(cmd, count), ...]."""
    pairs = []
    for entry in plan.split(";"):
        entry = entry.strip()
        if not entry:
            continue
        if ":" in entry:
            cmd, _, n = entry.rpartition(":")
            pairs.append((cmd.strip(), int(n)))
        else:
            pairs.append((entry, 1))
    return pairs


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--plan", required=True,
                    help='e.g. "gaplog 0:20;gaplog 0 250 6C:20"')
    ap.add_argument("--timeout", type=float, default=8.0,
                    help="per-capture base timeout in seconds (default 8)")
    args = ap.parse_args()

    pairs = parse_plan(args.plan)
    ser = serial.Serial(args.port, 115200, timeout=0.2)
    try:
        drain(ser)
        ser.write(b"version\n")
        boot = drain(ser, quiet_s=0.5)
        if "version" not in boot:
            print("console did not answer 'version' - is the gaplog image "
                  "running?", file=sys.stderr)
            return 2
        print("board:", boot.strip().splitlines()[-1] if boot.strip() else "?")

        with open(args.out, "w") as f:
            # Record the board identity and firmware stamp with the data.
            f.write("# board: " +
                    (boot.strip().splitlines()[-1] if boot.strip() else "?")
                    + "\n")
            for cmd, count in pairs:
                for i in range(count):
                    # Timeout must cover an explicit gap_ms plus the
                    # transaction and the serial dump.
                    gm = re.search(r"gaplog\s+\d+\s+(\d+)", cmd)
                    to = args.timeout + (int(gm.group(1)) / 1000.0 if gm else 0)
                    text = capture_once(ser, cmd, to)
                    # The board's console emits CRLF; the repo's bench logs
                    # are LF and the decoder is line-based, so normalise.
                    text = text.replace("\r", "")
                    f.write(f"### cmd: {cmd} #{i + 1}\n{text}")
                    if not text.endswith("\n"):
                        f.write("\n")
                    f.write("\n")
                    f.flush()
                    done = "gaplog end" in text
                    print(f"[{i + 1:3d}/{count}] {cmd}: "
                          f"{'ok ' if done else 'TIMEOUT'} {summary(text)}",
                          flush=True)
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())