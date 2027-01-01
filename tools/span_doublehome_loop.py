#!/usr/bin/env python3
"""todo/68 repro: rotating double-home endurance loop with serial capture.

Loops `span run <axis> <turns>` over AX0->AX1->AX2->AX3->AX0... so no single
axis takes the whole stress, capturing the full Fly console with timestamps.

Per run:
  - record `stats` + `home status` + stored span turns BEFORE the run
  - send `span run <axis> <turns>`, poll only UART-quiet commands while it
    runs (`span` list = stored turns, `home status` = state/reason; both are
    state/counter formatting and issue no TMC bus traffic)
  - success  = the axis's stored turns changed (span store is written only on
               a successful double-home)
  - failure  = turns unchanged by timeout, or `home status` shows fault /
               a non-empty reason, or wr_fail/mism counters grew during the
               run (the todo/68 UART-write signature)
  - on failure: capture `scan`, `status`, `stats`, `home status`, `home log`,
               `diag`, `version` and stop (exit 2)
  - rd_fail growth alone is logged as a warning (known marginal TMC UART)
    but the loop continues

Raw console output goes to --log with wall-clock timestamps; parsed events go
to stderr and to the log with a ">>" marker. Serial reconnects on USB glitch.
"""

import argparse
import re
import sys
import time

try:
    import serial
    from serial.serialutil import SerialException
except ImportError as exc:
    sys.exit("pyserial is required: %s" % exc)

AXES = [0, 1, 2, 3]
SPAN_RE = re.compile(r"span tmc(\d)@\d turns=(\d+)")
FAULT_RE = re.compile(r"state=fault")
REASON_RE = re.compile(r"reason=(\S+)")
STATS_RE = re.compile(
    r"tmc(\d)@\d:.*rd_ok=(\d+).*rd_fail=(\d+).*wr=(\d+).*wr_ok=(\d+)"
    r".*wr_fail=(\d+).*mism=(\d+)")
TURNS_TIMEOUT_S = 300.0   # a 35-turn double-home takes ~112-119 s; margin
POLL_S = 5.0              # span-list poll interval during a run
HS_POLL_S = 30.0          # home-status + stats poll interval during a run


class Harness:
    def __init__(self, port, logpath):
        self.port = port
        self.fh = open(logpath, "w")
        self.ser = self.open_port()

    def open_port(self):
        for attempt in range(5):
            try:
                ser = serial.Serial(self.port, 115200, timeout=0.2)
                time.sleep(0.3)
                ser.reset_input_buffer()
                return ser
            except (SerialException, OSError) as exc:
                self.event(f"serial open failed ({exc}); retry "
                           f"{attempt + 1}/5")
                time.sleep(3.0)
        raise SerialException("cannot open %s" % self.port)

    def ensure_port(self):
        try:
            self.ser.in_waiting  # touch the port
        except (SerialException, OSError, ValueError):
            self.event("serial port lost; reopening")
            self.ser = self.open_port()
            self.ser.write(b"\n")  # re-arm the console
            time.sleep(0.3)
            try:
                self.ser.read(65536)
            except (SerialException, OSError):
                pass

    def log(self, tag, line):
        ts = time.time()
        stamp = time.strftime("%H:%M:%S", time.localtime(ts))
        frac = "%03d" % ((ts % 1) * 1000)
        self.fh.write(f"[{stamp}.{frac}] {tag} {line}\n")
        self.fh.flush()

    def event(self, msg):
        self.log("EVT", msg)
        print(time.strftime("%H:%M:%S") + " >> " + msg,
              file=sys.stderr, flush=True)

    def drain(self, expect=None, deadline=None):
        """Read serial until `expect` substring seen or deadline passed.

        `raw` accumulates every byte for expect-matching and return value;
        `buf` holds only the not-yet-newline-terminated tail so complete
        lines are logged exactly once."""
        raw = ""
        buf = ""
        while True:
            self.ensure_port()
            try:
                chunk = self.ser.read(65536)
            except (SerialException, OSError) as exc:
                self.event(f"read failed ({exc}); reopening")
                self.ser = self.open_port()
                continue
            if chunk:
                decoded = chunk.decode(errors="replace")
                raw += decoded
                buf += decoded
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    self.log("FLY", line)
                if expect is not None and expect in raw:
                    break
            else:
                if expect is None:
                    break
                if deadline is not None and time.time() > deadline:
                    break
                time.sleep(0.02)
        if buf.strip():
            self.log("FLY", buf)
        return raw

    def send(self, cmd, expect=None, settle=1.0, deadline=None):
        self.ensure_port()
        self.log("CMD", cmd)
        try:
            self.ser.write((cmd + "\n").encode())
        except (SerialException, OSError) as exc:
            self.event(f"write failed ({exc}); reopening")
            self.ser = self.open_port()
            self.ser.write((cmd + "\n").encode())
        if deadline is None:
            deadline = time.time() + settle
        return self.drain(expect=expect, deadline=deadline)

    def send_burst(self, cmds, settle=1.5):
        for c in cmds:
            self.log("CMD", c)
            try:
                self.ser.write((c + "\n").encode())
            except (SerialException, OSError):
                pass
            time.sleep(0.15)
        time.sleep(settle)
        return self.drain(deadline=time.time() + 0.5)

    def close(self):
        try:
            self.fh.close()
        except OSError:
            pass


def parse_span_turns(text):
    return {int(m.group(1)): int(m.group(2))
            for m in SPAN_RE.finditer(text)}


def parse_stats(text):
    out = {}
    for m in STATS_RE.finditer(text):
        out[int(m.group(1))] = dict(
            rd_ok=int(m.group(2)), rd_fail=int(m.group(3)),
            wr=int(m.group(4)), wr_ok=int(m.group(5)),
            wr_fail=int(m.group(6)), mism=int(m.group(7)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/cu.usbmodem11343101")
    ap.add_argument("--turns", type=int, default=35,
                    help="turns cap per double-home (bench default 35)")
    ap.add_argument("--loops", type=int, default=1000,
                    help="full AX0..AX3 rounds before giving up")
    ap.add_argument("--log", default="doc/bench/todo68_span_loop.log")
    args = ap.parse_args()

    h = Harness(args.port, args.log)
    h.send("version", expect="version")
    base_stats = parse_stats(h.send("stats", expect="tmc3@"))
    h.send("home status")
    h.event(f"baseline stats: {base_stats}")

    turn_prev = parse_span_turns(h.send("span", expect="tmc3@"))
    h.event(f"baseline stored turns: {turn_prev}")

    loop = 0
    try:
        while loop < args.loops:
            loop += 1
            for axis in AXES:
                elapsed0 = time.time()
                pre = parse_stats(
                    h.send(f"stats {axis}", expect=f"tmc{axis}@"))
                h.event(f"round {loop} AX{axis}: start double-home "
                        f"({args.turns} turns cap)")
                r = h.send(f"span run {axis} {args.turns}", expect="span:")
                if "span: rejected" in r:
                    # A run may already be in flight (e.g. after a serial
                    # glitch lost its start line). Wait for any stored span
                    # to change instead of stacking runs.
                    h.event(f"round {loop} AX{axis}: REJECTED; waiting for "
                            "any in-flight double-home to settle")
                    wait_end = time.time() + TURNS_TIMEOUT_S
                    while time.time() < wait_end:
                        time.sleep(POLL_S)
                        cur = parse_span_turns(
                            h.send("span", expect="tmc3@"))
                        if any(cur.get(a) != turn_prev.get(a) for a in AXES):
                            turn_prev.update(cur)
                            h.event("in-flight double-home settled")
                            break
                    continue
                if "span: start" not in r:
                    h.event(f"round {loop} AX{axis}: no start confirmation, "
                            "pause 30 s")
                    time.sleep(30.0)
                    continue

                deadline = time.time() + TURNS_TIMEOUT_S
                last_hs = 0.0
                outcome = None
                now = {}
                while time.time() < deadline:
                    time.sleep(POLL_S)
                    now = parse_span_turns(h.send("span", expect=f"tmc{axis}@"))
                    if now.get(axis) != turn_prev.get(axis):
                        outcome = "ok"
                        break
                    if time.time() - last_hs >= HS_POLL_S:
                        last_hs = time.time()
                        hs = h.send("home status")
                        st = parse_stats(
                            h.send(f"stats {axis}", expect=f"tmc{axis}@"))
                        p, c = pre.get(axis, {}), st.get(axis, {})
                        if c and p:
                            if c["wr_fail"] > p["wr_fail"]:
                                h.event(f"round {loop} AX{axis}: wr_fail "
                                        f"grew {p['wr_fail']} -> "
                                        f"{c['wr_fail']} during run "
                                        "(UART write signature)")
                                outcome = "wr_fail"
                                break
                            if c["mism"] > p["mism"]:
                                h.event(f"round {loop} AX{axis}: mism grew "
                                        f"{p['mism']} -> {c['mism']} "
                                        "during run")
                                outcome = "mism"
                                break
                            if c["rd_fail"] > p["rd_fail"]:
                                h.event(f"round {loop} AX{axis}: rd_fail "
                                        f"grew {p['rd_fail']} -> "
                                        f"{c['rd_fail']} (warning, "
                                        "continuing)")
                        if FAULT_RE.search(hs):
                            h.event(f"round {loop} AX{axis}: home status "
                                    "fault during run")
                            outcome = "fault"
                            break
                        m = REASON_RE.search(hs)
                        if m:
                            h.event(f"round {loop} AX{axis}: reason="
                                    f"{m.group(1)} during run")
                            outcome = "reason"
                            break
                if outcome is None:
                    outcome = "timeout"

                dur = time.time() - elapsed0
                if outcome == "ok":
                    turn_prev[axis] = now.get(axis)
                    h.event(f"round {loop} AX{axis}: OK in {dur:.1f} s, "
                            f"turns now {turn_prev[axis]}")
                else:
                    h.event(f"round {loop} AX{axis}: FAILED ({outcome}) "
                            f"after {dur:.1f} s — capturing evidence")
                    hs = h.send("home status")
                    h.event(f"home status: {hs.strip()}")
                    h.send_burst(["scan", "status", "stats", "home log",
                                  "diag", "version"])
                    st = parse_stats(
                        h.send(f"stats {axis}", expect=f"tmc{axis}@"))
                    h.event(f"final stats AX{axis}: {st.get(axis)}")
                    h.fh.write(f"[SUMMARY] round {loop} AX{axis} {outcome} "
                               f"after {dur:.1f}s at "
                               f"{time.strftime('%Y-%m-%d %H:%M:%S')}\n")
                    h.fh.flush()
                    h.close()
                    sys.exit(2)
        h.event(f"completed {loop} rounds without fault — stopping")
    finally:
        h.close()
    sys.exit(0)


if __name__ == "__main__":
    main()