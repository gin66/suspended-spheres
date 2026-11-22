#!/usr/bin/env python3
"""One-axis bench test: ramp screen plus sine.

DEPRECATED 2026-11-22. The firmware now uses a true-mm home backoff,
microstep-aware steps/mm and a 10 s hold at the stop; this script still
halves the old 6400/C backoff and uses the old c50/c30/c100 geometry. Use
tools/bench_cosine_test.py for the 4-ustep cosine envelope and doc/bench/
for the current axis records. Do not run this script against the current
firmware.

Ramp: home, 300 mm down at the reference v/a, 500 mm down/up at the sweep
v/a, home; delta = accept - 310 mm. Sine: from the upper crest at the
sine_amp, one cycle per sine_periods entry, then home; delta = accept - 10 mm.
The ramp is the harsher test (full a while accelerating to v, plus the
acceleration step); the sine is the requirement. The load travels one drum
circumference C per motor turn on the doubled drive, so steps/mm = 3200 / C. The console's `home` backoff argument still uses
6400 / C (twice the load travel); this script passes half the intended
millimetres so the physical backoff is `--backoff-mm`.

Abort if the second home needs more than 1 m more or less travel than the
known 310 mm (10 mm backoff + 300 mm net down). Every event is appended to
the JSONL log while the sequence runs.
"""

import argparse
import datetime as dt
import json
import math
import os
import re
import sys
import time

import serial

AXES = {
    0: {"name": "c50", "circ_mm": 50.0, "up_sign": -1, "stroke_mm": 500.0},
    1: {"name": "c30", "circ_mm": 30.0, "up_sign": +1, "stroke_mm": 300.0},
    2: {"name": "c100", "circ_mm": 100.0, "up_sign": -1, "stroke_mm": 2000.0},
}

STEPS_PER_TURN = 3200
REFERENCE_MM = 300.0
SWEEP_MM = 500.0
HOME_START_MA = 300
HOME_SPEED_HZ = 2000
HOME_SGTHRS = 90
HOME_ACCEL_HZ2 = 64000
HOME_HOLD_MS = 500
HOME_PRE_DOWN_MM = 30.0
HOME_SETTLE_MM = 20.0


class Console:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.2, exclusive=True)
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def send(self, line):
        self.ser.write((line + "\r\n").encode())
        self.ser.flush()

    def lines(self, seconds=0.5):
        deadline = time.time() + seconds
        out = []
        while time.time() < deadline:
            raw = self.ser.readline()
            if not raw:
                continue
            text = raw.decode(errors="replace").strip()
            if text:
                out.append(text)
        return out

    def command(self, line, seconds=0.8):
        self.send(line)
        return self.lines(seconds)

    def close(self):
        self.ser.close()


def parse_status(lines, axis):
    for line in reversed(lines):
        if not line.startswith("tmc%d@" % axis):
            continue
        fields = {}
        for token in line.split():
            if "=" in token:
                key, value = token.split("=", 1)
                fields[key] = value
        return {"raw": line, **fields}
    return None


def expected_ms(steps, hz, accel_hz2):
    if steps <= 0 or hz <= 0 or accel_hz2 <= 0:
        return 0.0
    if hz * hz / accel_hz2 >= steps:
        return 2000.0 * math.sqrt(steps / accel_hz2)
    return 1000.0 * (steps / hz + hz / accel_hz2)


class Recorder:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.file = open(path, "a", encoding="utf-8")

    def event(self, kind, **fields):
        row = {
            "ts": dt.datetime.now().isoformat(timespec="milliseconds"),
            "event": kind,
            **fields,
        }
        self.file.write(json.dumps(row) + "\n")
        self.file.flush()
        print(json.dumps(row))
        return row

    def close(self):
        self.file.close()


def wait_standstill(con, axis, expected_s, timeout_s):
    # STST is also 1 when a move spaces its steps > ~26 ms, so wait
    # the planned duration first and only then accept STST as completion.
    start = time.time()
    time.sleep(expected_s + 0.5)
    last = None
    while time.time() - start < timeout_s:
        status = parse_status(con.command("status %d" % axis, 0.5), axis)
        if status:
            last = status
            if status.get("stst") == "1":
                return status, (time.time() - start) * 1000.0
        time.sleep(0.1)
    return last, (time.time() - start) * 1000.0


def home_axis(con, rec, axis, args, label):
    up_sign = AXES[axis]["up_sign"]
    circ = AXES[axis]["circ_mm"]
    backoff_arg = max(1, int(round(args.backoff_mm / 2.0)))
    cmd = "home %d %d %d %d %d %d %d %d %d" % (
        axis, HOME_START_MA, HOME_SPEED_HZ, HOME_SGTHRS, HOME_ACCEL_HZ2,
        HOME_HOLD_MS, up_sign, backoff_arg, int(circ))
    rec.event("home_start", label=label, axis=axis, command=cmd,
              backoff_mm=args.backoff_mm, backoff_arg_mm=backoff_arg)
    replies = con.command(cmd, 1.0)
    rec.event("home_reply", label=label, lines=replies)
    if any("rejected" in line for line in replies):
        raise RuntimeError("home rejected: %s" % replies)

    accept = None
    ok_steps = None
    state = None
    start = time.time()
    while time.time() - start < args.home_timeout:
        for line in con.command("home status", 0.4):
            rec.event("home_line", label=label, text=line)
            match = re.search(r"state=(\w+)", line)
            if match:
                state = match.group(1)
            match = re.search(r"accept .*travel=(-?\d+)", line)
            if match:
                accept = int(match.group(1))
            match = re.search(r"ok home_steps=(-?\d+)", line)
            if match:
                ok_steps = int(match.group(1))
            if "FAULT" in line or "cancelled" in line:
                raise RuntimeError("home failed: %s" % line)
        if state in ("idle", "fault") and ok_steps is not None:
            break
        time.sleep(0.4)
    if accept is None or ok_steps is None:
        raise RuntimeError("home did not report accept/ok (state=%s)" % state)
    rec.event("home_done", label=label, axis=axis, accept_travel_steps=accept,
              home_steps=ok_steps, state=state)
    return accept, ok_steps


def run_sine(con, rec, axis, args, amp_mm, period_ms, circ_mm, up_sign):
    cmd = "sine %d %d %d %d %d %d" % (
        axis, round(amp_mm), round(period_ms), round(circ_mm), up_sign,
        args.sine_cycles)
    rec.event("sine_start", axis=axis, command=cmd, amp_mm=amp_mm,
              period_ms=period_ms, cycles=args.sine_cycles)
    reply = con.command(cmd, 0.8)
    rec.event("sine_reply", axis=axis, period_ms=period_ms, lines=reply)
    if any("rejected" in line or "sine: fault" in line for line in reply):
        raise RuntimeError("sine rejected: %s" % reply)
    limit = period_ms * args.sine_cycles / 1000.0 + 12.0
    start = time.time()
    done = False
    while time.time() - start < limit:
        for line in con.lines(0.4):
            rec.event("sine_line", axis=axis, period_ms=period_ms, text=line)
            if "sine: done" in line:
                done = True
            if "sine: fault" in line:
                raise RuntimeError("sine fault: %s" % line)
        if done:
            break
    status = parse_status(con.command("status %d" % axis, 0.5), axis)
    rec.event("sine_done", axis=axis, period_ms=period_ms,
              measured_ms=round((time.time() - start) * 1000.0, 1),
              status_after=status)
    if not done:
        raise RuntimeError("sine did not finish in %.1f s" % limit)
    if status and (status.get("ola") == "1" or status.get("olb") == "1"):
        raise RuntimeError("open load after sine: %s" % status)


def move(con, rec, axis, name, direction, distance_mm, v_mm_s, a_mm_s2, spm):
    steps = int(round(distance_mm * spm))
    hz = int(round(v_mm_s * spm))
    accel = int(round(a_mm_s2 * 1000.0 * spm))
    expect = expected_ms(steps, hz, accel)
    before = parse_status(con.command("status %d" % axis, 0.5), axis)
    rec.event("move_start", name=name, axis=axis, direction=direction,
              distance_mm=distance_mm, steps=steps, hz=hz, accel=accel,
              v_mm_s=v_mm_s, a_mm_s2=a_mm_s2,
              expected_ms=round(expect, 1), status_before=before)
    con.command("accel %d %d" % (axis, accel), 0.4)
    reply = con.command("move %d %d %d" % (axis, direction * steps, hz), 0.6)
    rec.event("move_reply", name=name, lines=reply)
    if any(word in " ".join(reply) for word in ("bad", "disabled", "not ready")):
        raise RuntimeError("move rejected: %s" % reply)
    status, elapsed = wait_standstill(con, axis, expect / 1000.0,
                                     expect / 1000.0 + 10.0)
    rec.event("move_done", name=name, axis=axis, measured_ms=round(elapsed, 1),
              expected_ms=round(expect, 1), status_after=status)
    if status is None:
        raise RuntimeError("no status after move")
    if status.get("ola") == "1" or status.get("olb") == "1":
        raise RuntimeError("open load after %s: %s" % (name, status))
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/cu.usbmodem1134201")
    parser.add_argument("--axis", type=int, required=True, choices=sorted(AXES))
    parser.add_argument("--v", type=float, default=0.5, help="m/s, 0.01..0.5")
    parser.add_argument("--a", type=float, default=1.0, help="m/s^2, 0.1..g/3")
    parser.add_argument("--ref-v", type=float, default=0.01, help="m/s, 300 mm segment")
    parser.add_argument("--ref-a", type=float, default=0.1, help="m/s^2, 300 mm segment")
    parser.add_argument("--pre-down-v", type=float, default=0.05,
                        help="m/s, full-stroke pre-down (never the fast sweep speed)")
    parser.add_argument("--pre-down-a", type=float, default=0.5,
                        help="m/s^2, full-stroke pre-down")
    parser.add_argument("--pre-down-mm", type=float, default=None,
                        help="pre-down distance; default is the full stroke, 0 skips it")
    parser.add_argument("--sine-amp", type=float, default=1000.0,
                        help="peak mm below the upper crest (p-p is 2x); 0 skips")
    parser.add_argument("--sine-periods", default="4000,3500,3000,2500,2000",
                        help="comma-separated sine periods, ms")
    parser.add_argument("--sine-cycles", type=int, default=1)
    parser.add_argument("--backoff-mm", type=float, default=30.0,
                        help="physical mm below the stop after home")
    parser.add_argument("--span-turns", type=int, default=0,
                        help="measured endstop-to-endstop rotations; 0 leaves the console value")
    parser.add_argument("--home-timeout", type=float, default=180.0)
    parser.add_argument("--log-dir", default="doc/bench/axis_test")
    args = parser.parse_args()

    if not 0.01 <= args.v <= 0.5:
        parser.error("--v must be 0.01..0.5 m/s")
    if not 0.1 <= args.a <= 9.81 / 3.0:
        parser.error("--a must be 0.1..%.3f m/s^2 (g/3)" % (9.81 / 3.0))
    if args.a > 9.81 / 4.0:
        print("warning: --a above g/4 (%.3f m/s^2)" % (9.81 / 4.0))
    if not 0.005 <= args.pre_down_v <= 0.2:
        parser.error("--pre-down-v must be 0.005..0.2 m/s")
    if not 0.1 <= args.pre_down_a <= 1.0:
        parser.error("--pre-down-a must be 0.1..1.0 m/s^2")
    if args.pre_down_mm is not None and args.pre_down_mm < 0:
        parser.error("--pre-down-mm must be >= 0")

    axis = args.axis
    geom = AXES[axis]
    spm = STEPS_PER_TURN / geom["circ_mm"]
    down = -geom["up_sign"]
    now = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    log_path = os.path.join(
        args.log_dir,
        "%s_ax%d_%s_v%03d_a%04d.jsonl" % (
            now, axis, geom["name"], round(args.v * 1000), round(args.a * 1000)))
    rec = Recorder(log_path)
    rec.event("run", axis=axis, geometry=geom, steps_per_mm=spm,
              v_mm_s=args.v * 1000, a_mm_s2=args.a, ref_v_mm_s=args.ref_v * 1000,
              ref_a_mm_s2=args.ref_a, span_turns=args.span_turns,
              log=os.path.abspath(log_path))

    con = Console(args.port)
    try:
        rec.event("enable", lines=con.command("enable %d 1" % axis, 0.5))
        if args.span_turns > 0:
            rec.event("span", turns=args.span_turns,
                      lines=con.command(
                          "span %d %d" % (axis, args.span_turns), 0.5))
        # Lower the weight over the full stroke before the first home so the
        # first search starts from a repeatable bottom position. Keep this
        # slow: the fast sweep speed can lose synchronism and leave the
        # position unknown. The weight keeps the thread in tension; the lower
        # endpoint is free, not a stop. Pass 0 when already at the bottom.
        pre_down_mm = (geom["stroke_mm"] if args.pre_down_mm is None
                       else args.pre_down_mm)
        if pre_down_mm > 0:
            move(con, rec, axis, "pre_down", down, pre_down_mm,
                 args.pre_down_v * 1000.0, args.pre_down_a, spm)
        else:
            rec.event("pre_down", skipped=True)
        home_axis(con, rec, axis, args, "initial")

        move(con, rec, axis, "down_300mm", down, REFERENCE_MM,
             args.ref_v * 1000.0, args.ref_a, spm)
        move(con, rec, axis, "down_500mm", down, SWEEP_MM,
             args.v * 1000.0, args.a, spm)
        move(con, rec, axis, "up_500mm", geom["up_sign"], SWEEP_MM,
             args.v * 1000.0, args.a, spm)

        accept, home_steps = home_axis(con, rec, axis, args, "ramp_final")
        expected = int(round((args.backoff_mm + REFERENCE_MM) * spm))
        # The firmware pre-downs 30 mm before every search; remove that known
        # excursion so the delta still means "where the motion left the axis".
        pre_steps = int(round(HOME_PRE_DOWN_MM * spm))
        up_travel = accept - pre_steps
        delta_mm = (up_travel - expected) / spm
        rec.event("delta", label="ramp", axis=axis,
                  accept_travel_steps=accept, pre_down_steps=pre_steps,
                  up_travel_steps=up_travel,
                  expected_travel_steps=expected, delta_mm=round(delta_mm, 2),
                  home_steps=home_steps, abort=abs(delta_mm) > 1000.0)
        if abs(delta_mm) > 1000.0:
            raise RuntimeError("ramp home delta %.1f mm exceeds 1 m" % delta_mm)

        if args.sine_amp > 0:
            # Centre the sine at mid-stroke: the upper crest is mid - amp,
            # so the swept range is [mid - amp, mid + amp], not the home.
            top_mm = geom["stroke_mm"] / 2.0 - args.sine_amp - args.backoff_mm
            move(con, rec, axis, "to_sine_crest", down, top_mm,
                 args.v * 1000.0, args.a, spm)
            periods = [int(p) for p in args.sine_periods.split(",") if p]
            for period_ms in periods:
                run_sine(con, rec, axis, args, args.sine_amp, period_ms,
                         geom["circ_mm"], geom["up_sign"])
            accept, home_steps = home_axis(con, rec, axis, args, "sine_final")
            expected = int(round((args.backoff_mm + top_mm) * spm))
            up_travel = accept - pre_steps
            delta_mm = (up_travel - expected) / spm
            rec.event("delta", label="sine", axis=axis,
                      accept_travel_steps=accept, pre_down_steps=pre_steps,
                      up_travel_steps=up_travel,
                      expected_travel_steps=expected,
                      delta_mm=round(delta_mm, 2), home_steps=home_steps,
                      abort=abs(delta_mm) > 1000.0)
            if abs(delta_mm) > 1000.0:
                raise RuntimeError(
                    "sine home delta %.1f mm exceeds 1 m" % delta_mm)
    except Exception as exc:
        rec.event("abort", axis=axis, error=str(exc))
        con.close()
        rec.close()
        raise
    con.close()
    rec.close()
    print("ok: log %s" % log_path)


if __name__ == "__main__":
    sys.exit(main())
