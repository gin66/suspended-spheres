#!/usr/bin/env python3
"""One-axis cosine envelope test, fixed microstep.

Every test starts with its own home at the test microstep, verifies the
absolute position (pos == -backoff), moves to the cosine's upper crest, runs
the cosine, then homes again to measure the endpoint.  The microstep is set
once and never changed during the run.

Geometry: the load travels C per motor turn on the doubled drive, so
steps/mm = 200 * microsteps / C.  The home backoff, pre-down, settle and the
cosine circ_mm are all true millimetres.

The home internally uses StealthChop for StallGuard and then restores
SpreadCycle.  --mode spread runs the cosine in the production motion mode;
--mode stealth re-applies StealthChop after each home for comparison.
Aborts: firmware cosine fault, CS_ACTUAL < IRUN, StealthChop PWM_SCALE >= 250,
or over-temperature.  PWM_SCALE is ignored in SpreadCycle (it is a
StealthChop regulator value).  ola/olb are logged only because they can be
stale/false while moving.  The check-home delta is the lost-step detector;
the cosine wall time is checked against cycles*period.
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

PORT = "/dev/cu.usbmodem1134201"

AXES = {
    0: {"name": "c30", "C": 30.0, "L": 1.4835, "ma": 300, "span": 99},
    1: {"name": "c50", "C": 50.0, "L": 1.6057, "ma": 300, "span": 65},
    2: {"name": "c80", "C": 80.0, "L": 1.7662, "ma": 300, "span": 45},
}

HOME_STEP_HZ = 125.0
HOME_STEP_ACCEL = 4000.0
HOME_SG = 90
HOME_SETTLE_MS = 10000
BACKOFF_MM = 30.0
MOVE_MM_S = 50.0
MOVE_ACCEL = 0.2
SHORT_WINDOW = 0.15


class Console:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.2, exclusive=True)
        time.sleep(0.3)
        self.s.reset_input_buffer()

    def send(self, line):
        self.s.write((line + "\r\n").encode())
        self.s.flush()

    def line(self):
        raw = self.s.readline()
        return raw.decode(errors="replace").strip() if raw else None

    def drain(self, seconds):
        out = []
        end = time.time() + seconds
        while time.time() < end:
            t = self.line()
            if t:
                out.append(t)
        return out

    def close(self):
        self.s.close()


class Log:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.path = path
        self.f = open(path, "w")

    def event(self, kind, **fields):
        row = {"ts": dt.datetime.now().isoformat(timespec="milliseconds"),
               "event": kind, **fields}
        self.f.write(json.dumps(row) + "\n")
        self.f.flush()
        if kind not in ("home_line", "sine_line"):
            print(json.dumps(row), flush=True)

    def close(self):
        self.f.close()


def parse_status(line, axis):
    if not line or not line.startswith("tmc%d@" % axis):
        return None
    fields = {}
    for tok in line.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            fields[k] = v
    return fields


def wait_standstill(con, axis, expected_s, timeout_s):
    time.sleep(expected_s + 0.3)
    end = time.time() + timeout_s
    while time.time() < end:
        con.send("status %d" % axis)
        line = con.line()
        st = parse_status(line, axis)
        if st and st.get("stst") == "1" and st.get("ola") != "1" \
                and st.get("olb") != "1":
            return st
        time.sleep(0.1)
    return None


def set_chopper(con, axis, mode, attempts=6):
    """Apply a chopper mode; `ok` means the GCONF readback matched."""
    for _ in range(attempts):
        con.drain(0.05)
        con.send("mode %d %s" % (axis, mode))
        end = time.time() + 0.6
        reply = None
        while time.time() < end:
            line = con.line()
            if not line:
                continue
            if line == "ok":
                reply = "ok"
                break
            if "FAILED" in line:
                reply = "FAILED"
                break
        if reply != "ok":
            continue
        st = None
        con.send("status %d" % axis)
        end = time.time() + 0.8
        while time.time() < end:
            st = parse_status(con.line(), axis)
            if st:
                break
        return st or {}
    raise RuntimeError("chopper %s write not confirmed on axis %d"
                       % (mode, axis))


def home(con, log, axis, g, backoff_steps, wall_s, direction=1):
    hz = max(1, int(round(HOME_STEP_HZ * g["micro"])))
    accel = max(1, int(round(HOME_STEP_ACCEL * g["micro"])))
    cmd = "home %d %d %d %d %d %d %d %d %d" % (
        axis, g["ma"], hz, HOME_SG, accel, HOME_SETTLE_MS,
        direction, int(BACKOFF_MM), int(g["C"]))
    log.event("home_start", axis=axis, cmd=cmd, direction=direction)
    con.send(cmd)
    accept = ok = None
    src = None
    fault = None
    end = time.time() + wall_s
    while time.time() < end:
        line = con.line()
        if line is None:
            continue
        if "home:" in line:
            log.event("home_line", axis=axis, text=line)
        m = re.search(r"accept .*travel=(-?\d+)", line)
        if m:
            accept = int(m.group(1))
        m = re.search(r"accept .*src=(\w+)", line)
        if m:
            src = m.group(1)
        m = re.search(r"ok home_steps=(-?\d+)", line)
        if m:
            ok = int(m.group(1))
        if "FAULT" in line or "rejected" in line:
            fault = line
        if ok is not None or fault:
            break
    log.event("home_done", axis=axis, accept=accept, home_steps=ok,
              src=src, fault=fault)
    return accept, ok, src, fault


def position(con, axis):
    con.send("pos %d" % axis)
    line = con.line()
    m = re.search(r"pos %d = (-?\d+)" % axis, line or "")
    return int(m.group(1)) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--axis", type=int, required=True, choices=sorted(AXES))
    ap.add_argument("--micro", type=int, default=4)
    ap.add_argument("--periods", default="4000,3500,3000,2500,2000")
    ap.add_argument("--amps", default="200,300,400,500,600,690,815")
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--mode", choices=("spread", "stealth"), default="spread")
    ap.add_argument("--run-ma", type=int, default=0,
                    help="override run/hold current")
    ap.add_argument("--settle", type=float, default=10.0,
                    help="seconds after a home for the pendulum to settle")
    ap.add_argument("--delta-limit", type=float, default=30.0,
                    help="mm; include the axis' top run-on")
    ap.add_argument("--stop-on-fail", action="store_true",
                    help="stop this axis at the first failed period")
    ap.add_argument("--measure-span", action="store_true",
                    help="double-home only: measure N and L, then exit")
    ap.add_argument("--span-cap", type=int, default=0,
                    help="home cap in turns for --measure-span")
    ap.add_argument("--log-dir",
                    default="doc/bench/axis_test/2026-11-22-4ustep-cosine")
    args = ap.parse_args()

    axis = args.axis
    g = dict(AXES[axis])
    g["micro"] = args.micro
    if args.run_ma:
        g["ma"] = args.run_ma
    if args.measure_span:
        if args.span_cap <= 0:
            ap.error("--measure-span needs a positive --span-cap")
        g["span"] = args.span_cap
    elif g["span"] <= 0:
        ap.error("AXES span is not measured; run --measure-span first")
    C = g["C"]
    L_mm = g["L"] * 1000.0
    spm = 200.0 * args.micro / C
    backoff_steps = int(round(BACKOFF_MM * spm))
    pre_steps = int(round(30.0 * spm))
    short_mm = 30.0 + BACKOFF_MM
    home_wall = (g["span"] + 2) * 200.0 / HOME_STEP_HZ + 90.0
    now = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    tag = "%s_span" % g["name"] if args.measure_span else g["name"]
    path = os.path.join(args.log_dir,
                        "%s_ax%d_%s_m%d.jsonl" % (now, axis, tag,
                                                  args.micro))
    log = Log(path)
    log.event("run", axis=axis, geom=g, micro=args.micro, spm=spm,
              mode=args.mode, settle=args.settle,
              backoff_steps=backoff_steps, pre_steps=pre_steps,
              home_wall=home_wall)

    con = Console(PORT)
    results = []
    try:
        con.send("quiet on")
        con.drain(0.2)
        con.send("micro %d %d 1" % (axis, args.micro))
        con.drain(0.2)
        con.send("cur %d %d" % (axis, g["ma"]))
        con.drain(0.2)
        con.send("mode %d %s" % (axis, args.mode))
        con.drain(0.2)
        con.send("span %d %d" % (axis, g["span"]))
        con.drain(0.2)
        con.send("enable %d 1" % axis)
        con.drain(0.2)

        if args.measure_span:
            log.event("span_start", axis=axis, C=C, cap=g["span"])

            def span_home(direction):
                accept, ok, src, fault = home(con, log, axis, g,
                                              backoff_steps, home_wall,
                                              direction)
                if fault:
                    raise RuntimeError("span home %+d fault: %s"
                                       % (direction, fault))
                pos = position(con, axis)
                if pos is None:
                    raise RuntimeError("span home %+d: no position"
                                       % direction)
                if abs(ok) != backoff_steps or abs(pos) != backoff_steps:
                    raise RuntimeError("span home %+d: ok=%s pos=%s want %d"
                                       % (direction, ok, pos, backoff_steps))
                n = accept / (200.0 * args.micro)
                l_mm = n * C / 2.0
                log.event("span_home", direction=direction, accept=accept,
                          ok=ok, src=src, pos=pos, N=round(n, 6),
                          L_mm=round(l_mm, 3))
                return n, l_mm

            span_home(1)
            n1, l1 = span_home(-1)
            n2, l2 = span_home(1)
            log.event("span_result", N1=round(n1, 6), L1_mm=round(l1, 3),
                      N2=round(n2, 6), L2_mm=round(l2, 3))
            print("SPAN axis=%d C=%.2f N1=%.4f L1=%.2f mm "
                  "N2=%.4f L2=%.2f mm"
                  % (axis, C, n1, l1, n2, l2), flush=True)
            return 0

        periods = [int(p) for p in args.periods.split(",") if p]
        amps = [float(a) for a in args.amps.split(",") if a]
        short_steps = short_mm * spm

        def settle():
            if args.settle > 0:
                time.sleep(args.settle)

        def apply_mode():
            # The home restores SpreadCycle; re-apply the test chopper.
            set_chopper(con, axis, args.mode)

        def start_home_checked():
            # The axis is at top + BACKOFF_MM before every test.  A valid
            # start home is therefore the short 30 mm pre-down + 30 mm back.
            # A false top (known on AX2 at 4 ustep) accepts too early; retry.
            for attempt in range(4):
                accept, ok, src, fault = home(con, log, axis, g,
                                              backoff_steps, home_wall)
                if fault:
                    raise RuntimeError("start home fault: %s" % fault)
                pos = position(con, axis)
                if pos != -backoff_steps or ok != -backoff_steps:
                    log.event("start_home_bad_pos", attempt=attempt,
                              pos=pos, home_steps=ok)
                    continue
                if abs(accept - short_steps) <= max(40.0,
                                                     0.15 * short_steps):
                    settle()
                    apply_mode()
                    return
                log.event("start_home_not_short", attempt=attempt,
                          accept=accept, expected=round(short_steps, 1),
                          src=src)
            raise RuntimeError("no valid short start home")

        # Reference home: establishes top + BACKOFF_MM once.  Every test then
        # starts with start_home_checked().
        ref_accept, ref_ok, ref_src, ref_fault = home(
            con, log, axis, g, backoff_steps, home_wall)
        if ref_fault:
            raise RuntimeError("reference home fault: %s" % ref_fault)
        ref_pos = position(con, axis)
        log.event("reference_home", accept=ref_accept, home_steps=ref_ok,
                   src=ref_src, pos=ref_pos)
        if ref_pos != -backoff_steps:
            raise RuntimeError("reference home pos %s != -%d"
                               % (ref_pos, backoff_steps))
        settle()

        stop_now = False
        for period_ms in periods:
            if stop_now:
                break
            for amp_mm in amps:
                crest_mm = L_mm / 2.0 - amp_mm
                expected_accept = (crest_mm + BACKOFF_MM) * spm

                log.event("test_start", axis=axis, amp_mm=amp_mm,
                          period_ms=period_ms, crest_mm=round(crest_mm, 2))
                start_home_checked()

                steps = -int(round((crest_mm - BACKOFF_MM) * spm))
                hz = max(1, int(round(MOVE_MM_S * spm)))
                accel = max(1, int(round(MOVE_ACCEL * 1000.0 * spm)))
                con.send("accel %d %d" % (axis, accel))
                con.drain(0.1)
                con.send("move %d %d %d" % (axis, steps, hz))
                expect_s = abs(steps) / float(hz) + hz / float(accel)
                st = wait_standstill(con, axis, expect_s, expect_s + 15.0)
                if st is None:
                    raise RuntimeError("move did not stand still")
                log.event("move_done", axis=axis, steps=steps, hz=hz,
                          accel=accel, status=st)

                cmd = "cosine %d %d %d %d 1 %d" % (
                    axis, int(round(amp_mm)), period_ms, int(g["C"]),
                    args.cycles)
                con.send(cmd)
                t_cos = time.time()
                log.event("cosine_start", axis=axis, cmd=cmd)
                wall = args.cycles * period_ms / 1000.0 + 20.0
                end = time.time() + wall
                done = False
                sfault = None
                abort = None
                min_cs = None
                max_pwm = 0
                open_load = False
                stall_ticks = 0
                over_ticks = 0
                next_status = time.time() + 0.2
                while time.time() < end:
                    line = con.line()
                    if line:
                        log.event("sine_line", axis=axis, text=line)
                        if "sine: done" in line:
                            done = True
                        if "sine: fault" in line:
                            sfault = line
                        if done or sfault:
                            break
                    if time.time() >= next_status:
                        next_status = time.time() + 0.2
                        con.send("status %d" % axis)
                        # status is read-only and allowed while the cosine runs
                        st = None
                        t0 = time.time()
                        while time.time() - t0 < 0.12:
                            sl = con.line()
                            if sl is None:
                                continue
                            if sl.startswith("tmc%d@" % axis):
                                st = parse_status(sl, axis)
                                break
                        if st:
                            moving = st.get("stst") == "0"
                            try:
                                cs_a, cs_i = [int(x) for x in
                                              st.get("cs", "0/0").split("/")]
                                pwm = int(st.get("pwm", "0/0").split("/")[0])
                            except ValueError:
                                cs_a = cs_i = 0
                                pwm = 0
                            if min_cs is None or (cs_i and cs_a < min_cs[0]):
                                min_cs = (cs_a, cs_i)
                            max_pwm = max(max_pwm, pwm)
                            if st.get("ola") == "1" or st.get("olb") == "1":
                                open_load = True
                            stealth = st.get("stealth") == "1"
                            voltage_limit = stealth and pwm >= 250
                            if moving and ((cs_i and cs_a < cs_i) or
                                           voltage_limit):
                                stall_ticks += 1
                            else:
                                stall_ticks = 0
                            if st.get("otpw") == "1" or st.get("ot") == "1":
                                over_ticks += 1
                            else:
                                over_ticks = 0
                            if over_ticks >= 2:
                                abort = "overtemperature"
                                break
                            if moving and "STALL" in sl:
                                stall_ticks += 1
                            if stall_ticks >= 2:
                                abort = ("limit cs=%d/%d pwm=%d stealth=%d"
                                         % (cs_a, cs_i, pwm, stealth))
                                break
                            # ola/olb are not reliable while moving on this
                            # rig (measured stale/false); record only.
                if abort:
                    sfault = abort
                    con.send("cosine stop")
                    con.drain(0.3)
                    log.event("cosine_abort", axis=axis, reason=abort,
                              min_cs=min_cs, max_pwm=max_pwm,
                              open_load=open_load)
                    settle()
                if sfault or not done:
                    con.send("stop %d" % axis)
                    con.drain(0.2)
                    wait_standstill(con, axis, 0.3, 5.0)
                    settle()
                measured_s = time.time() - t_cos
                expected_s = args.cycles * period_ms / 1000.0
                log.event("cosine_done", axis=axis, done=done, fault=sfault,
                          measured_s=round(measured_s, 3),
                          expected_s=expected_s,
                          time_delta_s=round(measured_s - expected_s, 3),
                          min_cs=min_cs, max_pwm=max_pwm,
                          open_load=open_load)

                accept, ok, src, hfault = home(con, log, axis, g,
                                               backoff_steps, home_wall)
                if hfault:
                    raise RuntimeError("check home fault: %s" % hfault)
                settle()
                delta_mm = (accept - pre_steps) / spm - crest_mm
                passed = (done and not sfault and
                          abs(delta_mm) <= args.delta_limit)
                row = {"axis": axis, "amp_mm": amp_mm,
                       "period_ms": period_ms,
                       "crest_mm": round(crest_mm, 2),
                       "accept": accept,
                       "src": src,
                       "delta_mm": round(delta_mm, 2),
                       "pass": passed}
                log.event("test_result", **row)
                results.append(row)
                print("RESULT %s" % json.dumps(row), flush=True)
                if args.stop_on_fail and not passed:
                    stop_now = True
                    break

        out = os.path.join(args.log_dir, "summary_ax%d_m%d.csv"
                           % (axis, args.micro))
        with open(out, "w") as f:
            f.write("axis,amp_mm,period_ms,crest_mm,accept,src,delta_mm,pass\n")
            for r in results:
                f.write("%d,%g,%d,%.2f,%s,%s,%.2f,%s\n"
                        % (r["axis"], r["amp_mm"], r["period_ms"],
                           r["crest_mm"], r["accept"], r["src"],
                           r["delta_mm"], r["pass"]))
        log.event("summary", path=os.path.abspath(out), n=len(results))
    finally:
        con.close()
        log.close()
    print("ok: %s" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
