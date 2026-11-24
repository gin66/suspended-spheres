#!/usr/bin/env python3
"""Up/down noise comparison for one axis.

Homes to the upper stop, then for each (microsteps, chopper) config runs a
constant-speed traverse down and back up over most of the measured stroke.
The physical speed and distance are identical for every config, so the
chopper and step-rate noise are what change.  The axis is left at the
30 mm top reference between configs.
"""
import argparse
import datetime as dt
import json
import os
import re
import sys
import time

from bench_cosine_test import (AXES, BACKOFF_MM, Console, HOME_STEP_HZ, Log,
                               PORT, home, parse_status, set_chopper)


def read_pos(con, axis):
    con.drain(0.05)
    con.send("pos %d" % axis)
    end = time.time() + 1.0
    while time.time() < end:
        line = con.line()
        m = re.search(r"pos %d = (-?\d+)" % axis, line or "")
        if m:
            return int(m.group(1))
    return None


def wait_stop(con, axis, expected_s, timeout_s):
    # ola/olb can be set at standstill on this rig; use stst only.
    time.sleep(expected_s + 0.3)
    end = time.time() + timeout_s
    while time.time() < end:
        con.send("status %d" % axis)
        st = parse_status(con.line(), axis)
        if st and st.get("stst") == "1":
            return st
        time.sleep(0.1)
    return None


def move_timed(con, log, axis, mm, hz, accel, spm, timeout_s):
    steps = int(round(mm * spm))
    expected_s = abs(steps) / float(hz) + hz / float(accel)
    t0 = time.time()
    con.send("accel %d %d" % (axis, accel))
    con.drain(0.1)
    con.send("move %d %d %d" % (axis, steps, hz))
    log.event("move_start", axis=axis, mm=mm, steps=steps, hz=hz,
              accel=accel, expected_s=round(expected_s, 2))
    st = wait_stop(con, axis, expected_s, timeout_s)
    elapsed = time.time() - t0
    pos = read_pos(con, axis)
    log.event("move_done", axis=axis, mm=mm, measured_s=round(elapsed, 2),
              expected_s=round(expected_s, 2), pos=pos, status=st)
    if st is None:
        raise RuntimeError("move did not stop in %.1f s" % timeout_s)
    return pos


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--axis", type=int, required=True, choices=sorted(AXES))
    ap.add_argument("--configs", default="4:stealth,4:spread,16:spread",
                    help="micro:mode list")
    ap.add_argument("--speed-mm-s", type=float, default=50.0)
    ap.add_argument("--accel-mm-s2", type=float, default=0.2)
    ap.add_argument("--bottom-margin-mm", type=float, default=80.0)
    ap.add_argument("--travel-mm", type=float, default=0.0,
                    help="override the traverse distance")
    ap.add_argument("--run-ma", type=int, default=0)
    ap.add_argument("--one-way", action="store_true",
                    help="down only; no return move")
    ap.add_argument("--home-once", action="store_true",
                    help="home only before the first config")
    ap.add_argument("--move-timeout-s", type=float, default=120.0)
    ap.add_argument("--pause-s", type=float, default=0.0,
                    help="pause between configs")
    ap.add_argument("--log-dir",
                    default="doc/bench/axis_test/2026-11-23-24v-4ustep-noise")
    args = ap.parse_args()

    axis = args.axis
    g = dict(AXES[axis])
    if args.run_ma:
        g["ma"] = args.run_ma
    C = g["C"]
    L_mm = g["L"] * 1000.0
    if args.travel_mm > 0:
        travel_mm = args.travel_mm
    else:
        travel_mm = L_mm - BACKOFF_MM - args.bottom_margin_mm
    if travel_mm <= 0 or travel_mm > L_mm - BACKOFF_MM - 20.0:
        ap.error("travel %.1f mm is outside the measured stroke" % travel_mm)
    configs = []
    for item in args.configs.split(","):
        micro, mode = item.split(":")
        configs.append((int(micro), mode))
    total_mm = travel_mm * (len(configs) if args.one_way else 1)
    if BACKOFF_MM + total_mm + 20.0 > L_mm:
        ap.error("%.1f mm of one-way travel is outside the stroke" % total_mm)

    now = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    path = os.path.join(args.log_dir,
                        "%s_ax%d_%s.jsonl" % (now, axis, g["name"]))
    log = Log(path)
    log.event("run", axis=axis, geom=g, travel_mm=round(travel_mm, 2),
              speed_mm_s=args.speed_mm_s, accel_mm_s2=args.accel_mm_s2,
              configs=configs, one_way=args.one_way,
              home_once=args.home_once, total_mm=round(total_mm, 2))

    con = Console(PORT)
    try:
        con.send("quiet on")
        con.drain(0.2)
        con.send("cur %d %d" % (axis, g["ma"]))
        con.drain(0.2)
        con.send("span %d %d" % (axis, g["span"]))
        con.drain(0.2)
        con.send("enable %d 1" % axis)
        con.drain(0.2)
        for index, (micro, mode) in enumerate(configs):
            spm = 200.0 * micro / C
            hz = max(1, int(round(args.speed_mm_s * spm)))
            accel = max(1, int(round(args.accel_mm_s2 * 1000.0 * spm)))
            backoff_steps = int(round(BACKOFF_MM * spm))
            g["micro"] = micro
            home_wall = (g["span"] + 2) * 200.0 / HOME_STEP_HZ + 90.0

            con.send("micro %d %d 1" % (axis, micro))
            con.drain(0.2)
            accept = None
            if index == 0 or not args.home_once:
                accept, ok, src, fault = home(con, log, axis, g,
                                              backoff_steps, home_wall, 1)
                if fault:
                    raise RuntimeError("home fault: %s" % fault)
                pos = read_pos(con, axis)
                if ok != -backoff_steps or pos != -backoff_steps:
                    raise RuntimeError("home mismatch: ok=%s pos=%s want %d"
                                       % (ok, pos, -backoff_steps))
            chopper = set_chopper(con, axis, mode)
            pos_before = read_pos(con, axis)

            log.event("config_start", index=index, micro=micro, mode=mode,
                      spm=spm, hz=hz, accel=accel, accept=accept,
                      pos_before=pos_before,
                      stealth=(chopper or {}).get("stealth"))
            print("CONFIG axis=%d micro=%d mode=%s speed=%.1f mm/s "
                  "travel=%.1f mm%s" % (axis, micro, mode, args.speed_mm_s,
                                        travel_mm,
                                        " down-only" if args.one_way else ""),
                  flush=True)
            down_pos = move_timed(con, log, axis, -travel_mm, hz, accel,
                                  spm, args.move_timeout_s)
            if down_pos != pos_before - int(round(travel_mm * spm)):
                raise RuntimeError("down position %s from %s"
                                   % (down_pos, pos_before))
            up_pos = None
            if not args.one_way:
                up_pos = move_timed(con, log, axis, travel_mm, hz, accel,
                                    spm, args.move_timeout_s)
                if up_pos != pos_before:
                    raise RuntimeError("up position %s" % up_pos)
            log.event("config_done", index=index, micro=micro, mode=mode,
                      pos_before=pos_before, down_pos=down_pos,
                      up_pos=up_pos)
            if args.pause_s > 0 and index < len(configs) - 1:
                time.sleep(args.pause_s)
    finally:
        con.close()
        log.close()
    print("ok: %s" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
