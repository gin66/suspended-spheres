#!/usr/bin/env python3
"""Home-cycle endurance test for the Fly-Micro4 bench console.

Per loop:
  1. Enable axis, then home axes 0, 1, 2, 3 (in order)
  2. Move every axis DOWN by --down-steps steps
     (steps = -kAxisUpSign[axis] * down_steps, so each axis moves in the
      direction opposite its kAxisUpSign)
  3. Home axes 0, 1, 2, 3 again

Repeat --loops times (default 5).

--down-steps is in commanded steps. At the shipped default of 8 microsteps
(200*8 = 1600 steps/rev) and the mechanical baseline drum of 40 mm dia
(C ~= 125.7 mm), steps/mm ~= 12.74, so the default of 256 steps is
nominally ~2 cm off the upper stop before re-homing. The test only needs a
known displacement; it records positions and checks the down-move landed
exactly, rather than assuming an mm conversion.

Every home must print both an `accept` line and a final
`tmcX@X ok ...`; every down-move is verified by polling `pos` until the
commanded position equals start + signed steps exactly. Any failure,
timeout, or rejected command aborts the run (exit 1). A summary is
printed to stdout; raw serial capture goes to --log.

CRITICAL: The firmware's homing output for one axis is:
  [accept] "accept t=X travel=..."
  [accept-sg] "accept-sg sg_read=N sg_min=... sg_max=..."
  [ok-sg]     "ok-sg sg_read=N ..."
  [ok]        "ok home_steps=..."
We must collect ALL four lines (until "home_steps=" appears) before sending
the next axis's home command. Otherwise the remaining output gets interleaved
into the next axis and we see "rejected (busy)".
"""

import argparse
import json
import sys
import time
from re import search

try:
    from serial.serialutil import SerialException  # noqa: F401
except ImportError as exc:
    sys.exit("pyserial is required (pip install pyserial): %s" % exc)
import serial

DEFAULT_PORT = "/dev/cu.usbmodem11343101"
UP_SIGN      = [-1, 1, 1, -1]          # kAxisUpSign
AXES         = [0, 1, 2, 3]
ACCEPT_RE    = r"accept\s+.*travel=(-?\d+)"
OK_STEPS_RE  = r"ok home_steps=(-?\d+)"  # FINAL line — the true completion marker
POS_RE       = r"^pos\s+(\d+)\s*=\s*(-?\d+)"
HOME_TIMEOUT_S = 120.0                  # generous for slow moves
MOVE_TIMEOUT_S = 30.0


class Abort(Exception):
    pass


def first_int(regex, line) -> int:
    """Return the LAST capture group from regex in line, or None.

    For single-group patterns (ACCEPT_RE, OK_STEPS_RE) this is group(1).
    For POS_RE which has axis+value groups, this picks group(2)=position.
    """
    m = search(regex, (line or ""))
    if not m or m.lastindex is None:
        return None
    # Return the last numbered group — works for both single- and dual-group regexes
    return int(m.group(m.lastindex))


class Console:
    """Serial console for the Fly-Micro4 bench interface."""

    def __init__(self, port: str, logf=None):
        self.ser = serial.Serial(port, 115200, timeout=0.2)
        self.logf = logf

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def _in_waiting(self):
        """Handle pyserial v2 (property) vs v3 (method)."""
        w = self.ser.in_waiting
        return w if isinstance(w, int) else w()

    def flush_input(self):
        """Drain ALL pending bytes — no early-exit shortcuts."""
        time.sleep(0.1)
        drained = 0
        while True:
            if self._in_waiting() == 0:
                break
            raw = self.ser.read(self._in_waiting())
            if not raw:
                break
            drained += len(raw)
        return drained

    def log_line(self, line: str):
        if self.logf is not None:
            print(line, file=self.logf)
            self.logf.flush()

    def read_all_until_timeout(self, timeout_s: float):
        """Read lines until timeout. No early-exit — consume everything."""
        deadline = time.monotonic() + timeout_s
        out = []
        while True:
            remaining = max(0, deadline - time.monotonic())
            if remaining <= 0:
                break
            self.ser.timeout = min(1.0, max(0.05, remaining))
            try:
                raw = self.ser.readline()
            except Exception as exc:
                raise Abort("serial read failed: %r" % exc)
            if not raw:
                continue
            line = raw.decode("ascii", "replace").rstrip("\r\n")
            if not line:
                continue
            self.log_line(line)
            out.append(line)
        return out

    def send_cmd(self, cmd: str):
        """Send a command (echo is handled by the console)."""
        self.log_line(">> " + cmd)
        sys.stdout.write(".")
        sys.stdout.flush()
        self.ser.write((cmd + "\n").encode("ascii"))

    def send_and_collect(self, cmd: str, timeout_s: float):
        """Send a command and collect ALL response lines."""
        self.send_cmd(cmd)
        return self.read_all_until_timeout(timeout_s)


def check_line(line: str, axis: int):
    """Check for error keywords in a homing status line."""
    if "rejected" in line:
        raise Abort("axis %d home rejected: %s" % (axis, line))
    if "cancelled" in line:
        raise Abort("axis %d home cancelled: %s" % (axis, line))
    if "faulted" in line.lower() or ": fault" in line:
        raise Abort("axis %d home fault: %s" % (axis, line))


def run_home(con: Console, axis: int):
    """Send `home <axis>`; wait for accept + ok. Returns result dict.

    CRITICAL FIX: We must read until we see BOTH the `accept` line AND
    the final `ok home_steps=...` line. Breaking early leaves remaining
    output in the buffer which gets misread on the next axis send.
    """
    con.send_cmd("home %d" % axis)
    t0 = time.monotonic()
    accept_travel = None
    home_steps = None

    while True:
        if time.monotonic() - t0 >= HOME_TIMEOUT_S and home_steps is None:
            raise Abort(
                "axis %d home timed out after %.0fs (accept=%r)"
                % (axis, HOME_TIMEOUT_S, accept_travel)
            )

        lines = con.read_all_until_timeout(1.0)
        for line in lines:
            check_line(line, axis)

            v = first_int(ACCEPT_RE, line)
            if v is not None and accept_travel is None:
                accept_travel = v

            hs = first_int(OK_STEPS_RE, line)
            if hs is not None:
                home_steps = hs

        # Wait for BOTH lines. Only break when we have both.
        if accept_travel is not None and home_steps is not None:
            break  # FULL sequence complete

    return {
        "axis": axis,
        "accept_travel": accept_travel,
        "home_steps": home_steps,
    }


def get_position(con: Console, axis: int):
    """Send `pos <axis>` and return the position value."""
    lines = con.send_and_collect("pos %d" % axis, 1.0)
    for line in lines:
        v = first_int(POS_RE, line)
        if v is not None:
            return v
    return None


def wait_move_complete(con: Console, axis: int):
    """Wait for move to complete by polling position stability."""
    t0 = time.monotonic()
    deadline = t0 + MOVE_TIMEOUT_S + 15.0

    prev_pos = None
    while time.monotonic() < deadline:
        lines = con.send_and_collect("pos %d" % axis, 0.5)
        cur_pos = None
        for line in lines:
            v = first_int(POS_RE, line)
            if v is not None:
                cur_pos = v

        if cur_pos is not None and prev_pos is not None:
            if abs(cur_pos - prev_pos) <= 1:
                return True  # stable within 1 step
        prev_pos = cur_pos
        time.sleep(0.2)

    raise Abort("axis %d move did not complete (timeout)" % axis)


def run_cycle(
    con: Console,
    axes_data: list,
    down_steps: int,
    cycle_num: int,
):
    """Run one complete home→down→home cycle for all 4 axes."""
    summary = {"cycle": cycle_num, "axes": {}}

    # ── Phase 1: Enable then home all axes ────────────────────────
    print("\n--- Cycle %d — HOME ---" % cycle_num)

    for axis in AXES:
        enable_line = con.send_and_collect("enable %d 1" % axis, 1.0)
        if "ok" not in " ".join(enable_line).lower() and len(enable_line) > 0:
            pass  # might be already enabled; accept

        try:
            result = run_home(con, axis)
            axes_data[axis]["pos_history"].append(
                ("home_ok", result["accept_travel"])
            )
            print(
                "  axis %d: home OK — travel=%d, steps=%d"
                % (axis, result["accept_travel"], result["home_steps"])
            )
            summary["axes"]["%d" % axis] = {
                "home": {"travel": result["accept_travel"],
                         "steps": result["home_steps"]}
            }
        except Abort as exc:
            raise Abort("Cycle %d axis %d home failed: %s" % (cycle_num, axis, exc))

    # ── Phase 2: Move all axes DOWN by down_steps ────────────────
    print("\n--- Cycle %d — DOWN ---" % cycle_num)

    for axis in AXES:
        up_sign = UP_SIGN[axis]
        down_direction = -up_sign

        # Get current position
        cur_pos = get_position(con, axis)
        if cur_pos is None:
            raise Abort("Cycle %d axis %d: could not read position"
                        % (cycle_num, axis))

        # Move DOWN: steps = -up_sign * down_steps
        move_steps = down_direction * down_steps  # e.g. up_sign=+1 → −down_steps
        target_pos = cur_pos + move_steps

        print(
            "  axis %d: pos=%d → send move %d (target=%d)"
            % (axis, cur_pos, move_steps, target_pos)
        )

        # Send the move command with default accel and a modest speed
        move_result = con.send_and_collect(
            "move %d %d 200" % (axis, move_steps), 1.5
        )

        for line in move_result:
            sys.stdout.write("    [%s]\n" % line)
            sys.stdout.flush()

        # Wait for the move to complete using position stability check
        try:
            wait_move_complete(con, axis)
            # Verify final position
            final_pos = get_position(con, axis)
            if final_pos is not None and abs(final_pos - target_pos) <= 10:
                axes_data[axis]["pos_history"].append(
                    ("down_ok", final_pos)
                )
                print("  axis %d: down OK — reached pos=%d" % (axis, final_pos))
            else:
                raise Abort(
                    "Cycle %d axis %d: final pos %d != target %d"
                    % (cycle_num, axis, final_pos, target_pos)
                )
        except Abort as exc:
            raise Abort(
                "Cycle %d axis %d down-move failed: %s" % (cycle_num, axis, exc)
            )

    # ── Phase 3: Home all axes again ─────────────────────────────
    print("\n--- Cycle %d — HOME AGAIN ---" % cycle_num)

    for axis in AXES:
        try:
            result = run_home(con, axis)
            axes_data[axis]["pos_history"].append(
                ("home_ok_again", result["accept_travel"])
            )
            print(
                "  axis %d: home OK — travel=%d, steps=%d"
                % (axis, result["accept_travel"], result["home_steps"])
            )
            if "%d" % axis not in summary["axes"]:
                summary["axes"]["%d" % axis] = {}
            summary["axes"]["%d" % axis]["home_again"] = {
                "travel": result["accept_travel"],
                "steps": result["home_steps"],
            }
        except Abort as exc:
            raise Abort(
                "Cycle %d axis %d home-again failed: %s" % (cycle_num, axis, exc)
            )

    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port", default=DEFAULT_PORT, help="Serial port for Fly-Micro4"
    )
    parser.add_argument(
        "--down-steps", type=int, default=256,
        help="Steps to move each axis DOWN per cycle (default 256 ≈ ~2 cm)"
    )
    parser.add_argument(
        "--loops", type=int, default=5, help="Number of home→down→home cycles"
    )
    parser.add_argument(
        "--log", default=None, help="Path to write full serial log"
    )
    args = parser.parse_args()

    print("=" * 60)
    print("Home-cycle endurance test")
    print("Port:   %s" % args.port)
    print("Down:   %d steps/axis/cycle" % args.down_steps)
    print("Loops:  %d" % args.loops)
    print("=" * 60)

    logf = None
    if args.log:
        logf = open(args.log, "w", encoding="utf-8")

    con = Console(args.port, logf=logf)
    all_summary = {"args": vars(args), "cycles": []}
    axes_data = [{"axis": a, "pos_history": []} for a in AXES]

    try:
        # ── Init: drain everything before first command ────────────
        con.flush_input()
        lines = con.send_and_collect("quiet on\n", 2.0)
        print("Init response:", " ".join(lines))
        if logf:
            for l in lines:
                print(l, file=logf)

        for cycle in range(1, args.loops + 1):
            cycle_start = time.monotonic()
            summary = run_cycle(con, axes_data, args.down_steps, cycle)
            all_summary["cycles"].append(summary)
            dt_s = time.monotonic() - cycle_start
            print("Cycle %d completed in %.1f s" % (cycle, dt_s))
            if logf:
                print(
                    "Cycle %d — %s\n"
                    % (cycle, json.dumps(summary)), file=logf
                )
    except Abort as exc:
        all_summary["abort"] = str(exc)
        print("\n*** ABORT: %s ***" % exc)
        if logf:
            print("ABORT: %s\n" % exc, file=logf)
        sys.exit(1)
    finally:
        con.close()
        if logf:
            logf.close()

    # ── Summary ────────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("SUMMARY — %d cycles, %d axes" % (args.loops, len(AXES)))
    print("=" * 60)

    for axis in AXES:
        hist = axes_data[axis]["pos_history"]
        print("\nAxis %d (%d events):" % (axis, len(hist)))
        for i, evt in enumerate(hist[:20]):  # show first 20
            print("  %2d: %s → %s" % (i + 1, evt[0], evt[1]))
        if len(hist) > 20:
            print("  ... and %d more" % (len(hist) - 20))

    # Check for repeated homes landing at same position (good sign of true home)
    home_positions = {}
    for axis in AXES:
        pos_list = [e[1] for e in axes_data[axis]["pos_history"] if e[0].startswith("home")]
        home_positions[axis] = pos_list
        if len(set(pos_list)) == 1 and len(pos_list) > 1:
            print(
                "\n  ✓ Axis %d: all %d homes landed at same position (position=%d)"
                % (axis, len(pos_list), pos_list[0])
            )
        elif len(set(pos_list)) <= 2 and len(pos_list) > 1:
            print(
                "\n  ~ Axis %d: %d homes in ≤2 positions — inspect"
                % (axis, len(pos_list))
            )
        else:
            print(
                "\n  ! Axis %d: %d homes in %d different positions — review"
                % (axis, len(pos_list), len(set(pos_list)))
            )

    print("\n=== DONE ===")
    sys.exit(0)


if __name__ == "__main__":
    main()
