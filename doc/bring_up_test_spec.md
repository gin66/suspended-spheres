# Incremental bring-up test specification

Purpose: prove the implementation in **gated steps**, one new variable per
gate. Do not start the next gate until every checkbox in the current one
passes. A gate that fails is fixed and re-run from its first step; do not
"carry on and see".

This is the bench counterpart to the host tests. Payload and ID layouts are
owned by `Fly_Micro4_addressing.md` §4 and `motion_streaming_whitepaper.md`
§4.5; this file does not repeat them. All lengths are SI.

Record for every session: date, git commit, panel and node firmware versions
(`SERVICE → SYSTEM`, node `query`), board serials/UUIDs, CAN captures, and a
pass/fail per gate. Keep raw serial logs on the bench host; commit only the
note and CSV (see `doc/bench/tmc2209/README.md`).

---

## 0. Equipment and common setup

| Item | Requirement |
|------|-------------|
| Nodes | 1 for gates 1–3, 4–8 for gate 4, **5 real + a CAN emulator** for gate 5; 30 real only for the pre-acceptance gate 5R |
| Panel | Waveshare 7", `esp32can` release build or `esp32can_bench` |
| CAN | classic 2.0B, 1 Mbit/s, 11-bit IDs only |
| Termination | 120 Ω at the panel end (CAN jumper) and at the last Fly (J3 inserted); **all other Fly J3 open** |
| Supply | current-limited bench supply, E-stop or main switch within reach |
| Logic | every motion starts with the travel clear and the E-stop ready |
| Tools | bench USB serial for Fly and panel, a PC USB-CAN analyzer/sender (listen-only for gates 2–4, sender for gate 5), a stopwatch |

**Wiring rule:** panel and Fly CANH/CANL are a single bus, not a star. The two
120 Ω ends are the panel and the last node; a bus with only one termination
may pass at room temperature and fail later, so verify before gate 2.

**Safety rule:** the hardwired power removal is the only safety function
(`FR-MOT-011`). A CAN STOP is operational. Keep hands clear during homing and
the stress run.

---

## Gate 0 — host gate (no hardware)

```sh
cmake -S tests -B build
cmake --build build -j
./build/motion_core_tests
./build/pattern_check patterns/golden_sine.anim.json
cmake -S esp32gui/host -B esp32gui/host/build
cmake --build esp32gui/host/build
./esp32gui/host/build/esp32gui_host esp32gui/host/png
```

- [ ] `motion_core_tests` reports **206 tests pass** (includes S1–S17, SYS1,
      R6-G3, I/P/B groups).
- [ ] `pattern_check` exits 0 and the report has `violations: []`.
- [ ] the UI host run prints `layout audit: clean`; review
      `output_config.png` for the `drum circ. mm` row.
- [ ] optional: `./wasm/build.sh && ./tests/wasm_parity.sh`.

Pass proves the pure cores: ID map, HBP2 parse, send-ahead tag binding,
miss report, drift correction, config migration. It does not prove a driver,
CAN, or mechanics.

---

## Gate 1 — one Fly on USB, no CAN

Goal: the motor side works in isolation. One axis at a time.

1. Flash the app (`pio run -d rp2040 -t upload`, or the Katapult env), open
   the USB serial console.
2. `help`; `status`; `scan` (expect four TMC UART addresses answered);
   `read 0` (expected init values, no `mism` growth); `stats 0`.
3. For axis 0: `enable 0 1`; `move 0 3200 2000`; `enable 0 0`.
4. Repeat the move on axes 1, 2, 3. Then `run 0 2000 1` for 2 s; `stop 0`.
5. `diag`; `monitor 0 1 2000` (SG_RESULT/PWM/current).
6. `home 0`; watch the upper stop, the one-turn backoff and the stop.

- [ ] `scan` sees all four drivers; `stats` shows no IFCNT mismatch growth.
- [ ] each axis moves the expected direction; 3200 microsteps is one drum turn
      at 1/16 (40 mm drum).
- [ ] `run`/`stop` behaves; no unexpected DIAG.
- [ ] `home 0` completes (search, backoff, settle) without a false stall and
      leaves the axis usable.

Stop if any axis is silent, runs backwards, or loses the UART. Fix wiring or
`micro`/`mode` before gate 2.

---

## Gate 2 — two nodes on CAN, discovery only

Goal: the ID map and the addressing handshake, with no motion.

1. Wire the panel (or a USB-CAN adapter) and two Fly boards; fit both ends'
   termination. Start CAN at 1 Mbit/s (`canon` on the panel, or the adapter).
2. Send `ASK` (type 11, board 0). Both boards answer `DISC` (type 8) with
   their UUID; they may collide on the shared DISC ID, so repeat the ask.
3. `ASSIGN` board 0 and board 1 (type 10, board = new ID, payload = UUID +
   two zero bytes). Read each Fly's serial `status`: the RAM board ID is set.
4. Confirm an assigned board no longer answers `ASK`; send `re-identify`
   (type 4, board 31, action `0x7F`) and confirm it answers again.
5. `VERSION_REQ` to board 31 (payload zeros); both assigned boards answer
   `VERSION_RSP` with a `1 ms × (board mod 10)` stagger.

- [ ] both boards get distinct IDs; `status` matches on each.
- [ ] assigned boards are silent on `ASK`; re-identify brings them back.
- [ ] both version responses arrive, in distinct slots.
- [ ] no CAN error frames; the analyzer decodes bit 10 = 1 only for motion
      (none here) and control fields as expected.

Do not proceed if addressing is ambiguous or the bus shows errors.

---

## Gate 3 — panel and one Fly, first show

Goal: the panel drives one board through POSMAP, DRUM, send-ahead and a short
take. This is the first motion over CAN.

1. Panel `TEST & CONFIG`: grid **10 × 12**; leave drum at `default`.
2. Commission the one board; assign grid positions 0–3 to its axes 0–3.
   Confirm the panel sends POSMAP and DRUM (CAN capture, type 6).
3. `SHOW`: load `golden_sine.hbp`; `PLAY`. Watch balls 0–3 only; the other
   116 positions have no owner.
4. Capture the first two windows on the analyzer. Confirm:
   - type-0 frames for window W arrive about **1 s before** the type-2 sync
     for W;
   - the sync carries the window start `T` and is sent about 20 ms before `T`;
   - each motion ID has bit 10 = 1 and the low 3 bits = `W & 7`.
5. Watch for type-9 `MISS` frames (one per 8 windows). With no loss the
   flags byte is 0.
6. Exercise `PAUSE` (stops on a window boundary), `RESUME`, `STOP` (the panel
   confirms idle), and `CYCLE` (only enabled when the take is loopable).

- [ ] the four balls follow the take; no node fault in the panel log.
- [ ] frames precede their sync by ≈1 s; the sync is on time.
- [ ] the node reports a non-zero `buffer_depth` before `T` (status/log).
- [ ] `MISS` frames appear every 8 windows with flag 0.
- [ ] pause/resume has no position jump; stop is confirmed; cycle behaves.

If the node faults with `SYNC_LOST`/`UNDERRUN`, the send-ahead or the tag
binding is wrong: capture the window and check the ID tag before changing
anything.

---

## Gate 4 — small grid (4–8 nodes), faults and drift

Goal: multi-node filtering, bus load, the miss/resend path and a long take.

1. Commission 4 nodes; map 16 positions; play the golden take. All owned
   balls move; unowned frames are ignored.
2. Panel `SERVICE → CAN SCOPE` and `can`: confirm the load is inside the
   §4.6 budget and error counters stay flat.
3. Fault injection: with the show running, unplug one node's CAN for under a
   second and reconnect it. Expect a `MISS` report with a clear bit, a panel
   resend while the window is still unsynced, and recovery. A loss that
   cannot be repaired before `T` must stop the show safely.
4. Drift: play `sine_60s.hbp`. No underrun; health temperatures logged;
   the master-time error stays inside the §4.9 budget.

- [ ] all owned positions move; no unowned motion.
- [ ] load and error counters inside budget.
- [ ] a missed frame is reported and resent; an unrecoverable loss stops the
      show with a clear fault.
- [ ] 60 s take completes without a fault.

---

## Gate 5 — scaled status and fault path (5 real + CAN emulator)

30 physical boards are not a development gate. Broadcast movement only needs
a handful of real nodes; the remaining boards only contribute status/faults,
which a CAN-sender can emulate. Real topology and safety paths are covered
here; the real 30-board run is the pre-acceptance gate 5R.

Rig: 5 real Fly boards (board IDs 0–4) with mapped positions, plus a PC
USB-CAN sender emulating boards 5–29 at 1 Mbit/s.

The emulator must:

- answer `VERSION_REQ` (type 12, board 31) with `VERSION_RSP` (type 13) for
  each emulated board;
- send `STATUS` (type 3) and `HEALTH` (type 14) at 1 Hz with a
  `33 ms × board` phase offset, using the bit-10 control IDs — this is the
  same cadence as a real node;
- optionally answer `DISC`/`ASK` and accept `ASSIGN` with synthetic UUIDs
  (or the panel config pre-loads the emulated rows);
- **never send motion** — movement is broadcast, and only the real nodes
  act on it;
- inject on demand: one board `FAULT` / `fault_flags != 0`, one board's
  heartbeats stopped (offline), then restore.

1. Commission the 5 real boards and start the emulator. The panel shows 30
   boards and capacity 120.
2. Play a take mapped to the 5 real boards. Only their balls move; emulated
   positions are unmapped and ignored; no node fault.
3. Check the bus: 30 status+health at 1 Hz plus the motion stream, inside
   §4.6; the 5 real nodes report **zero** CAN errors (`can`, node `stats`).
4. Inject an emulated-board fault: the panel reports it and stops the show
   (any known board fault is a show fault). Stop one emulated board's
   heartbeats: the panel reports it offline; restart it.
5. Inject a fault on a real node: the show stops; clear and recover.
6. Safety: disconnect CAN (bus-off) → nodes stop and the panel holds;
   remove power with the E-stop → all motion stops; attempt a panel OTA
   while a show runs → refused.

- [ ] panel sees 30 boards / 120 positions; only real mapped balls move.
- [ ] bus load and the real nodes' error counters are clean.
- [ ] emulated fault/offline are reported; a real-node fault stops the show.
- [ ] bus-off, E-stop and OTA-while-playing behave as specified.

### Pre-acceptance gate 5R — real 30 nodes

Repeat gate 5 with 30 real boards and no emulator. This proves the physical
topology and the wiring/termination at scale; it is the acceptance run, not a
development gate.

---

## Gate 6 — calibration, stress and updates

Goal: the mechanical reference and the update path.

1. Span reference: home to the upper stop, run down/up endstop-to-endstop
   twice, record the spans. Compare them; display the rotations once the
   panel report exists.
2. Drum: set the global circumference; confirm a commanded 1 mm move is
   ≈1 mm (step count times the calibrated step size).
3. Stress: run the procedure in `tmc2209_characterization.md` §15. Record
   the stop delta and the lost steps.
4. Updates: panel OTA from SD (`panelota`); node upgrade via `flash`/`jump`;
   a bad image must roll back; a show is refused during an update.

- [ ] the two span runs agree within the recorded tolerance.
- [ ] the drum-corrected 1 mm move matches the measurement.
- [ ] the 1 h stress meets the acceptance limit set from the data.
- [ ] OTA/upgrade/rollback work; updates are refused during a show.

---

## Gate 7 — robustness and regression

1. Reboot the panel mid-show: it re-identifies and re-commissions; a rebooted
   node rejoins.
2. Remove the SD card during a show: it stops cleanly. Load an invalid or
   wrong-grid HBP: it is refused before motion.
3. Re-run gate 0 after any firmware change.

- [ ] panel reboot and node reboot recover without manual board IDs.
- [ ] invalid files are refused; the show never starts on a bad take.
- [ ] the host gate still passes.

---

## Sign-off table

| Gate | Date | Commit | Firmware | Result | Notes / logs |
|------|------|--------|----------|--------|--------------|
| 0 | | | | | |
| 1 | | | | | |
| 2 | | | | | |
| 3 | | | | | |
| 4 | | | | | |
| 5 | | | | | |
| 5R (pre-acceptance, 30 real) | | | | | |
| 6 | | | | | |
| 7 | | | | | |

A gate is **pass** only when every checkbox above it is ticked and the raw
captures are attached to the session record.
