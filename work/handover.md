# Handover — suspended-spheres bench session, 30 Dec 2026 (second session)

State at handover. The append-only journal `notes.md` (repo root, gitignored)
holds the full session narrative; this file is the entry point for the next
session. Read `AGENTS.md` first (build/flash/test discipline, motion-safety
rules). This session continued the 30 Dec bench day: it re-homed the axes,
ran the show three times to verify the todo/34 resend-storm fix on
v0.1.114, closed todo/34, and opened two new findings (todo/55, todo/56).

## 0. Model — the only next step is a tape

| | |
|---|---|
| What recent sessions assumed | A second coordinate system. A bottom endstop. The 2000 mm authoring scale as a stroke. Then ball travel of `C/2` per motor turn. |
| What the bench showed | Homes accept at the top stop only. A cleared axis must be pushed with `l_axis = 0`. Show counters match the node's `3200/C` millimetres. |
| What the operator corrected | One coordinate: top is 0, downward is positive, including step counts. One endstop, at the top. The authoring scale is not a stroke. |
| What stands | `doc/mechanical_analysis.md`, "Doubled drive": one payout revolution moves the load by `C`. `N` is the round trip. The one-way length is `N × C / 2`. The node constant matches that. It has not been taped. |
| Next session | One supervised move. Command a known distance on one homed axis, measure the ball, write commanded mm, steps and measured mm into that section. No other motion, playback, scale-down, or steps/mm edit. Do not cut a tag. |

Dividing `L` by `N` gives `C/2` because half the turns are the wind back up.
That figure is not a steps/mm change. `3200 / (C/2)` would command a full
round trip for one one-way length.

## 1. Bench hardware state (MOST IMPORTANT — verify before anything)

| Item | State at handover |
|------|-------------------|
| Fly board | `/dev/cu.usbmodem11343101`, USB serial console 115200. Running **v0.1.114** (build 1798634252, dirty 0). `err=261 drop=0` (err is cumulative can2040 RX-stall count — see §4c). |
| Panel board | `/dev/cu.usbmodem5C930881801`, console 115200, **disarmed by default** — arm with Enter or `enable`. Running **v0.1.113** (build 1798627866, dirty 0; its embedded fly image is still 0.1.113). `bus=55960 err=55960 txfail=0`, `tec=0 rec=0 arb=25`. |
| AX0–AX3 | **All four homed** (single `home <axis>` on the fly console this session; AX0 was already homed on v0.1.114). Homing finished `ok home_steps=1528`, `sg_fail=0`. Counters at rest now: **AX0=21922, AX1=37000, AX2=26809, AX3=5437** (end of show run 3; balls mid-stroke). Motors energized (300 mA), holding. |
| CAN bus | Healthy **now**: `st=1 tec=0 rec=0 arb=25`, `txfail=0`, `drop=0`. The big `bus`/`err` counts (~55960) are cumulative flash-window artifacts, not present degradation. Under show load the counters grow (fly RX stalls ~2%/frame, panel bus errors ~4–6%/frame) — a pre-existing bench/load characteristic, **not** a fault (see §4c). |
| Node RAM | **spanTurns empty** (`span` reports `turns=0` on all axes) — only single homes were run; a double home (HOME x2) stores the span. Sine refuses until an in-session HOME x2. Show playback does **not** need spanTurns (the panel pushes l_axis geometry and its NVS spans). |
| Panel NVS | spans stored (from the prior session's double homes): AX0 25.28, AX1 24.63, AX2 23.94, AX3 24.97 turns (C=125.7 mm, T=10, B=20 → usable L_i 1558.8 / 1518.6 / 1474.6 / 1539.4 mm; L_min = AX2 1474.6). The pre-play span gate (`pc_play_spans_complete`) reads these stored spans, so play was allowed with single homes. Panel re-pushed geometry on node boot (todo/36) → node has l_axis ranges. |
| Motor current | default 300 mA. |

**No homing or show is running at handover.** Panel show state: IDLE
(run 3 finished). All four axes are homed, so a show can play again without
re-homing — but see §5: todo/41 needs a fresh double-home (HOME x2) on all
four, and todo/56 (scale) should be decided first.

**Ball positions — correct the prior handover's inference.** The old
handover guessed AX1 mid-stroke and AX2/AX3 at the bottom from their
counters. The counters are open-loop and had lost track of the balls (they
dropped during the earlier current-off experiment). The homing search
distances this session show the real starting positions: **AX1 was at the
bottom** (search ~37k steps = full stroke), **AX2 near the top** (search
~3.7k steps), **AX3 mid-stroke** (~18k steps). All homing runs ended at a
consistent rest (counters 1469–1474, within 5 steps — the same top-stop
backoff). Verify with the search distance, not the stale counter.

## 2. Firmware / git state

- **Fly v0.1.114** = commit `70443ea` (tagged, one-to-one verified), build id
  1798634252. Contains the todo/52+53 fixes (v0.1.113) plus the todo/34
  show-group fix (v0.1.114).
- **Tags v0.1.113 and v0.1.114 are LOCAL ONLY** (origin still `5c76b57`).
  Not pushed — pushing a tag triggers the GitHub release workflow (the only
  tag publisher). Do not push without an explicit release decision.
- This session's commits (newest first):
  - `493872a` todo: open 55 (show convergence anomaly + intermittent
    FOLLOWING fault) and 56 (node steps/mm vs doubled-thread-path scale)
  - `4c2f065` todo: close 34 (CAN resend storm) — HW-confirmed on v0.1.114
    (`git mv todo/34-can-resend-storm.md done/`)
- **Closed todos** (in `done/`): **34** (this session, HW-confirmed on
  v0.1.114), plus 40, 47, 49, 51, 52, 53 (HW-confirmed on v0.1.113).
- **New open todos:** **55** (show convergence anomaly + intermittent
  FOLLOWING fault) and **56** (node steps/mm vs doubled-thread-path scale,
  factor 2). Both from this session's bench evidence.

## 3. todo/34 — resend storm: FIXED and HW-confirmed (closed)

The main item from the prior handover. Root cause (proven on the bench
30 Dec, earlier session): the node finalized the show-miss group on every
tag-0 frame, but a window carries one frame per axis, so window 0's
second-to-fourth axis finalized spuriously (single-axis masks
`01 00 00 00` etc.); each bogus MISS triggered a resend (tag-0 frames
included, which finalized again) — a self-feeding storm. The fix
(`lib/playback/src/playback.cpp`, commit `70443ea`): finalize the group only
when a tag-0 frame arrives after the group has seen tag 7 (axis wrapped
7→0) — one finalize per 8-window cycle. Host repro PM14; suite 698 green.

**This session's HW verification on v0.1.114** (panel v0.1.113; all four axes
homed in-session; show `sine_1p45m.hbp`, 120 balls / 1200 windows / 36000 ms,
4 of 120 positions active; three runs):

- Storm-era baseline (v0.1.113, same day): 166 and 348 MISS+resend pairs,
  single-axis first masks, ending `fault board 0 state 5 flags 0x20` +
  "node fault during show"; fly drop +130.
- **Run 1:** finished (41 s); exactly one `MISS board 0 group=64 ctr=64
  ff bf ff ff` + one `resend group 64 board 0` — a real single-window loss,
  reported once with its exact mask, resent once, recovered. No fault; state
  back to IDLE; all four axes moved.
- **Run 2:** one intermittent `FOLLOWING` fault at 11.6 s with **no MISS or
  resend** before it — a different failure mode, recorded as todo/55 (not the
  storm: no resends were involved).
- **Run 3:** finished; zero MISS, zero resends, no fault; all four axes moved.
- All runs: `tec/rec/arb` back to baseline (0/0/25), fly `drop=0`, panel
  `txfail=0`.

Acceptance met: every show ends with tec/rec/arb at baseline and at most one
bounded resend; the new behaviour is host-tested (PM14) and documented in the
close-out. **AX1 (the prior "show-no-move" question) moved in all three runs**
(counter 1469 → 8050 → 24017 → 37000); it did not reproduce once every axis
was freshly homed in-session with geometry re-pushed.

## 4. New findings this session (the important new content)

### 4a. Show convergence anomaly + intermittent FOLLOWING fault → todo/55

- **Run 1** (first show after homing): axes 2/3 finished at the take's
  absolute end positions (implied final 1052.8 / 213.5 mm node-mm vs take end
  1059.6 / 218.8 mm — err −6.8 / −5.3 mm). **Axis 0 finished at 1656.2 mm
  node-mm ≈ 2×take-end − seed** (2×853.4 − 57.85 = 1648.9, err 7 mm) — a
  mirror-like overshoot past the take max (1460 mm). **Axis 1 finished at
  316.1 mm, not its take end 1451.8 mm.**
- **Run 2** (seeded from run 1's deep positions): one intermittent `FOLLOWING`
  fault at 11.6 s, no MISS/resend before it, show stopped.
- **Run 3** (after run 2's fault + STOP): all four axes finished at the take's
  absolute end positions (err ≤ 7.5 mm) — including axes 0/1.
- **DIRPOL board 0 = 0 0 1 1** (axes 0/1 normal, axes 2/3 inverted) — a
  candidate differentiator between the well-behaved and misbehaving axes.
- Candidate causes: first-show seed/convergence state on axes 0/1; DIRPOL
  asymmetry; convergence timing (axis 1's gap ≈1395 mm node-mm against the
  36 s show); CAN frame loss at an unlucky moment. Fault-path candidates: B6
  stuck-adjustment safety (`lib/show_core/src/show_node.cpp` ~306) vs
  `mc_trajectory_push` failure (~393 → FOLLOWING status). The axis-internal
  MC_FAULT_JOIN/RANGE/ACCEL bits are **not** panel-visible — node-side
  instrumentation is the next step.

### 4b. Node steps/mm vs doubled-thread-path scale (factor 2) → todo/56

- Mechanism (`doc/mechanical_analysis.md`, "Thread path, wrap and the usable
  stroke"): doubled thread path, one-way stroke `L = N × C / 2` (N = spool /
  motor turns, C = 125.7 mm) → **ball travel per motor turn = C/2 = 62.85 mm.**
  Physical cross-check: measured N = 25.28 turns gives N × C = 3177 mm
  endstop-to-endstop — impossible under the 3 m ceiling / ~2 m stroke;
  N × C/2 = 1588 mm fits.
- Panel (`lib/panel_core` `pc_axis_range_0p1mm`): `l_axis = turns × C/2 −
  margins` — consistent with the doc.
- Node (`lib/motion_core`): `MC_STEPS_PER_MM_Q16 = 1668861` = **25.465
  steps/mm = 3200 / C** — assumes one turn = C (single path).
  `mc_steps_per_mm_q16_from_circumference_0p1mm` = 3200 / circ — same
  assumption; DRUM 0 → the default. The doubled path would need
  3200 / (C/2) = **50.92 steps/mm**.
- Bench 30 Dec (v0.1.114, DRUM pushed 0 0 0 0, take 1460 mm ≤ global l_min
  2000 mm → plays 1:1 as authored): finished counters land at take-end-mm ×
  25.465 (axes 2/3, ±7 mm) — the node's mm domain maps to the counter at
  25.465 steps/mm. If the mechanism is 50.92, the ball physically travels
  **half the authored mm** (counter 26809 = "1052.8 mm" node-mm = 526 mm
  physical, no slip). Homing labels are halved too (backoff "60 mm" = 1528
  steps = 30 mm physical).
- Safety: the node's range clamp uses the node-mm domain, so the ball uses
  half the physical stroke — no stroke violation observed, but the scale is
  wrong. The DRUM parameter cannot express the doubled path with the physical
  circumference (1257 → 25.465; effective payout per turn is 628).
- **This blocks a clean read of todo/41 (scale-and-track) and todo/45
  (drum-derived limits) — decide the scale before building on it.**

**Correction (same day, after the doc check).** The factor-of-two code
change is withdrawn. `N × C = 3177 mm` treats the round trip as if every
turn paid out in one direction. The document's worked example (a 2 m
stroke is `N ≈ 32` at `C = 125.7 mm`) is `C` per payout revolution, which
is the node constant. `L/N = C/2` is the average over down and back. The
v0.1.113 DOWN halt at 39441 steps is about 12.3 turns, about 1.55 m at
that rate, just inside the panel's 1.56 m stroke. That fits. It is not a
tape. todo/56 stays open for the measurement in §5 and is not a patch.

### 4c. CAN err/bus growth under show load is pre-existing (not a fault)

Fly can2040 RX stalls (`err`, ~2% of frames) and panel TWAI bus errors
(~4–6% of frames) grow during every show run — **including the storm-era
runs**, so this predates the todo/34 fix and is a bench/bus-load
characteristic, not a resend-storm residue and not present degradation
(idle counters are flat). The show's miss/resend net is the safety net for
such losses and caught run 1's loss. `drop=0` and `txfail=0` throughout.

### 4d. The take is clean — no bake artifact (a false lead, recorded)

An early mis-parse (stride-2 u16 read, which picks up p0/a0 alternately)
suggested the odd grid positions held garbage. The correct parse (frame = 8
bytes: p0 u16, v0 s16, a0 s16, j s16; window-major, `idx = window×balls +
ball`) shows **all 120 positions span 10..1460 mm** (a phase-shifted sine).
Take extent = 1460 mm ≤ global l_min 2000 mm → plays 1:1 as authored. Do not
chase a "garbage odd positions" theory — it does not exist.

## 5. Next session — the tape, then stop

1. **Serial hygiene, then the measurement.** One owner per port. This
   session used persistent bridges: `/tmp/ss_bridge.py <port> <logfile>
   <fifo>` — fly: port `/dev/cu.usbmodem11343101`, log `/tmp/ss_fly.log`,
   fifo `/tmp/ss_fly_cmd`; panel: port `/dev/cu.usbmodem5C930881801`, log
   `/tmp/ss_panel.log`, fifo `/tmp/ss_p_cmd`. Send a command with
   `/tmp/sscmd.sh <fifo> <cmd>`. The bridges (PIDs 80010 fly, 80011 panel)
   may still be running — kill them (or reuse them) before opening the
   ports another way; concurrent opens fail with "device reports
   readiness…". Scripts are scratch — re-create as needed.
2. **Tape the payout.** One homed axis, supervised, inside the stored
   stroke. Command a distance the console already expresses in its
   current millimetres. Measure the ball. Write commanded mm, steps and
   measured mm into `doc/mechanical_analysis.md`, "Doubled drive". If the
   ball moved about `C` per motor turn, the rate stands. If it moved
   about `C/2`, record that and stop. Do not change
   `MC_STEPS_PER_MM_Q16` in the same session as the measurement. Do not
   cut a tag. The fly is v0.1.114 and the panel is v0.1.113; the next
   image is both boards together, after the tape is in the doc.
3. **Do not start** 41, 42, 43, 44, 45, 46, 48, 50, 54, or 55.
   todo/55 stays the record in §4a. A position log before the tape is
   the next oracle written in the wrong millimetre. todo/56 is the tape,
   not a factor-of-two patch.

## 6. Resolved open question: AX1 show-no-move

AX1 (command mask 0x02) did not move during any show run in the prior
session. **It moved in all three of this session's runs** (counter 1469 →
8050 → 24017 → 37000). The no-move did not reproduce once every axis was
freshly homed in-session with geometry re-pushed. The prior session's AX1 was
left in a cancelled-homing state (a homing cancelled mid-search by a STOP
frame), which is the likely difference. No posmap investigation was needed.

## 7. Parked — do not start until the tape in §5 is in the doc

- **42** effective max range visible on the SHOW screen (UI).
- **43** ALL-MOTORS UP/DOWN jog button (UI; `action_motor` has no all-motors variant).
- **44** int32-only production core (audit/refactor).
- **45** drum-derived max speed/accel/stroke (feature). Parked with the tape.
- **46** uniform stepper direction: DIR-pin polarity instead of per-motor `up_sign` (refactor).
- **48** double-home failure shows the turn-count limit (NOT implemented — no span-report cause distinction in code).
- **50** home-rest position vs configured backoff mismatch (open bug, found on v0.1.110).
- **54** ALIGN MOTORS needs a DISENGAGE button (also clears the stored HOME position; CLEAR/todo/47 only retires the turn count, the zero stays).
- **55** show convergence anomaly + intermittent FOLLOWING fault — see §4a. Parked until the tape is written.
- **56** payout tape — see §0 and §4b. Not a change to 50.92 steps/mm.

## 8. Gotchas learned this session

- **Serial bridges, one owner per port.** A persistent bridge (owns the port,
  logs to a file, accepts commands via a FIFO) is cleaner than the old
  `mon.py` + `flyser.py` pair, which contend for the port. This session:
  `/tmp/ss_bridge.py`. Kill any existing owner before opening a port.
- **Homing completion line** is `home: tmc<axis>@<pos> ok home_steps=…` — the
  `@<pos>` broke the old `home_all.py` match string (it matched without
  `@<pos>` and silently never fired). Match on `tmc<N>@` or `ok home_steps`.
- **Counter ≠ ball position.** The step counter is open-loop; after the balls
  dropped (current-off experiment) it lost track of them. The prior handover's
  counter-based ball-position guesses were wrong. Infer position from the
  homing search distance: ~37k steps = full stroke (ball at bottom), ~3.7k =
  near top.
- **HBP parsing.** A frame is 8 bytes (p0 u16, v0 s16, a0 s16, j s16),
  window-major (`idx = window×balls + ball`). A stride-2 u16 read is wrong (it
  alternates p0/a0). Position code → µm: `code × 2000000 / 65535` (0..2000 mm
  authoring scale).
- **Take extent spans all balls.** `show_hbp_position_range` scans every ball,
  so one garbage frame anywhere would inflate the extent. (This take is clean.)
- **Node mm domain.** The node maps mm→counter at `MC_STEPS_PER_MM_Q16`
  (25.465); see todo/56 for the doubled-path factor-2 issue. The show's
  finished counter ≈ take-end-mm × 25.465 (seed-independent) when convergence
  is healthy.
- **Play gate uses stored panel spans.** `pc_play_spans_complete` checks the
  panel's NVS spans (not a fresh double-home), so play was allowed with single
  homes. todo/41 still needs a real HOME x2 to set the node's range.
- **"Seeding from the step counter":** the node seeds each homed axis from its
  counter at the first sync (`mc_axis_seed`, only while idle); a convergence
  adjustment then lands the axis on the setpoint D ahead. A healthy show ends
  at the take's absolute end position regardless of seed.
- **Panel console is disarmed by default** — arm with Enter or `enable`. The
  panel has no `version` command (the fly does); the panel uses `image`,
  `status`, `query`, `can`, `press <name>`.
- **Panel `press` hook:** `grid|motor|setup|show|config|assign|unassign|home|
  span|up|down|stop|play [file]|select <anim>` — acts on the **selected** axis
  (default AX0). `press play` runs the playlist if non-empty, else the selected
  animation; `press play <file>` selects by name first.
- **Test-first commit pattern:** red repro commit first (verify red by
  stashing the fix), then the fix, then tag. Tag locally; pushing is a separate
  release decision.
- **`notes.md` is gitignored** (append-only journal, never committed). `done/`
  moves happen only after HW verification (operator-supervised).
- **Bench CAN is 1 Mbit/s** on both sides. Panel TWAI stats: `st tec rec arb
  bus rx tx err txfail txq rxq`; `err` = `tx_failed + bus_error_count`
  (cumulative).

## 9. Build / test status

- Host suite: **698 green** (`./tests/run.sh`, re-confirmed at todo/34
  close-out).
- `rp2040`: `fly_micro4` + `fly_micro4_katapult` build SUCCESS (v0.1.114 =
  `70443ea`).
- `esp32gui`: `esp32can_bench` builds (panel unchanged this session; last
  panel flash was v0.1.113 with the v0.1.113 fly image embedded).
- pattern_check / wasm parity: not touched this session.

## 10. Key files

- `done/34-can-resend-storm.md` — closed with a close-out section (this
  session's three-run evidence).
- `todo/55-show-convergence-following-fault.md` — new (run 1 axes 0/1 wrong
  finish + run 2 FOLLOWING fault; DIRPOL 0 0 1 1; candidate causes; needs node
  instrumentation).
- `todo/56-steps-per-mm-doubled-path-scale.md` — new (node 25.465 vs doubled
  path 50.92 steps/mm; shows play at half amplitude; blocks todo/41/45).
- `lib/playback/src/playback.cpp` — the todo/34 group-accounting fix
  (`group_seen_tag7()`, the `on_motion` tag-0 branch, `finalize_group`) and
  the seed/mapping path (`mc_take_segment_to_physical` /
  `mc_hbp_segment_to_physical`).
- `lib/show_core/src/show_node.cpp` — the show fault paths (B6
  stuck-adjustment ~306, `mc_trajectory_push` ~393) and the adjustment /
  convergence logic.
- `lib/fly_loop/src/fly_iterate.cpp` — `seedHomedAxes` (D5 step-counter seed).
- `lib/motion_core` — `MC_STEPS_PER_MM_Q16`, `mc_code_to_um`,
  `mc_take_segment_to_physical`, `mc_hbp_segment_to_physical`.
- `lib/panel_core/src/panel_core.cpp` — `pc_axis_range_0p1mm` (panel l_axis
  formula).
- `doc/mechanical_analysis.md` — the thread-wrap / doubled-path section (the
  authoritative stroke derivation).
- `sd/animations/sine_1p45m.hbp` — the show take (clean, all positions
  10..1460 mm, extent 1460 mm).
- `notes.md` — full session journal (gitignored).