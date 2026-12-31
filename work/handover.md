# work/handover.md — bench and project state

> Bench state and multi-session orchestration. Requirements live in
> `doc/system_requirements.md`; task descriptions in `todo/`; the session
> narrative in `notes.md`. This file is the state of the rig, the firmware
> and the open work — update it when the bench state changes.

_Last written: 2026-12-31 (session: todo/61 closed and HW-verified on
v0.1.125; todo/62 open)._

---

## 0. Current uncommitted work (45 / 62 / 65, 2026-12-31)

- `motion_core`: drum-derived axes limits (`mc_derive_axis_motion`,
  `mc_set_axis_motion`, `mc_axis_motion`: steps/mm, min(configured v_max,
  measured step-rate physical speed), a_max, 2 m stroke steps, stop decel,
  derived homing cap); per-axis limits drive transition/correction duration
  and stop decel.  The tracking correction is now a quintic matching
  position/speed/acceleration at start and landing (no acceleration jump);
  the managed chunk path (show_node) clamps the composite animation +
  correction to the derived speed/acceleration limits.
- `fly_node` clamps jog/move-to to the derived limits, caps the stroke at
  the drum-derived 2 m figure and derives the homing search floor.
  `can_node` applies DRUM with the driver microstep count.
- Host: 721/721 (`./tests/run.sh`), new `tests/test_motion_limits.cpp`
  ML1–ML5.  `pio run -e fly_micro4_katapult` succeeds.  `esp32gui`
  `esp32usb` builds (the first attempt failed while PlatformIO was still
  downloading the Arduino framework; the retry is clean).
- Panel config (64) added in the working tree: config v6 fields
  (v_max/a_max/max steps, homing pre/crawl/speed/post/pos0, jog/move),
  PARAM/MOTION+HOME_A+HOME_B+JOG frames, node apply (motion_core, homing,
  fly_node), new MOTION screen with derived readout; host PNGs regenerated
  (layout clean, EN/IT; output_motion.png) for operator verification.
  Host 725/725, pio fly + esp32usb build OK.
- Open: operator PNG review of MOTION/setup screens, physical envelope
  measurements/bench, smooth reversal specialized bench case, commit/tag/
  flash decision.  Bench rig still at v0.1.125 (fly).

## 1. Versions and flash state

| Item | Version | State |
|---|---|---|
| Panel (Waveshare 7", `esp32can_bench`) | **v0.1.124** (87a33ac, build 1798715887) | flashed to `/dev/cu.usbmodem5C930881801`, boot verified (`esp32gui v0.1.124 starting`, `Fly v0.1.124 build 1798715887 embedded`, CAN st=1 err=0) |
| Fly board (Fly-Micro4, `fly_micro4_katapult`) | **v0.1.125** (6ff78f2, build 1798725795) | flashed 2026-12-31 via `bootsel` + `picotool load`; console `version v0.1.125 build 1798725795 dirty 0`; re-homed via `span run` 26/25/24/25 turns |
| Embedded Fly image in the panel image | v0.1.124 (stamp only) | a fleet update from this panel would push v0.1.124 to the fly |

- Tags **v0.1.121 … v0.1.125 are LOCAL — not pushed.** Pushing a tag
  publishes the GitHub Release (`.github/workflows/release.yml`). The push
  decision is the operator's.
- Version discipline: a tag maps one-to-one to a commit; the tree must be
  clean before a flash; build with `SS_FW_VERSION=<tag>` and
  `SS_BUILD_ID=<tagged commit's time>`. v0.1.125 is 6ff78f2 (commit time
  1798725795); the fly was built and flashed from that tag.

## 2. todo/61 — CYCLE slow/fast: closed on v0.1.125

**Observation (operator):** during sine_30s CYCLE, "once in a while the
motion gets slowing down and then speeds up."

**Mechanism (measured, commit e3e30c6, `tools/boundary_probe.cpp` over the
production `show_node`):** at EVERY loop boundary EVERY axis fires the old
adjustment rule, which *left the animation for ~4 s and rode a chord to the
setpoint 4 s ahead*. For sine_30s (30 s = 4.2857 × 7 s periods) the
end→start gap is 3.5–76 mm per column phase; the rule produced 36–69 mm/s
speed deviation (design amplitude ~45 mm/s) and up to 78.5 mm position
deviation — the wave visibly breaks, then re-forms, every 30 s. The rule
fires even for exactly-periodic takes (the bake's chain drift exceeds the
±1-code gate). HW stayed fault-free throughout (zero `[E]`, can err=0
drop=0): the event is the designed absorption, not a CAN/feed fault.

**Operator decision (31 Dec):** option (b) — *the fly owns the absorption;
the panel never blends and the fly knows nothing about boundaries.* The fly
receives a continuous, gap-less stream of raw frames (possibly noise or
out-of-bound); it makes the best of each: animate it, and never bump the
endstop, overrun, over-accelerate or over-speed. This is the whitepaper's
"Start reference" tracking loop and 59's original intent, not a new
feature.

**Implementation (committed with this handover; NOT yet tagged or flashed
— host suite green):**

- `lib/motion_core`: the correction is the tracking loop —
  `mc_correction_plan/duration/start/stop`, `mc_axis_speed_um_s`,
  `mc_trajectory_push_managed`. `mc_eval` = animation segment + running
  correction (a cubic `(Δp, Δv) → (0, 0)` in delta space, policy duration
  D = max(4 s, limits), capped at 30 s). A re-reference replaces a running
  correction ("the difference is the new one and the motor reduces that").
  Safety unchanged: the chunk path clamps the composite into the stored
  band (FR-MOT-017 — the endstop guarantee lives there), range/accel checks
  fault the axis, garbage wire frames hold safely.
- `lib/show_core/show_node`: at each activation the frame joins the
  animation end within ±1 code or a correction starts (or re-references);
  **the frame always plays — no window is dropped** (the old D6 absorption
  and the `fire_adjustment` chord are gone). `transition_*` node fields
  renamed `corr_*`; the stuck-correction safety deadline (B6) carried over.
- Tests: **B8** (new — a baked sine take whose wrap is a position+speed
  gap; asserts axis = animation + correction exactly; computed from the
  Hermite basis so it runs against — and fails on — the old code), **B4**
  reworked (absorption → riding; landing = policy duration, not
  window-rounded), B2/B3/B5/B6 comments updated to the new semantics,
  **VC4** fixed. `tools/boundary_probe.cpp` follows the field rename.
- Host: **716/716 pass** (`./tests/run.sh`).

**Review pass (31 Dec, in the working tree with the whitepaper update):**

- `mc_correction_plan/duration` gained a delta-space magnitude cap
  (600 m) so an absurd caller delta cannot overflow the int32 basis
  coefficients; `tests/test_transition.cpp` **TR10–TR12** cover the
  delta-space planner, the axis start/re-reference/stop/composite, and
  the managed push's safety checks.
- Stale "adjustment / grid-rounded / transition" comments updated in
  `show_core.h`, `show_node.cpp`, `test_virtual_can.cpp` (VC/C1),
  `tools/boundary_probe.cpp`, and `doc/esp32gui_whitepaper.md`; the
  whitepaper "Start reference" now describes the implemented tracking
  loop and drops the old `CYCLE` restriction.
- The review found one real limit gap and it is recorded as **todo/62**:
  the correction profile is bounded, but `animation + correction` is not
  (a 300 mm/s animation plus a same-direction correction measured
  322.5 mm/s). The band clamp and chunk step limit still hold; no fix
  chosen yet.

**Two bugs found and fixed while implementing (for the reviewer):**

1. The transition planner bounds absolute positions to [0, 2 m]; delta
   space (negative Δ) needs its own planner — `mc_correction_plan/
   duration` mirror the same Hermite/closed-form math without the
   absolute bounds.
2. The node activates a window up to the 10 ms chunk lookahead *ahead* of
   its T (by design — seamless stepper chunks). A gapped frame pushed then
   made `mc_eval(t < start_us)` snap to the new frame's p0 while the axis
   (and the chunk stream) were still on the previous segment. Fix: the axis
   keeps the previous segment (`prev_*`) and `mc_eval`/`mc_axis_speed`
   evaluate it — with the running correction — until the new segment's
   timeline starts. VC4 caught this (a 500 mm phantom jump 8 ms before a
   boundary).

**Boundary numbers (sine_30s, `boundary_probe`, 2 loops):**

| | old rule | correction rides |
|---|---|---|
| lands | +4020 ms (window-rounded) | +4000 ms (policy duration) |
| fires / wrap | 1 | 1 |
| fault | none | none |
| max abs(p − setpoint) | up to 78.5 mm | = the correction (starts at the gap, decays to 0) |
| trajectory | chord — leaves the wave | wave + decaying offset — stays on the wave |

(The speed-deviation metric looks similar at the boundary instant — both
schemes start at the same Δ — the difference is the trajectory shape over
the 4 s, which the host tests assert exactly.)

**Close-out (2026-12-31):**

1. Whitepaper "Start reference" + review pass — done (above).
2. Bench on v0.1.125: fly flashed, axes double-homed via `span run`
   (26/25/24/25 turns), sine_30s CYCLE ran 100 s (~3.3 loops), continuous
   stream (fly can rx=390 956, err=0 drop=0), clean stop, zero
   fault/MISS/underrun/[E]; operator confirmed the animation/boundaries
   looked fine. Logs: `doc/bench/todo61_sine30s_cycle_v0.1.125_20261231.log`
   and `doc/bench/todo61_span_run_v0.1.125_20261231.log`; the pre-homing
   refused run is kept as `..._refused.log`.
3. `done/61-motion-slowdown-speedup.md`; push decision still the
   operator's. Follow-up: todo/62.

## 3. Bench rig state

- **Board 0 spans: 26 / 25 / 24 / 25 turns** (double-homed 2026-12-31 via
  the fly bench console `span run <axis> 35`; status 0; the panel stored
  all four — the fly-console path DOES update the panel store, the old
  note to the contrary is stale). The panel warns per axis
  `L≈1.5 m < L_min+B=2020 mm` — known bench geometry (authoring scale);
  sine_30s' 100 mm take fits and the todo/41 scale-down covers larger
  takes.
- Panel SD: 5 animations; the CYCLE bench script is on the panel
  (`/sdcard/scripts/sine30s_cycle.txt`, pushed with `put`) and checked in
  at `tools/bench_scripts/sine30s_cycle.txt`.
- Ports: panel `/dev/cu.usbmodem5C930881801`; fly bench console
  `/dev/cu.usbmodem11343101`.
- Bench console verbs (bench-only, never in production): `play <file>
  [cycle|on|off]`, `stop` (honoured even while unarmed), `cycle on|off`,
  `replay <file>`, `put <name>` (serial script transfer).

## 4. Recently closed

- **todo/61** (tracking-loop correction rides the animation) — host +
  HW-verified on v0.1.125, `git mv` to `done/`. Operator confirmed the
  CYCLE boundary visually. Follow-up todo/62 open.
- **todo/35** (console replay/push) and **todo/59** (CYCLE never ignored)
  — host + HW verified on v0.1.123/v0.1.124, `git mv` to `done/` in
  c2982db. Note: 59's *smoothness* is what todo/61 now completes — 59
  removed the gate; 61 makes the absorption ride the animation.
- todo/54/57/58 — HW-confirmed earlier (a66a6e2).

## 5. Open items

- **todo/62** — tracking-loop composite can exceed the speed limit
  (review finding of 59ae3f4, measured at production `motion_core`:
  322.5 mm/s against the 300 mm/s policy ceiling). Options noted in the
  file; no fix chosen — the next todo/61-adjacent decision.
- **Payout tape measurement** (`doc/mechanical_analysis.md` "Doubled
  drive") — the mechanical workstream's only next step until a taped ball
  travel is recorded; the parked tasks stay parked. (Carried from the
  previous handover, which the operator deleted; the narrative is in
  `notes.md`.)
- **todo/60** — CAN bus ~1.3 % error rate; root-cause analysis only
  (staged in `d45b61f`), no fix proposed; minimum experiments specified
  in the file.
- Other open todos: 21, 22, 27–33, 38, 39, 42, 43, 44, 45, 48. 42/43 land
  on the inline SHOW layout and stay parked behind the tape per the prior
  handover until the operator says otherwise.
- **Operator decisions:** push of v0.1.121–125 — pushing publishes the
  release; todo/62 direction.

## 6. Build / flash quick reference

```sh
# host (716 tests, no hardware)
./tests/run.sh

# fly (firmware; tag first, clean tree)
cd rp2040 && SS_FW_VERSION=vX.Y.Z SS_BUILD_ID=<commit time> \
  pio run -e fly_micro4_katapult
# flash via the fly bench console: `bootsel` -> RPI-RP2 -> picotool load

# panel bench image (embeds the fly bin; tag first)
SS_FW_VERSION=vX.Y.Z SS_BUILD_ID=<commit time> SS_BENCH_CONSOLE=1 \
  SS_FLY_VERSION=vX.Y.Z SS_FLY_BUILD=<fly build id> \
  SS_FLY_IMAGE="$PWD/rp2040/.pio/build/fly_micro4_katapult/firmware.bin" \
  pio run -d esp32gui -e esp32can_bench -t upload \
  --upload-port /dev/cu.usbmodem5C930881801
# a local upload writes ota_0 but does not move the boot selector; verify
# the running build in SERVICE -> SYSTEM, else erase otadata 0xd000 0x2000.
```