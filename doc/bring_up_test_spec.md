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
| Nodes | 1 for gates 1–3, 4–8 for gate 4, **5 real** for gate 5; 30 real only for the tabled pre-acceptance gate 5R |
| Panel | Waveshare 7", `esp32can` release build or `esp32can_bench` |
| CAN | classic 2.0B, 1 Mbit/s, 11-bit IDs only |
| Termination | 120 Ω at the panel end (CAN jumper) and at the last Fly (J3 inserted); **all other Fly J3 open** |
| Supply | current-limited bench supply, E-stop or main switch within reach |
| Logic | every motion starts with the travel clear and the E-stop ready |
| Tools | bench USB serial for Fly and panel, a stopwatch. A PC CAN analyzer/sender is **optional** and not required for any gate. |

**Wiring rule:** panel and Fly CANH/CANL are a single bus, not a star. The two
120 Ω ends are the panel and the last node; a bus with only one termination
may pass at room temperature and fail later, so verify before gate 2.

**Precaution rule:** the hardwired power removal is the only precaution function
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

- [x] `motion_core_tests` reports **209 tests pass** (includes S1–S17, SYS1,
      R6-G3, I/P/B groups).
- [x] `pattern_check` exits 0 and the report has `violations: []`.
- [x] the UI host run prints `layout audit: clean`; review
      `output_config.png` for the `drum circ. mm` row.
- [x] optional: `./wasm/build.sh && ./tests/wasm_parity.sh`.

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
6. `home 0`; watch the upper stop, the one-turn backoff and the stop. The
   search runs in one direction, so on the doubled drive it may first pass
   the bottom turnaround; the 70400-step cap (22 turns) only covers a drum
   whose `N = 2L/C` is ≤ 22.

- [x] `scan` sees all four drivers; `stats` shows no IFCNT mismatch growth.
- [ ] each axis moves the expected direction; 3200 microsteps is one drum turn
      at 1/16 (40 mm drum).
- [x] `run`/`stop` behaves; no unexpected DIAG.
- [x] `home 0` completes (search, backoff, settle) without a false stall and
      leaves the axis usable.

AX0 (c50) required a coil-pair swap and then homed correctly. AX1 (c30) and
AX2 (c100) still move down on negative steps; reverse them the same way (or
add a per-axis sign) before ticking the direction box.

Stop if any axis is silent, runs backwards, or loses the UART. Fix wiring or
`micro`/`mode` before gate 2.

### Axis ramp + sine test (one axis at a time)

> **2026-11-22 update.** The current rigs are AX0 c30, AX1 c100 and AX2 d40;
> the c50/c30/c100 figures below are historical. The console now uses a
> true-mm home backoff and microstep-aware steps/mm, and every test must home
> at the same microstep it moves at. The 4 µstep cosine record is
> `doc/bench/axis_test/2026-11-22-4ustep-cosine/note.md`; the current harness
> is `tools/bench_cosine_test.py`. `tools/bench_axis_test.py` is historical
> (it halves the old 6400/C backoff and uses the old geometry) and must not be
> used with the current firmware.

The axis test is a mixture: the harsher **ramp** screen followed by the
**sine** that is the actual requirement. The ramp applies the full `a` while
accelerating to `v` and steps the acceleration; the sine reaches `v_peak`
with `a = 0` at mid-stroke and `a_peak` with `v = 0` at the crest. A ramp
failure therefore does not reject the sine; a ramp pass covers it.

Ramp:

0. pre-down: drive the full stroke down (500/300/2000 mm) first, slowly
   (`--pre-down-v` 50 mm/s, `--pre-down-a` 0.5 m/s²), so the first home starts
   from a repeatable lower position. The weight keeps the thread in tension;
   the lower endpoint is free, not a stop. Record the loaded
   `sg_result`/`sgthrs` for the learn/store path. Do not use the fast sweep
   speed here: a high-speed loss of synchronism leaves the position unknown
   and the next home then grinds;
1. initial home, 10 mm below the stop;
2. **reference:** 300 mm down at `v_ref` = 10 mm/s, `a_ref` = 0.1 m/s²;
3. **sweep down:** 500 mm down at `v_test`, `a_test`;
4. **sweep up:** 500 mm up at `v_test`, `a_test`;
5. ramp home. The carriage is then 310 mm below the stop (10 mm backoff +
   300 mm net down). Record `delta_ramp = accept_travel - 310 mm`.

Sine, starting from the upper crest left by the ramp home:

6. Move to the sine's upper crest at `mid + amp` and
   `sine <axis> <amp_mm> <period_ms> <circ_mm> [up_sign] [cycles]`, one
   cycle per period. The sine sweeps `[mid − amp, mid + amp]` around
   mid-stroke, not from the home return position. Use the largest
   amplitude each stroke allows: c50 `amp = 240 mm` (500 mm stroke),
   c30 `amp = 140 mm` (300 mm), c100 `amp = 995 mm` (2000 mm; the required
   2 m p-p). Sweep `T` = 4.0, 3.5, 3.0, 2.5, 2.0 s; the derived values are
   `v_peak = 2π·amp/T`, `a_peak = v_peak²/amp`.
7. sine home. The sine ends at `mid + amp`, so the expected travel is
   `mid + amp`. Record `delta_sine = accept_travel - (mid + amp)`.

**Stop if either `|delta| > 1 m`**, on an open-load/fault, or when the sine
command rejects the travel or the step rate. The sine's limits: the Pico
ceiling 200 k step/s (c100 2 m p-p is 100.5 k at `T = 4 s`; c50 24 k and c30
23 k at their max amplitude), and the crest tension `m(g − a_peak)` for the
c100 (zero at `T = 2 s`, the requirement's edge; `a_peak ≤ 0.8g`,
`T ≥ 2.24 s`, only for margin).

Ramp fields: `a_test` 0.1 m/s² to g/3 (flag above g/4), `v_test` 10 mm/s to
0.5 m/s. The doubled drive advances the load one circumference `C` per motor
turn, so `steps/mm = 3200/C`; `hz = v·3200/C`, `accel = a·3200/C`. The
console's `home` backoff is now true millimetres at the current microsteps
(`steps = backoff_mm·200·microsteps/C`); the old half-argument rule is obsolete.

```sh
python3 tools/bench_axis_test.py --axis 2 --v 0.5 --a 1.0 --span-turns 20 \
  --sine-amp 700 --sine-periods 4000,3500,3000,2500,2000
```

The sine envelope is **1.4 m peak-to-peak**: `--sine-amp 700` on the 2 m c100
(AX2). `--sine-amp` is the peak, and the tool now puts the upper crest at
`mid - amp - backoff`, so the sweep is `[mid - amp, mid + amp]`. The c50/c30
bench rigs cannot fit 1.4 m p-p; use at most `(actual_stroke/2 - backoff)`.

The script runs the ramps, the ramp home and delta, the sine periods from the
crest, the sine home and delta, aborts on either delta limit, and appends each
event to `doc/bench/axis_test/<date>_ax<axis>_<spool>_v<mm/s>_a<mm/s²>.jsonl`.
`--v`/`--a` set the ramp sweep;
`--ref-v`/`--ref-a` set the ramp reference. Once the span test has a measured
`N`, pass `--span-turns N` so the home cap is `(N + 1) × 3200` steps instead of
the 40-turn default; a missed stop then faults at the cap instead of grinding
for a minute.
The serial port must be free (an open terminal steals the replies).

Every `home` progress line now carries `sg`, `thr`, `sg_min`, `sg_max`,
`sg_fail`, `pin`, `ev` and `diag`; `home status` repeats the SG values. Use
these to set the fixed `SGTHRS`: the
stop must sit clearly below `thr` and the free lift clearly above it (AX0:
stop ≤166, free ≥212, `thr` 180). A home that reaches the cap with `sg`
still high is a missed stop, not a threshold that needs raising.

#### Ramp result — 2026-11-19, `v_test` = 0.5 m/s, `a_test` = 1.0 m/s²

Times are wall time including the 0.5 s completion wait; the planned times
are 30.1 s (300 mm) and 1.5 s (500 mm). All axes SpreadCycle, no open load,
no abort.

| axis | `C` | 300 mm down @ 10 mm/s, 0.1 m/s² | 500 mm down @ 0.5 m/s, 1.0 m/s² | 500 mm up @ 0.5 m/s, 1.0 m/s² | final home | `delta_ramp` |
|---|---:|---:|---:|---:|---:|---:|
| AX0 | 50 mm | 31.2 s | 2.6 s | 2.6 s | 297.2 mm | −12.8 mm |
| AX1 | 30 mm | 31.2 s | 2.6 s | 2.6 s | 319.6 mm | +9.6 mm |
| AX2 | 100 mm | 31.2 s | 2.7 s | 2.6 s | 311.2 mm | +1.2 mm |

The c50/c30 deltas are ≈0.26/0.32 spool turns (winding/direction asymmetry);
the c100 is clean. Raw events:
`doc/bench/axis_test/20261119T235327_ax0_c50_v500_a1000.jsonl`,
`20261119T235433_ax1_c30_v500_a1000.jsonl`,
`20261119T235551_ax2_c100_v500_a1000.jsonl`.

**Centring correction, 2026-11-20.** Until now the tool placed the upper
crest at `mid + amp`, not `mid - amp`, so the sweep was
`[mid + amp, mid + 3*amp]`. On AX0 the 240 mm amp sweep reached 970 mm
below the top; the measured stroke is 2,592 mm (below), so the old sweep was
inside the stroke but not centred. The old
sine endpoint numbers (004114 and the 20:47/20:58–21:02 reruns) are therefore
not a centred-sine result. The tool now uses `mid - amp - backoff` and the
30 mm pre-down is removed from the delta; the 1.4 m p-p run supersedes them.

#### Sine result — AX0 passed 2026-11-20

| item | result |
|---|---|
| initial home | accept 56,030 steps, **31 ms** after the SG drop |
| ramp `delta` (310 mm expected) | **−1.22 mm** |
| sine periods completed | 4.0, 3.5, 3.0, 2.5, 2.0 s |
| sine `delta` (490 mm expected, logged) | +1.41 mm |
| sine endpoint error (backoff corrected) | **−8.59 mm** |
| open load / fault | none |
| raw log | `doc/bench/axis_test/20261120T004114_ax0_c50_v500_a1000.jsonl` |

Until 2026-11-20 the tool's sine `expected` omitted the 10 mm home backoff
that the ramp already includes, so the logged sine delta is 10 mm high.
`tools/bench_axis_test.py` now uses `backoff_mm + top_mm`; subtract 10 mm
from older logs. The sine endpoint error is the axis's height at the upper
crest relative to the same top that the ramp home sees; it is set by the
thread layering and the stop compliance, not by the playback clock.

#### Rerun — 2026-11-20 20:47, both axes

Same envelope (`v` 0.5 m/s, `a` 1.0 m/s², periods 4.0–2.0 s), with the
150 ms DIAG hold and the RAM bit-bang. Both axes passed with no fault and no
open load; `sg_fail` was 0 on AX0 and 1 on AX1.

| axis | `amp` | initial home | ramp `delta` | sine `delta` logged / corrected | free-lift SG | stop accept |
|---|---:|---:|---:|---:|---:|---|
| AX0 | 240 mm | 32,642 | +4.84 mm | +14.94 / **+4.94 mm** | 214–252 | `pin=1`, SG 204, EMA 221 |
| AX1 | 140 mm | 33,368 | −2.47 mm | +13.51 / **+3.51 mm** | 200–240 | `pin=1`, SG 194, EMA 211 |

Both stops were accepted by DIAG while the polled `SG_RESULT` was **above**
the 180 threshold (the DIAG pulse and the read-back use different
aggregation), so the SG comparison alone would have missed them; DIAG must
stay primary. The accept line now prints `src=pin|ev|sg` (DIAG level, latched
DIAG edge, or the SG_RESULT/EMA fallback), so the endstop type is explicit
rather than inferred from the OR; every accept in these logs was `pin=1`,
i.e. the hardware DIAG level. AX1's free floor of 200 is only 20 counts above
`thr = 180`: keep the 150 ms hold and measure the stop band before lowering
`SGTHRS`.

Raw logs:
`doc/bench/axis_test/20261120T204731_ax0_c50_v500_a1000.jsonl`,
`20261120T204950_ax1_c30_v500_a1000.jsonl`. These are one run per axis,
not a repeatability sample; the repeats follow.

#### Repeatability — 2026-11-20

Same axis, same session, always starting from the post-home reference.
Home: 50 mm down, then home, ten times; deviation from
`down_steps + backoff_steps`, positive means extra travel into the stop.

| test | runs | mean | σ | range |
|---|---:|---:|---:|---:|
| home, 50 mm (AX0) | 10 | +2.08 mm | 1.46 mm | 4.34 mm (−0.12…+4.22) |
| home, 50 mm (AX1) | 10 | +1.88 mm | 0.56 mm | 1.84 mm (+0.57…+2.41) |
| full ramp (AX0) | 4 | +1.42 mm | 2.26 mm | 5.93 mm |
| one sine cycle, per period (AX0) | 5 | +0.27 mm | 1.59 mm | 4.35 mm |

The home acceptance is the measurement floor. The 150 ms hold lets the
axis travel up to 300 steps (4.7 mm at 64 steps/mm) further into the stop,
and the thread/stop yield over that window varies; the mean is the
penetration and σ ≈ 1.5 mm is the repeatability. Every other figure is at
that scale. The ramp's four runs are −0.03, −1.09, +1.97 and +4.84 mm; the
+4.84 mm is the high end of the spread; four runs are too few to call
it a separate regime. The three back-to-back full tests (script fixed, sine
delta corrected) were:

| start | ramp `delta` | sine `delta` |
|---|---:|---:|
| 20:58 | −0.03 mm | +0.94 mm |
| 21:00 | −1.09 mm | +8.88 mm |
| 21:02 | +1.97 mm | +6.88 mm |
| 20:47 | +4.84 mm | +4.94 mm |

The one-cycle sine endpoint per period, each starting from the same crest:

| period | peak speed | endpoint error |
|---:|---:|---:|
| 4000 ms | 377 mm/s | −1.16 mm |
| 3500 ms | 431 mm/s | +3.19 mm |
| 3000 ms | 503 mm/s | +0.66 mm |
| 2500 ms | 603 mm/s | −0.94 mm |
| 2000 ms | 754 mm/s | −0.38 mm |

There is no speed trend and the 2 s cycle is not losing steps at 300 mA. The five-period
sine delta is a random walk over five un-referenced cycles (per-cycle
σ 1.6 mm); do not read the 5-cycle sum as drift. Re-home or report per
cycle for a trend.

If a tighter reference is needed, shorten `stall_hold_ms` (150 → 50 ms is
precaution here: `ev = 0` throughout free travel at `thr = 180`) and/or use a
more repeatable compliant stop. `FR-MOT-009`/`FR-MOT-010` set no absolute
repeatability, and 2 mm is well below the 60–80 mm sphere scale.

The c100 still needs `amp = 995 mm` at its 2 m stroke, and AX2 needs its
own `SGTHRS` from a logged home.

**Homing strategy, 2026-11-20.** Every search moves 30 mm down first
(free path), then up at 2000 step/s. DIAG is ignored for the first 40 mm:
20 mm to reach speed, 10 mm gap, then `SG_RESULT` is measured over
30..40 mm (20 ms reads). The threshold is `thr = free_min - 20 % of
(free_max - free_min)`, `SGTHRS = thr/2`, written while the axis moves; a
2 mm blanking follows. After that the DIAG edge is immediate with a 10 ms
hold (~20 steps at 64 steps/mm). The search runs at the normal run current
(no escalation) and backs off 30 mm.

The three axes calibrate differently and none uses a fixed 180 any more:

| axis | free SG window | thr | SGTHRS | accept | source |
|---|---:|---:|---:|---:|---|
| AX0 c50 | 214..248 | 208 | 104 | 58,556 | `pin` |
| AX1 c30 | 216..238 | 212 | 106 | 94,010 | `pin` |
| AX2 c100 | 62..124 | 50 | 25 | 57,606 | `pin` |

The AX2 free SG at 300 mA is 48..138 — inside the old fixed threshold, which
is why AX2 accepted at 1,308 steps. Free dips during long searches (AX1
82, AX2 44) are shorter than the 10 ms hold and did not false-trigger. The
lower endpoint is free: the 3 cm pre-down lowers the weight and the up search
raises it, so the thread stays in tension under the weight throughout. The
calibration does need 40 mm of free path, so a home started less than ~43 mm below the top has no measurement
window (the AX1 retry moved down 10,000 steps before homing).

#### Sine result — AX2, 1.4 m peak-to-peak, 2026-11-20

The test envelope is 1.4 m p-p: `amp 700`, upper crest 300 mm below the top
on the c100 bench rig; its stroke is not yet measured (a one-way home from
the lower end is ~1.77 m, a lower bound). Run with `--span-turns 20` and
`--pre-down-mm 0` (already at the top reference).

| item | result |
|---|---|
| adaptive threshold | initial `thr=50`, ramp `54`, sine `48` |
| ramp `delta` (330 mm expected after the 30 mm pre-down) | +4.06 mm |
| sine endpoint (`up_travel - 9600`) | **+6.06 mm** |
| periods completed | 4.0, 3.5, 3.0, 2.5, 2.0 s; 2 s peak 2199 mm/s |
| fault / open load | none |
| raw log | `doc/bench/axis_test/20261120T220358_ax2_c100_v500_a1000.jsonl` |

The endpoint error is 1.2 mm per un-referenced cycle, the same scale as the
per-cycle noise; the 1.4 m sweep completed without reaching a lower end.

#### Three-axis rerun — 2026-11-20 22:14

Adaptive homing, centred sine, 30 mm backoff, `--pre-down-mm 0` (all axes at
the 30 mm reference). Amplitudes fit each nominal stroke: AX0 240 (480 mm
p-p), AX1 140 (280 mm p-p), AX2 700 (1.4 m p-p). All three passed, no fault
or open load.

| axis | initial home | ramp `delta` | sine `delta` | cal `thr` (init/ramp/sine) |
|---|---:|---:|---:|---|
| AX0 | 3,846 | −2.97 mm | +4.00 mm | 208 / 206 / 210 |
| AX1 | 6,460 | −1.24 mm | +1.79 mm | 212 / 210 / 206 |
| AX2 | 1,980 | +6.31 mm | −0.56 mm | 48 / 50 / 50 |

The initial home is the 30 mm reference plus the 30 mm pre-down; the values
are within 2 mm of that. The adaptive `thr` is stable to ±4 counts across
homes. The AX0/AX1 sine final home starts at the upper crest only 10 mm below
the stop, so those sine deltas are mostly the stop offset, not a centred-sine
endpoint; AX2's 300 mm crest gives the meaningful 1.4 m p-p result. The AX0
stroke is 2,592 mm (measured); AX1/AX2 are not yet measured. The earlier
875 mm was a partial park, not a stroke.

Logs:
`20261120T221454_ax0_c50_v500_a1000.jsonl`,
`20261120T221624_ax1_c30_v500_a1000.jsonl`,
`20261120T221808_ax2_c100_v500_a1000.jsonl`.

#### Stroke measurement — AX0, 2026-11-20

The 875 mm figure was a partial park, not a stroke. Method: home, then run
down at the homing speed with a low `SGTHRS` (the down-direction SG is much
lower than the up calibration; a low threshold avoids false stops), and take
the lower end from the thread-end stall.

AX0: the 80 s down run covered ~2.48 m and the stop reported `DIAG STALL
sg=0`; the home from there then accepted at **167,800 steps = 2,622 mm**, so
the stroke is **2,592 mm** after the 30 mm pre-down. The span is
`N = 2L/C ≈ 104` turns for the c50 spool, not the 18 used earlier; that is
why the 60,800-step cap homes faulted.

AX1/AX2 are not yet measured; a one-way home from a park is only a lower
bound. The 1.4 m p-p fits all three strokes, but the period is limited by
the **loaded** step rate. The 74/76 k figure is M0 **unloaded** (300 mA,
1/16, interpolation on) and was already `CURRENT_LIMITED` (`PWM_SCALE` 255)
at 74 k; the loaded c50/c30 ceiling is lower. Both c50 and c30 are on the
full NEMA-17 (M0/M1); the c100 is the pancake (M2, >=94 k unloaded).

| axis | motor | proven loaded peak | 1.4 m p-p min period |
|---|---|---:|---:|
| c50 | full NEMA-17 | 48 k (480 mm p-p at 2 s); 70k unsafe | 6.0 s |
| c30 | full NEMA-17 | 47 k (280 mm p-p at 2 s) | 10 s |
| c100 | pancake | 70 k (1.4 m p-p at 2 s, `cs=8/8`, `pwm=33`) | 2.0 s |

At 1.4 m p-p (`A` = 700 mm, `peak = 2*pi*700*spm/T`): c50 6.0 s = 47 k,
c30 10 s = 47 k, c100 2.0 s = 70 k. The unloaded 76 k would give 3.70 s
(c50) and 6.17 s (c30), but that is not the loaded limit; 4.0 s / 7.0 s
are unverified. For a faster c50/c30 sine, measure the loaded `f_stall`
per axis (tach or per-cycle endpoint) first.

Transcripts: `doc/bench/axis_test/2026-11-20-stroke/`.

#### c50 1.4 m p-p, 500/800 mA — 2026-11-20

The centred start (crest 596 mm, lower 1,996 mm) crossed the bottom, so the
2,592 mm home accept is not the load stroke: the real stroke is between
1,430 and 1,996 mm. The 1.4 m p-p must start at the 30 mm reference
(crest 30 mm, lower 1,430 mm). One cycle per period, each isolated by a home:

| current | 7 s (40k) | 6 s (47k) | 5 s (56k) | 4 s (70k) |
|---|---:|---:|---:|---:|
| 500 mA | +7.0 mm | −3.0 mm | −2.0 mm | +1.9 mm; **a repeat dropped the weight** |
| 800 mA | −2.2 mm | −4.0 mm | +2.0 mm | **+792 mm** |

The 4 s / 70k cycle is **not acceptable**: one 500 mA pass gave +1.9 mm, but a
repeat lost sync and the weight fell; at 800 mA the cycle completed with
~0.8 m of lost motion. The current is not the lever: at 70k the phase
current is limited by supply voltage, winding inductance and back-EMF, so
neither setpoint is delivered, and the 800 mA setting only saturates and
worsens the chopper. The 500 mA run had zero margin.

The loaded c50 envelope is therefore 5 s / 56k (one pass) and 6 s / 47k
(repeatable); 4 s is out. The firmware has no following-error or weight-fall
detection, so the envelope and mechanical containment are the mitigation.
The `monitor` command cannot run during a sine: it is rejected, and if
allowed it would block the main loop and starve the timed-chunk queue, which
can also drop the weight. The adaptive free SG falls with current
(214–250 at 300 mA, 182–206 at 500, 152–170 at 800); the threshold follows.

After the fall the driver reported `ola=1 olb=1` with the outputs disabled;
that can be stale after `enable <axis> 0`, but verify the motor connector
and thread/spool before re-enabling.

Transcript: `doc/bench/axis_test/2026-11-20-c50-current/`.

**UART/CAN interference 2026-11-20.** The TMC bit-bang ran from XIP flash while
core1 ran can2040, so CAN activity shifted the sample grid: ~50 % of
`SG_RESULT` reads failed with the bus quiet and ~59 % under a panel `query`
flood. Moving the timing path to `.time_critical` RAM gave **0 failures in
1393** full-stroke reads and **0 in 517** under the same flood. `CHOPCONF`
(0x6C) still fails ~7 of 8 reads even at standstill with CAN idle, independent
of the gap; that is chip-side and is covered by the firmware shadow.

**DIAG validation 2026-11-20.** With the search's StallGuard window opened
(`TCOOLTHRS = 0xFFFFF`), a direct run into the held stop produced 69 DIAG
edges in 3 s; the same run with the old `TCOOLTHRS = 400` produced none, even
though `TSTEP` read 381. A full-stroke home then accepted at 56,950 steps with
`pin = 1` and `diag->stop ms = 2`. DIAG is now the primary stop signal; the
SG comparison remains the fallback and the calibration log.

**Why the earlier AX0 homes failed.** The first home accepted at 63,518
steps on the 500 mm stroke — one low `SG_RESULT` sample latched a false
reference — and the rerun after `pre_down` reached 84,000 steps without a
stop. The SG trace showed free lift **212–256** and the top stop oscillating
**48–166 with dips to 0**: the motor slips at the stop, so SG is a band, not
a level, and the old threshold 30 only caught the deep dips. The fixed value
is now **`SGTHRS = 90` (threshold 180)**. Two more bugs surfaced and are
fixed: the **CHOPCONF read fails ~7 of 8 times** on this driver (that made
`home` fault with `current`; the firmware now keeps a verified shadow), and
the **SG read fails ~44 % of the time while stepping**, so the smoothed SG
is held through a failed read. The 150 ms sustained stall plus the ~80 ms
EMA is what turns the slipping band into a 2–31 ms stop decision.

### DIAG latch regression — refactor 2026-12-01 (to run)

The watch/latch/take policy moved from a module-global in `lib/bsp` to the
gated `lib/diag_latch` with an explicit state owned by `tmc2209`
(`doc/audit.md` §9). Behaviour is intended to be identical; this check proves
the wire-engine DIAG abort still resolves to the same stop. Run it on a bench
axis with a free lift and a reachable stop. Do not flash a commit that is not
tagged.

- [ ] `diag` after a clean boot prints no stale sticky bit on any axis.
- [ ] `monitor <axis> 1 2000` on the free lift: no new `sg_fail` growth beyond
      the known ~44 % stepping read failure; no false DIAG abort.
- [ ] `monitor <axis> 1 2000` driven into the held stop: a DIAG edge aborts the
      moving read, the poll returns, and the axis stops without a driver fault.
- [ ] `home <axis>` accepts the stop with `src=pin` or `src=ev` (DIAG), not a
      silent SG/cap timeout, and leaves the axis usable. Repeat the home
      twice from different starts; re-arming between reads must not drop a
      pending edge.
- [ ] `stats` shows no IFCNT mismatch growth across the run.
- [ ] Record the tagged commit, `SS_BUILD_ID`, and the raw console capture in
      the session log; expected result matches the 2026-11-20 DIAG validation.

> **Attempt 2026-12-01, board 0 `uuid=003a1f5406af`.**
> v0.1.24 came up (`diag=0000`) but `scan` got no reply on 0..3 and every
> axis stayed `NOT_READY`, so the motion boxes could not run. A direct-USB
> bisect isolated it to the wire engine, not DIAG or power:
>
> | build | `scan` result |
> |-------|---------------|
> | v0.1.22 (`2dbd215`) | `GCONF=0x1c4` on all four addresses |
> | v0.1.23 (`120ec36`, new reply-start search) | no reply |
> | v0.1.24 (`2064a2d`, DIAG refactor) | no reply |
>
> The sole wire change between the working and failing builds is `120ec36`;
> its tight start window + `require_high` rule is what the bench rejects. The
> start search was restored in **v0.1.25 (`0c2c65c`, build 1796144205)** by
> USB-C: `scan` now replies on all four axes, axis 0 is `ready online`, and
> the panel reports `0.1.25/1796144205`. The DIAG motion boxes (`monitor` /
> `home`) are still to run with a free lift and a reachable stop.

---

## Gate 2 — two nodes on CAN, discovery only

Goal: the ID map and the addressing handshake, with no motion. This gate
uses the panel as the only CAN master; no PC CAN tool is required.

1. Wire the panel and two Fly boards; fit both ends' termination. Start CAN
   at 1 Mbit/s (`canon` on the panel).
2. Let the panel commission: it sends `ASK` every 5 s, receives each `DISC`
   UUID and sends `ASSIGN` (type 10), then `POSMAP`/`DRUM`. Read each Fly's
   serial `status`: the RAM board ID is set and matches the panel.
3. Panel console `query`: both assigned boards answer `VERSION_RSP`
   (`1 ms × (board mod 10)` stagger); the panel shows both versions.
4. Reboot the panel: it broadcasts re-identify at boot, both nodes drop their
   RAM IDs and are discovered again; no manual assignment is needed.
5. Optional (if a PC analyzer is available): confirm the bit-10 motion/
   control split and the control IDs; otherwise the node `status` and panel
   logs are the evidence.

- [ ] both boards get distinct IDs; `status` matches on each.
- [ ] assigned boards are silent on later `ASK`; a panel reboot re-discovers
      them without a duplicate.
- [ ] both version responses arrive.
- [ ] no CAN error frames and no bus-off on the panel `can`.

Do not proceed if addressing is ambiguous or the bus shows errors.

---

## Gate 3 — panel and one Fly, first show

Goal: the panel drives one board through POSMAP, DRUM, send-ahead and a short
take. This is the first motion over CAN.

1. Panel `TEST & CONFIG`: grid **10 × 12**; leave drum at `default`.
2. Commission the one board; assign grid positions 0–3 to its axes 0–3.
   The panel sends POSMAP and DRUM as part of assignment.
3. `SHOW`: load `golden_sine.hbp`; `PLAY`. Watch balls 0–3 only; the other
   116 positions have no owner.
4. Confirm send-ahead **without a PC analyzer**: the node status/log shows a
   non-zero `buffer_depth` before the window's `T` (frames are ~1 s ahead),
   and the run has no `SYNC_LOST`/`UNDERRUN`.
   Optional (if a PC analyzer is available): type-0 frames for window W
   arrive about 1 s before its type-2 sync; the sync is ~20 ms before `T`;
   each motion ID has bit 10 = 1 and low 3 bits = `W & 7`.
5. Optional (with an analyzer): type-9 `MISS` frames arrive once per 8
   windows with flag 0. Without one, the panel log is the evidence.
6. Exercise `PAUSE` (stops on a window boundary), `RESUME`, `STOP` (the panel
   confirms idle), and `CYCLE` (repeats any take; one that does not end where
   it starts is re-adjusted at the loop boundary by the node, never ignored).

- [ ] the four balls follow the take; no node fault in the panel log.
- [ ] `buffer_depth` is non-zero before `T`; no underrun.
- [ ] pause/resume has no position jump; stop is confirmed; cycle behaves.

If the node faults with `SYNC_LOST`/`UNDERRUN`, the send-ahead or the tag
binding is wrong: check the tag/buffer evidence before changing anything.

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

## Gate 5 — five-node reliability target (no PC CAN tool)

30 physical boards are not a development gate, and no PC CAN interface is
assumed. Broadcast movement only needs the real boards; boards 6–30 add
status/faults, which the host covers (SYS1 and the commission sim). This gate
therefore targets a **failure rate of zero** on the boards that exist.

Rig: 5 real Fly boards (board IDs 0–4), mapped, with the panel and proper
termination. A PC CAN analyzer is optional.

1. Commission the 5 boards; map positions across them; play a take mapped
   to all five for at least **30 min** (or the 60 s take repeated).
2. At start and end, read and record:
   - panel `can`: state, `bus_errors`, `tx_failed`, `rx_dropped`, bus-off;
   - each node `stats`: UART IFCNT mismatch growth;
   - each node `status`: `state`, `fault_flags`, `DRV_STATUS`;
   - the panel log: `MISS` reports with any clear bit, and underruns.
3. Compute the deltas over the run.

**Target: all deltas are zero.**

| Quantity | Target over the run |
|----------|---------------------|
| CAN error frames / error-counter growth | 0 |
| bus-off events | 0 |
| panel `tx_failed` / `rx_dropped` | 0 |
| node UART IFCNT mismatch growth | 0 |
| node `fault_flags` (nominal run) | 0 |
| underruns / `SYNC_LOST` | 0 |
| `MISS` reports with a clear bit (nominal wiring) | 0 |
| driver `OTPW`/`OT` | never set |

4. Controlled fault, one real node at a time: unplug its CAN, then power
   cycle it. Expect one reported fault/offline, the show stops (any known
   fault is a show fault), and recovery after reconnect/re-identify.
5. Precaution: bus-off (disconnect CAN) → nodes stop and the panel holds;
   E-stop power removal → all motion stops; panel OTA during a show →
   refused.

- [ ] the 30 min run meets every zero target.
- [ ] one real-node fault is reported exactly once and stops the show.
- [ ] bus-off, E-stop and OTA-while-playing behave as specified.

### Tabled: gate 5R — real 30 nodes

The physical 30-board run (and any CAN-sender that emulates boards 6–30) is
**tabled** until 30 boards or a PC CAN interface is available. The status/
fault path for boards 6–30 stays covered by the host SYS1/commission tests
until then; 5R becomes the pre-acceptance run, not a development gate.

---

## Gate 6 — calibration, stress and updates

Goal: the mechanical reference and the update path.

1. Span reference: home to the upper stop, then run the spool in **one
   direction** through the bottom turnaround and back to the top; record the
   rotations `N` for two runs. The thread length is `L = N·C/2` and the
   one-way stroke is `L`. Compare the runs; display the rotations once the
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

## Bench lessons

- **Confirm the running build first.** Read the panel `SERVICE → SYSTEM`
  version/build and the node `query`. A stale OTA image on one side looks
  exactly like a protocol or wiring fault.
- **A local panel upload does not switch OTA slots.** `pio run -t upload`
  writes `ota_0`; if the panel last booted an OTA image from `ota_1`, the
  local image is ignored. Erase `otadata`
  (`esptool erase_region 0xd000 0x2000`) or set the boot partition, then
  verify the version again.
- **`CAN link silent` is an application timeout, not a bus state.** TWAI can
  report `st=1`, `tec=rec=0` while no RX frame has arrived for 150 ms. Judge
  the link by the panel `rx` count and the node `tx` count.
- **Decode a few IDs before changing code.** Compare them with
  `Fly_Micro4_addressing.md` §4 (ASK `0x2C0`, sync `0xBE`, motion bit 10).
  One mismatched ID map explains a bus that looks busy but never commissions.
- **Holds must be edge-triggered.** A hold callback that runs every watchdog
  poll sends a STOP frame every loop; log and act once per episode.
- **Probe the transceiver RXD to localise a one-sided link.** RXD must show
  every bus frame, including the panel's own. Frames at RXD but none in the
  app point at the GPIO/mux; no frames at RXD point at the transceiver or its
  CANH/CANL wiring.
- **TMC `ola`/`olb` are unreliable at standstill and low current.** A motor
  that holds and turns has connected coils even if both flags are set.
  Datasheet cross-check (rev 1.09 §5.5.3): `DRV_STATUS` bit 0 otpw, 1 ot,
  2/3 s2ga/s2gb, 4/5 s2vsa/s2vsb, 6 ola, 7 olb, 8–11 t120–t157, 16–20
  CS_ACTUAL, 30 stealth, 31 stst. Thus `0x800800c0` is stst=1, stealth=0,
  ola=olb=1; the flags are informative only and may false-detect at
  standstill/fast motion. Check them only after a slow SpreadCycle move of
  at least four fullsteps in one direction.
- **Power-cycle the motor supply, not only USB, when the TMC UART is
  marginal.** The drivers keep their UART state while VM stays up.
- **"3200 steps = one turn"** at 1/16 for every drum here; the travel is the
  drum circumference (30/50/100 mm), and the homing backoff is one turn, not
  a fixed distance.
- **The bottom is a turnaround, not a stop.** The load runs on a doubled
  path; one spool direction goes top stop → bottom → top. The
  endstop-to-endstop rotations `N` give the thread length `L = N·C/2`, and
  homing must allow up to `N` turns, not one strand.
- **The homing stop is the thread's peak load.** At the stop the tension is
  `T_stall/r`, not the ball weight; a small spool multiplies it. Rate the
  thread per axis, keep it off the stop edge, and never run high-acceleration
  or load-direction tests on an under-rated thread.

## Sign-off table

| Gate | Date | Commit | Firmware | Result | Notes / logs |
|------|------|--------|----------|--------|--------------|
| 0 | 2026-11-18 | cb04db5 | host only | pass | 206 tests at that commit (suite now 209); golden_sine clean; layout audit clean; WASM parity OK |
| 1 | | | | | |
| 2 | | | | | |
| 3 | | | | | |
| 4 | | | | | |
| 5 | | | | | |
| 5R (tabled, 30 real) | | | | | |
| 6 | | | | | |
| 7 | | | | | |

A gate is **pass** only when every checkbox above it is ticked and the raw
captures are attached to the session record.
