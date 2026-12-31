# Prominent / error-display todos — TDD order

Scope: todos 31, 28, 29, 30, 39, 42, 33 (and the display/console observations
22, 21 after the panel surface is stable).  Each step is test-first: write the
red host repro before changing production code, then make it green and run
`./tests/run.sh` + host PNG audit (EN/IT) for UI steps.

## Order and dependencies

1. **39 — AXIS HOME colours realtime** (independent UI state bug)
   - Red: commission/status test: fail AX0 in HOME ALL, then a HEALTH/STATUS
     frame reports homed bit 0 (and a successful SPAN_REPORT): failed bit 0
     clears; a failed span sets it; tile colour derives from live
     `homed_mask`/`state`.
   - Green: clear `axis_failed` from node facts (`homed_mask` on status/health,
     SPAN_REPORT status), keep session flag only for the current HOME ALL;
     verify snapshot hash rebuilds the tile in place; PNG shows green without
     leaving the screen.
   - Why first: self-contained, defines the "node facts drive display" rule
     that 28/31 reuse.

2. **28 — paired known board missing is an error**
   - Red: panel_core/snapshot test with paired known-board list vs live node
     set: missing paired board after the detection window sets an error flag
     and reason; unpaired/empty grid is not an error; known board returning or
     being deleted clears it.
   - Green: detection in commission/snapshot, data fields first (no UI yet),
     deletion path returns to green.
   - Output is the alert input for step 3.

3. **31 — prominent alert surface** (depends on 28, uses 39's node facts)
   - Red: host PNG/state check: alert chip hidden normally; OT / OTPW warn /
     offline paired board / DIAG suspect show severity-coloured chip from every
     screen; tap selects first offending board and opens BOARDS; clearing the
     condition hides chip without a screen rebuild; EN/IT strings and layout
     audit clean.
   - Green: `build_snapshot` summary + top-bar chip in `ui.cpp`, tap →
     `UI_SCREEN_NODES`, compare-before-set updates; keep the full-width banner
     option out (no layout churn, todo/22).
   - Bench timing: `press` timing on the real panel after the green build.

4. **33 — DRV_STATUS bit mapping check** (independent diagnostic)
   - Red: host test pins the TMC2209 DRV_STATUS bit labels against the
     datasheet cross-check (ola/olb bits 6–7, bit 30/31 labels); current
     bench `0x800800c0` decodes correctly and docs/checklist stop calling it
     open-load if the bits are sticky/benign.
   - Green: decoder/print/docs aligned; no production fault path changed.

5. **42 — effective max range visible on SHOW**
   - Red: host test computes `L_min = min(configured cap, minimum usable
     stroke over commissioned axes)` from stored spans; changing span/cap
     changes display value; axis without stored span pushes geometry 0 and
     never falls back to the 2000 mm authoring scale; displayed value equals
     pushed `l_min_0p1mm`.
   - Green: derived source in panel/span layer, geometry push honest, SHOW
     playlist/library summary shows effective max range mm; PNG audit clean.

6. **30 (+ merge duplicate 29) — missing DIAG blocks homing/motion**
   (depends on 31 for panel-visible state)
   - Red (host, `test_fly_iterate` + bench_core):
     1. suspect axis HOME frame refused before `homing::start`, named message;
     2. jog/move-to skips suspect axis, healthy axes still run;
     3. playback/sine/span start refused when scope intersects suspect;
     4. suspect cleared → same commands run;
     5. bench `homeStart`/`spanRun` gated at the same production boundary.
   - Green: gate on `thermal.suspect_mask` (accept ~1 s boot window unless
     bench says otherwise), wording `precaution:`; add requirement ID in
     `doc/system_requirements.md` (detection is `FR-MON-008`, gate is new
     `FR-MON-009`/`FR-MOT-021`) and sync citations; panel surfaces refusal via
     alert/log; fix `commission_home_all_poll` not to misread refusal as
     offline; move 30 to done and fold/close 29 as duplicate.
   - Builds: `pio run -d rp2040 -e fly_micro4` and
     `pio run -d esp32gui -e esp32can_bench` (with embedded Fly image).

7. **21 — serial output interleaving** (bench-only, after 30's console use)
   - Re-test the existing TM22–24 framing contract on the real Fly console
     with `status` beside a CAN-stats burst; fix any remaining emitter;
     no production UI change.

8. **22 — display shift/flicker after power cycle** (hardware-only repro)
   - Last: the UI/alert changes are in place; capture bad-state count on
     repeated power cycles, then add/verify full LCD re-init at wake.

## Out of this batch (separate groups)
38 magic constants, 44 int32 production core, 48 span turn-limit reason,
60 CAN error rate, 63 motor speed envelope, 43 remaining motion HW checks.
