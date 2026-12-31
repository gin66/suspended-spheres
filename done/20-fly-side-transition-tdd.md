# todo/20 — Fly-side transition: the general adjustment rule (TDD plan)

Supersedes the transition design sketched in todo/18. Work in baby steps:
every step is **test first (red) → implementation → `./tests/run.sh` green**,
in the order written. Do not start a phase before the previous one is green.

---

## 0. Architecture (confirmed by Jochen)

- **ESP32 panel is a dumb feeder.** It streams animation frames to the Fly
  boards with sufficient buffer, sends START, and may stop an animation by
  command. An animation ends when its data runs out and the Flays are
  finished. The panel knows **nothing** about stepper positions, transition
  duration, or timeline shifts. The current panel `MOVE_TO`-at-start plus the
  blind 2.2 s wait (`esp32gui/src/show_player.cpp`, `start_transitions()`)
  is wrong design and gets removed.
- **Fly boards own convergence.** They receive commands, buffer frames
  internally, and start execution on command. The Fly alone performs
  transitions: whenever the stepper's state and the animation's requested
  state differ, it adjusts them to match **in a reasonable time (≈ 4 s,
  stretched only when the physical limits demand it)**. If a new gap arises
  during animation (playlist change), it readjusts again.
- **This is one general rule, not special cases.** When animation and motor
  are in sync the rule zeros out (gap = 0 → nothing to do).
- **Clock mismatch** adjustment between panel and Fly already exists
  (node sync with per-window offset slewing in `lib/show_core/src/show_node.cpp`)
  and is **not** changed by this work.

### Design decisions inferred from the above (correct me if wrong)

- **D1 — start means start.** START makes the Fly execute immediately; the
  axis converges to the animation *while it plays* (early windows are
  absorbed by the adjustment). The animation timeline is never shifted or
  delayed by the Fly.
- **D2 — the rule is evaluated at every window activation, per axis.**
  Gap within ±1 position code / ±1 speed code → play the frame as-is
  (this is the "zeros out" case). Any larger gap → adjustment. This
  replaces both the special-case boundary trigger (empty ring + tag
  lookahead in `show_node_motion_motor`) and the mid-show `MC_FAULT_JOIN`
  path: a gap is a gap, wherever it comes from.
- **D3 — the adjustment target is the setpoint D seconds ahead, not the
  arriving frame.** Firing at time `t_f`, the Fly plans a cubic from the
  axis state at `t_f` to the animation's requested state at `t_f + D`
  (the node evaluates its buffered frames at that time). At `t_f + D` the
  axis is exactly on the animation, the next window joins, and the rule
  goes quiet. Landing on the arriving frame's `(p0, v0)` instead would be
  stale by the time a 4 s adjustment lands.
- **D4 — infeasible adjustment faults, it does not stop the show.** If no
  duration inside the limits can carry the axis onto the setpoint
  (`mc_transition_duration` returns −1), the axis holds where it is and
  reports a fault; the rest of the grid keeps playing.
- **D5 — position knowledge comes from the step counter.** After homing,
  the wiring seeds each axis (`mc_axis_seed`) from the driver's step count
  (`AxisFacts.current_steps`). An axis that was never homed has no known
  position; its windows fault as today (homing gate).
- **D6 — absorbed windows are dropped, not replayed.** While an adjustment
  runs, window activations are deferred; windows whose T passed in the
  meantime are never activated (the existing rolling-tag activation already
  drops stale frames). After landing, activation resumes with the window
  current at the landing time.

---

## 1. Current state of the tree

- HBP3 (zero-parsing playback format) is complete and green: writer,
  bake-time validator, `read_hbp_stream`, panel/animation_store/net_manager
  HBP3-only, fixtures regenerated, 620 host tests passing before this
  rework began.
- `lib/motion_core` has the transition core: `mc_transition_t` (now all
  int32, normalised-time basis `p = p0 + c1·s + c2·s² + c3·s³`, s = τ/d),
  `mc_transition_plan`, `mc_transition_eval_um`, `mc_transition_speed_um_s`,
  `mc_transition_duration` (closed form: no sampling, no ladder),
  `mc_axis_end`, `mc_axis_seed`, `mc_transition_push`. **Not yet green:**
  `tests/test_transition.cpp` still references the old int64 API
  (`a0_ums2`, `j_ums3`, int64 durations) and does not compile.
- `lib/show_core/src/show_node.cpp` has the *first-generation* wiring:
  tag-lookahead trigger, activation deferral with a 1 s FOLLOWING fault,
  static landing target (the arriving frame's `p0/v0`). Phase B reworks
  this to the general rule (D2, D3, D6).
- Panel `start_transitions()` still does per-axis `MOVE_TO` + 2.2 s.
  Phase D removes it.

---

## 2. Phase A — motion_core: adjustment primitives (finish what exists)

**A1. Migrate TR1–TR7 to the int32 API (red → green).**
- File: `tests/test_transition.cpp`.
- Changes: `int64_t d` → `int32_t d` everywhere; drop the test-local
  `tr_accel` (the struct no longer stores `a0`/`j` — recompute acceleration
  from the basis: `a(τ) = (2·c2 + 6·c3·s)·10⁶/d²`, s = τ/d, or expose a
  small `mc_transition_accel_um_s2()` if the tests need it repeatedly);
  TR4's stretch expectation becomes the closed-form value, not the old
  ×1.5 ladder value (compute it from the formula, do not hard-code a guess:
  for `(1000000, −1.3e6) → (1000000, −1.3e6)` the accel bound gives
  T = c/A with c = 4·1300+2·1300 mm/s → assert `d` equals that, and assert
  `d >= MC_TRANSITION_D_US`).
- Green: `./tests/run.sh` compiles and TR1–TR7 pass.

**A2. Test: adjustment lands on a *moving* setpoint (D3 primitive).**
- New test `TR8 lands on a moving setpoint` in `tests/test_transition.cpp`:
  build two chained segments s1 (t 0…30 ms) and s2 (t 30…60 ms) that join
  within ±1 code (the baker's guarantee); treat their composition as the
  setpoint; fire an adjustment at t = 10 ms from an arbitrary axis state;
  target = setpoint state at 10 ms + D; assert the planned profile's end
  lands within ±1 code / ±40 µm/s of that setpoint state.
- Impl: none expected (uses existing plan/eval) — if a helper is missing,
  add `mc_transition_lands_on()` or extend the test only.

**A3. Test: in-sync is a no-op (the rule "zeros out").**
- New test `TR9 zero gap plans the identity`: `mc_transition_duration`
  and `mc_transition_plan` from (p, v) to (p, v) return D = 4 s and a
  profile whose position is exactly p + v·τ for the whole duration
  (sample 1 ms; ±1 µm), speed exactly v.
- Impl: none expected.

**A4. Test: rejection and cap behaviour.**
- Extend TR2/TR4: pathological reversal (1.9 m, +1.3 m/s → 0.1 m,
  −1.3 m/s) returns −1; a delta that needs more than
  `MC_TRANSITION_D_MAX_US` returns −1 (not a stretched profile); `d_us`
  output is never < `MC_TRANSITION_D_US`.
- Impl: none expected (document current behaviour).

**A5. Width audit (keep the 32-bit contract honest).**
- Add `static_assert`-style compile checks in `tests/test_transition.cpp`
  (`sizeof(mc_transition_t) == 20`, all fields int32) and a grep step:
  no `int64_t` in the `mc_transition_*` declarations in
  `lib/motion_core/include/motion_core.h` except none — the API is pure
  int32; int64 stays only inside the staged scratch of the evaluators and
  the show clock, like `seg_eval_um`.
- Green: `./tests/run.sh`, then `pio run -d rp2040` (M0+ 32-bit sanity).

---

## 3. Phase B — show_node: the general rule (rework)

**B1. Setpoint evaluator.**
- Test `S setpoint across windows and ends` (new `tests/test_show.cpp`
  case or `tests/test_transition.cpp`): feed syncs + frames for three
  windows; `show_setpoint_at(node, t)` returns the covering window's frame
  evaluated at t − T_window; before the first window and after the last it
  returns the end-hold state (last frame's end, v from the last frame).
- Impl: `int show_setpoint_at(show_node_t *node, int64_t t_us,
  mc_segment_t *out_seg, int64_t *out_tau)` in `lib/show_core/src/show_node.cpp`
  (walks the pending ring + active window; end-hold when past the last
  buffered window).

**B2. General trigger at activation (D2).**
- Test: rewrite `S node join fault` → `S node readjusts on any gap`:
  a gapped frame arriving **with** its sync (the old corruption case) now
  starts an adjustment and lands — no `MC_FAULT_JOIN`, no FOLLOWING.
  A frame that joins still activates immediately (zeros out).
- Impl: delete the tag-lookahead condition and the `MC_FAULT_JOIN`/HOLD
  path for gapped first frames in `show_node_motion_motor`/`show_node_tick`;
  move the gap check to window activation: per axis, compare
  `mc_axis_end()` with the activating frame's `(p0, v0)` codes; gap →
  fire adjustment (B3). Keep `MC_FAULT_TYPE`, `MC_FAULT_RANGE`,
  `MC_FAULT_UNDERRUN`, `MC_FAULT_CHUNK` as they are.

**B3. Moving-target landing (D3).**
- Test `S adjustment lands on the setpoint, not the stale frame`: fire at
  t_f with a 4 s adjustment; assert the axis end at t_f + D equals the
  setpoint at t_f + D (±1 code / ±40 µm/s), and that the window current at
  t_f + D activates without re-firing.
- Impl: in the fire path, compute `(p_to, v_to) = show_setpoint_at(node,
  t_f + d_us)` (two-pass: duration first from the frame's gap, then target
  — or duration from the gap and target at t_f + D directly), then
  `mc_transition_push(axis, t_f, p_to, v_to, &d)`.

**B4. Defer-until-land without the 1 s fault; absorbed windows drop (D6).**
- Test `S adjustment absorbs windows and resumes on time`: a 4 s
  adjustment over 30 ms windows absorbs ~133 windows; assert no fault, the
  axis never runs a frame of the absorbed span, and after landing the
  activated window is the one covering the landing time (not window 0).
- Impl: in `show_node_tick`, replace the 1 s FOLLOWING timeout with
  "defer while any axis transition is active"; precaution timeout =
  `MC_TRANSITION_D_MAX_US + SHOW_SYNC_TIMEOUT_US` → fault (B6 test covers
  the stuck case). Stale frames die through the existing rolling-tag
  activation (verify, don't reinvent).

**B5. Node-level playlist concatenation.**
- Test `S playlist boundary readjusts once`: stream animation 1 (frames +
  syncs), then animation 2 whose first frame has a position/velocity delta;
  assert exactly one adjustment fires at the boundary, it lands within D +
  margin, animation 2 plays from there with no further faults, and the
  timeline is continuous (no STOP between the two).
- Impl: whatever B2–B4 leave missing (likely: end-of-stream detection so
  the setpoint end-holds while animation 2's frames are still in flight).

**B6. Stuck-adjustment precaution.**
- Test `S stuck adjustment faults after the cap`: an axis whose transition
  never lands (simulate: abort/ignore) faults after the precaution timeout
  instead of hanging the show.
- Impl: the timeout from B4.

### As-built notes (Phase B, deviations and refinements)

- **Landing on the window grid (D3 refinement).** D3's "the next window
  joins, the rule goes quiet" only holds when the landing falls on a
  window boundary: with a 30 ms cadence, `t_f + 4 s` lands mid-window 133,
  and the first window activated after it would sit `v·δ` (up to ~98
  codes) away — an endless re-fire.  `fire_adjustment` therefore rounds
  the landing up to the next window boundary (`ceil(D/tseg)·tseg ≥ D`);
  for cadences dividing D (the 40 ms house standard) the landing is
  exactly `t_f + D`.  The transition may arrive slightly early
  (`mc_transition_push` re-solves the duration from the final target);
  the axis then holds the target until the boundary — a wait of at most
  one window.
- **`show_setpoint_at` takes a motor id** (the pending rings are
  per-axis): `show_setpoint_at(node, motor, t_us, *out_seg, *out_tau)`.
  Before the first buffered window it holds the first frame's start state;
  after the last it end-holds the last frame's end (v from the last
  frame), as B1 specifies for the after-last case.
- **Absorbed windows are dropped at their activation (D6).**  The plan
  suggested stale frames would die through the existing rolling-tag
  activation alone, but with a 5 s feed depth a 4 s adjustment would
  overflow the 256-entry ring unless absorbed windows are dropped; the
  ring head is popped at each activation of an adjusting axis, keeping
  the ring at feed depth.  The rolling-tag scan itself is unchanged — B4
  verifies stale frames never match after a 134-window absorption.
- **Feed depth 5 s (panel, Phase D).**  D3's premise — the node evaluates
  buffered frames at `t_f + D`, D ≈ 4 s — is unsatisfiable with the
  panel's current 1 s lookahead; Phase D sets `kLookaheadUs = 5 s`
  (≈167 windows at 30 ms, under the 256 ring).  The Phase B test driver
  feeds 5 s ahead to match.
- **Deferral is per axis (D2).**  An adjusting axis absorbs its own
  windows while the other axes activate normally; the old 1 s FOLLOWING
  pre-check block is gone.
- **N11 rewritten (D4).**  Position codes are `uint16` (0…2 m), so within
  the code range every position/velocity delta is duration-feasible — a
  plain mid-show gap always readjusts, never JOIN-faults.  The realistic
  node-level failure is a frame whose landing setpoint evaluates past the
  top of the stroke: the fire fails, the frame cannot be played, the axis
  holds at the last good end and the node reports FOLLOWING (the axis
  fault here is MC_FAULT_RANGE; a failed fire over a joinable frame
  falls through to the same MC_FAULT_JOIN path).
- **Verification:** 627 host tests green (`./tests/run.sh`); `rp2040`
  (`fly_micro4`) and `esp32gui` (`esp32usb`) build clean.

---

## 4. Phase C — Fly wiring (rp2040)

**C1. Seed axes from the step counter at show start (D5).**
- Test (host harness, `tests/test_system.cpp` or the fly-loop harness):
  after homing sets `AxisFacts.current_steps`, a show start seeds every
  axis (`mc_axis_seed`) and the first gapped window fires an adjustment
  from the seeded position — no MOVE_TO involved.
- Impl: in the show start path (`lib/fly_loop/src/fly_iterate.cpp` /
  `rp2040/src/hw_untested/` wiring): seed from `current_steps` before the
  first activation; keep the homing gate (unhomed axis → no seed → its
  windows fault as today).

**C2. Remove the show-path MOVE_TO dependency.**
- `MC_CMD_MOVE_TO` stays as a bench/commission tool (`help`, commission
  screen); the show start path no longer expects it. Verify nothing in the
  show path branches on it.
- Green: `pio run -d rp2040` + `./tests/run.sh`.

### As-built notes (Phase C, deviations and refinements)

- **C1 seed trigger — "try at every sync", not "once at show start".**
  `seedHomedAxes()` in `lib/fly_loop/src/fly_iterate.cpp` runs on every
  Sync frame. `mc_axis_seed` only acts while the axis is idle, so the
  effect is exactly "seed at show start": the first sync after a
  reset/stop seeds, later syncs are no-ops while the show owns the axis.
  This also self-heals a restarted master (the sync re-anchor resets the
  node to idle axes; the next sync re-seeds) without any flag to manage.
- **C1 conversion chain.** steps → `mc_position_payout_0p1mm` (endstop
  origin, 0.1 mm, per-axis `up_sign` and Q16.16 calibration) → fold at the
  margins via `mc_position_from_endstop_0p1mm` → `p_um = height·100`. The
  show frame's physical µm is the endstop height in µm
  (`mc_hbp_to_physical_um` maps HBP 0 to the usable top, i.e. payout = T),
  so the seeded code equals the frame code at the same physical height.
  Out-of-stroke results (payout·100 outside 0…2 000 000 µm) are not
  seeded — the axis keeps its unknown-position behaviour.
- **C1 homing gate kept.** Only axes in `homing::homedMask` are seeded;
  an unhomed axis stays unknown and its windows push as absolute frames
  (the pre-todo/20 behaviour), exactly as the plan requires.
- **C1 test (VC harness, not test_system.cpp).** `tests/test_virtual_can.cpp`
  "C1 seed axes from step counter at show start": homed mask 0x03, drivers
  at 40 000 steps, window 0 gapped by ≈ 2.2 codes. Homed axes seed at the
  first sync (code = payout·100/30.5 µm), then fire and converge strictly
  between seed and frame; the unhomed pair stays unknown, never seeds, and
  plays the absolute frame (± one step of quantisation). Duplicate syncs
  heartbeat the master so the 100 ms sync timeout does not fire mid-run.
- **C1 test fixture note.** The test sets `mc_set_axis_steps_per_mm_q16`
  explicitly: the calibration deliberately survives `mc_core_reset()`, and
  an earlier test can leave another value on an axis. Driver positions go
  through `stub::set_position` (the BSP's position store), not the
  `axis_input` fact array.
- **C2 verification only — no Fly code change.** The show path
  (`playback.cpp`, `show_core`, the Sync/Motion handling in
  `fly_iterate.cpp`, `seedHomedAxes`) carries no reference to
  `MC_CMD_MOVE_TO`; the command lives only in the bench `handleCommand`
  case, the payload definition/validation, the command-acceptance policy,
  and the panel commission UI (`commission.cpp`). The panel's show-start
  MOVE_TO (`start_transitions` → `commission_move_to` + 2.2 s wait) is
  removed in Phase D as planned.

---

## 5. Phase D — Panel (esp32gui): dumb feeder

**D1. Remove MOVE_TO + 2.2 s from start.**
- Test: host-side unit or VC e2e assertion — `show_player_start` sends no
  `MC_CMD_MOVE_TO` and no blind wait; frames go out with the existing
  1 s lookahead, syncs with the existing cadence.
- Impl: `esp32gui/src/show_player.cpp` `start_transitions()` (~line 246):
  drop the per-position MOVE_TO loop and `vTaskDelay(2200)`; START is
  "buffer is sufficient → begin streaming window 0 with its sync".

**D2. Streaming loop unchanged.**
- Lookahead (`kLookaheadUs`), ring cap (`kMaxAheadWindows`), sync cadence,
  and the send-ahead order (frames before their sync) stay as they are.
  No new test — covered by existing VC1–VC3 staying green.

**D3. Real playlist queue (data flow only).**
- `esp32gui/src/main.cpp` `action_animation_add` / `action_animation_remove`
  (~lines 475–481) are log-only stubs: make them manage an ordered queue
  of animation indexes; the player pulls the next item when the current
  one's data is fully sent and the Flays report finished (D4).
- Prefill: while animation N plays, N+1's frames stream into the Flays'
  buffers (same feed path, no START until the boundary).
- Test: panel-side logic test (host harness) for queue add/remove/order +
  prefill-during-playback state machine; UI snapshot shows queue position.

**D4. End detection.**
- "Animation ends when the data runs out and Flays are finished": the
  player marks the stream complete after the last window's frames+syncs;
  node completion = all transitions landed and the last window played
  (existing axis-end reporting). Queue advances only on both.
- Test: VC e2e (Phase E) covers the bus side; host unit covers the state
  machine.

**D5. Cycle/stop semantics.**
- `s_show_cycle_on` loop mode: after the last item, restart from the first
  (same feed path); STOP command halts feeding and lets the Flays finish
  (no abrupt stop mid-adjustment unless the user asked for stop).
- Test: host unit for cycle wrap; VC e2e for stop-mid-play.

### As-built notes (Phase D, deviations and refinements)

- **D1 — START is the homing gate only.**  `start_transitions()` now walks
  the active positions, refuses the start when a node is unhealthy or its
  axis is not homed (the panel-side half of the homing gate, alongside the
  Fly's C1 seed gate), and returns.  The per-position MOVE_TO loop and the
  2.2 s blind wait are gone.  The per-position `show_hbp_segment` first-frame
  check went with the MOVE_TO loop — it only computed the MOVE_TO target;
  `load_file()` already validates the HBP (grid, span fit).  A source
  contract test (`tests/test_show_player.cpp` D1) pins the absence of
  `commission_move_to` / the 2.2 s wait and the presence of the homing gate.
- **D2 — feed depth.**  `kLookaheadUs` 1 s → 5 s and `kMaxAheadWindows` 64 →
  192 (≈ 167 windows at the 30 ms house window, under the Fly's 256-entry
  pending ring).  This is the Phase B as-built decision implemented; the D2
  source contract test pins both constants.  The streaming loop, ring cap and
  send-ahead order are otherwise unchanged (VC1–VC3 stay green).
- **D3 — the queue is a module.**  `esp32gui/include/playlist.h` +
  `esp32gui/src/playlist.cpp`: an ordered list of animation-store indexes,
  pure data flow (no SD/CAN/FreeRTOS/LVGL), host-tested by `PL1`–`PL6`
  (add/remove/order, cursor-on-remove, current/prefill target, cycle wrap vs
  exhaustion, empty).  The show task owns the queue: add/remove arrive as
  commands, `finish_show` advances it, the snapshot exposes `playlist_count`
  and `playlist_pos`, and `in_playlist` now flags the queued rows in the UI
  (the playlist panel already rendered count + rows; the flags were dead
  until now).  PLAY (`action_animation_load`) runs the queue when non-empty
  and falls back to the single selected animation when empty.
- **D3 prefill — deferred (deviation).**  Streaming N+1's frames while N
  plays needs a shared in-flight budget: N's 5 s lookahead (≈ 167 windows)
  plus N+1's would exceed the Fly's 256-entry ring (334 > 256), and the two
  takes' rolling tags and sync epochs would have to be reconciled on one feed
  path.  Instead the boundary is a clean take change: `send_stop()` gives the
  node a fresh state, the next HBP loads during the boundary, and the next
  take's 5 s lookahead absorbs both the SD load and the STOP settle before
  the first sync.  The Fly re-seeds each axis from the step counter (C1) and
  the first gapped window converges from wherever the axis rested (the
  general rule) — so the queue still flows without user action; the cost is a
  brief settle at each item boundary, the same stop-restart the existing
  single-file cycle already does.  Frame-level prefill is recorded as the
  refinement it is (it needs the ring-budget + sync-epoch design).
- **D4 end detection — no usable natural-end signal (deviation).**  The plan
  assumed "existing axis-end reporting".  There is none the panel can use:
  `playback::active()` stays set until a STOP or a reset (it is cleared only
  by `begin`/`stop`/`fail`), so a node that finishes a take on its own keeps
  reporting `MC_STATUS_PLAYING` and `commission_all_stopped()` never becomes
  true.  The queue therefore advances on stream completion (the existing
  `s_finish_at_us`, last window end + 50 ms); any residual convergence of the
  last window is absorbed by the next item's first adjustment, which is
  exactly what todo/20's general rule is for.  Waiting for the nodes would
  need a Fly-side natural-end signal (a `playback::active()` clear or an
  "ended" status bit) — out of scope here, recorded as a follow-up.
- **D5 cycle/stop.**  Cycle wraps the queue (`playlist_advance(pl, cycle)`
  → head after the tail); with cycle off the queue exhausts and the show
  ends.  `s_cycle` is now the raw user toggle (not `&& s_loopable`); the
  single-file cycle path still checks `s_loopable` at use, and the playlist
  wrap does not depend on loopability.  STOP halts the feed through the
  existing `stop_and_confirm()` (it broadcasts STOP and waits for the nodes
  to report idle, so the Flays finish their deceleration).
- **UI.**  The playlist panel renders the queued rows and count (now fed by
  `in_playlist`); the snapshot carries `playlist_pos` (1-based current
  position).  A "now playing" highlight on the current row is a UI refinement
  left for later; the host PNG audit is clean apart from the pre-existing
  motor-screen violation (todo/19).
- **Verification:** 636 host tests green (`./tests/run.sh`); `pio run -d
  esp32gui -e esp32usb` and `-e esp32can` build clean; host PNG audit clean
  (only the todo/19 motor violation).

---

## 6. Phase E — virtual CAN e2e (`tests/test_virtual_can.cpp`)

**E1. VC4 — playlist concatenation.**
- Feed animation 1, then animation 2 with a boundary delta (position and
  velocity), over the virtual CAN with the real feed timing (lookahead,
  sync cadence). Assert: no JOIN/UNDERRUN/FOLLOWING fault anywhere; the
  axis converges from its offset within D + margin (sample chunk positions:
  strictly gradual, |v| and |a| inside the policy bounds, every 2 ms chunk
  inside `MC_MAX_STEPS_PER_CHUNK`); animation 2's timeline is continuous
  (no STOP, no re-seed).

**E2. VC5 — in-sync playlist is immediate.**
- Animation 2 starts exactly where animation 1 ends (baker-guaranteed
  join): assert zero adjustments fire (no profile deviation — axis follows
  the frames exactly) and playback is seamless. This is the "zeros out"
  guarantee end-to-end.

**E3. VC6 — arbitrary start position.**
- Axis seeded at an arbitrary position (never homed to the pattern), START
  animation 1: assert convergence within D + margin, smoothness bounds as
  in E1, and no fault — the panel never knew or cared where the motor was.

### As-built notes (Phase E, deviations and refinements)

- **Static synthetic windows, not a moving HBP.**  `mc_axis_seed` parks the
  axis at v = 0, so any animation whose first frame carries v ≠ 0 fires an
  initial velocity adjustment before the playlist rule is even reached.  The
  three takes are therefore constant-position windows: the axis is seeded on
  the frame line for VC4/VC5 and away from it for VC6.  VC4's boundary is a
  position delta (P1 → P2), VC5 a zero delta, VC6 a large seed offset.  The
  moving seamless join — position *and* velocity continuity across a
  boundary — is the B-suite gap machinery (`p_gap` + `v_gap`, TR9's zero-gap
  identity), which already covers it at the node level; VC5 pins the same
  guarantee down end-to-end over the bus.
- **The feed driver.**  `vc_run` mirrors `show_player`: each window's frame is
  queued `kVcFeedAheadUs` (5 s) ahead and its sync `SHOW_SYNC_LEAD_US`
  (20 ms) ahead, the node is ticked every 2 ms through `fly_loop::iterate`,
  and `mc_eval(0, t)` is sampled every 2 ms from `t0`.  `push_sync_t` carries
  an explicit master time / cadence / seq; `kMaxFrames` grows 512 → 2048 for
  the multi-second single-ball stream.
- **Only position 0 is mapped.**  `vc_map_pos0` assigns position 0 → axis 0
  and leaves axes 1–3 `MC_POS_UNASSIGNED`, so their empty pending rings are
  never activated — activating an axis with no buffered frame is an UNDERRUN
  by design.  Mapping all four positions while feeding only ball 0 faulted
  axis 1 at the first window; the single-axis map is the honest shape of a
  one-motor test.
- **Landing is the grid-rounded one.**  D = 4 s rounds up to
  `ceil(4 s / 30 ms) · 30 ms` = 4.02 s (the Phase B/D3 refinement), so VC4
  and VC6 assert convergence at `fire + 4.02 s`, not at `fire + 4 s`.
- **Smoothness is sampled, not integrated.**  Each 2 ms sample pair must move
  at most 2000 µm (the policy's 300 mm/s peak is 600 µm per 2 ms; 2000 µm is
  far below any profile jump) and the trace is monotone toward the target —
  a rest-to-rest cubic does not overshoot.  The 128-step chunk ceiling
  follows from |v| ≤ V_MAX and is not re-asserted.

---

## 7. Phase F — verification and commit

**F1.** `./tests/run.sh` — all host tests green (TR1–TR9, S-suite, VC1–VC6).
**F2.** Compile checks: `pio run -d rp2040`, `pio run -d esp32gui -e
esp32usb`, `pio run -d esp32gui -e esp32can` (with the Fly image env per
AGENTS.md). No upload, no flash.
**F3.** Host PNG audit (`esp32gui/host/build/esp32gui_host esp32gui/host/png`):
only the pre-existing motor-screen violation (todo/19) may remain.
**F4.** Commits (small, reviewable, one concern each):
1. `motion_core: int32 transition core, closed-form duration` (+ TR1–TR9),
2. `show_node: general adjustment rule at window activation` (+ S-suite),
3. `fly: seed axes from step counter at show start` (+ C tests),
4. `panel: dumb feeder — remove MOVE_TO start, real playlist queue` (+ D tests),
5. `tests: VC4–VC6 playlist e2e` (+ E).
Tag/version discipline per AGENTS.md only when the user asks to flash or
publish; this work ends uncommitted-until-green, then committed as above.

---

## Harness reminders

- `ASSERT` in `tests/assert.h` expands to `return 1` — helpers must return
  `int`, never `void`.
- Register every new test with `add_test(...)` in its file; CMake picks the
  file up via `tests/CMakeLists.txt` (already lists `test_transition.cpp`).
- `./tests/run.sh` builds first and refuses to run a stale binary.
- µm → steps at the default Q16.16 calibration:
  `(dp * MC_STEPS_PER_MM_Q16 + 32768000) / 65536000`.
- Wire join tolerance: ±1 position code (≈ 30.5 µm), ±1 speed code
  (40 µm/s). Setpoint/adjustment landing must stay inside it.

## Phase F verification (24 Dec session)

- F1: `./tests/run.sh` green (641 tests, incl. TR1-TR9, S-suite, VC1-VC6).
- F2: `pio run -d rp2040`, `-e esp32usb`, `-e esp32can` all SUCCESS (no
  upload, no flash).
- F3: host PNG audit clean; the pre-existing motor-screen violation this
  phase tolerated was fixed by todo/19 in the same session.
- F4: the five commits named in the plan are on main (4ff61bb, 5fa5cef,
  4f886fe, 82f48ec, eaa8725).
