# Panel animation playback is completely broken

Status: open (safety fixes 9eba1f4 / ac78134 / aeffdd9 host-verified; awaiting HW re-test)
Group: panel-animation (esp32gui SHOW / SD animation library)

## Observed (reported by user, 22 Dec; no webapp is involved)

- Animation playback does not work at all and ends with an error.
- Files are now on another page and not in the library: SD `.hbp`
  files do not appear where expected.
- Loading is super slow.
- Cannot add several files to be played as a playlist.

## Next step

Trace the panel path end-to-end: `animation_store_refresh()` (SD scan,
`read_meta`), UI library/playlist state in `esp32gui/ui/ui.cpp`,
`action_animation_add/remove/load()` and the show player
(`show_player_start`). Confirm on hardware/serial log: is loading refused,
does the SD scan find files, and does playlist state survive a refresh?

## Trace (24 Dec session)

- Library: `animation_store` scans `/sdcard/animations` for `*.hbp`, skips
  hidden/AppleDouble entries, validates the HBP3 header ("HBP" + 0x03) and
  reads duration; HBP2 files are listed but invalid by design after the HBP3
  switch. The library lives on the ANIMATIONS screen; the SHOW screen carries
  the playlist - the "files on another page" report matches that split, not a
  scan failure.
- Playlist: the queue is a module (`esp32gui/src/playlist.cpp`, PL1-PL6 host
  tests); add/remove/cycle are wired (`action_animation_add/remove`,
  `in_playlist` flags feed the UI), so "cannot add several files" is fixed by
  the todo/20 Phase D rework.
- Loading: `load_file` reads the whole take into PSRAM once and validates
  grid + span before playback; the 2.2 s blind wait and per-position MOVE_TO
  are gone (Phase D). "Super slow" has no remaining code path I can identify
  without the panel; the boundary settle at playlist changes is the recorded
  Phase D deviation.
- Playback error: the current failure surfaces are the explicit `set_error`
  strings ("window plan failed", "CAN TX queue stalled", "node fault during
  show") plus load_file's messages; the 22 Dec error predates the Phase C/D
  rework. Reproduce on the panel with the serial log and read which error
  fires before changing code.

## HW session findings (serial bridge + Fly USB console)

### Resolved / fixed this session

- SD library replacement is healthy: 5/5 HBP3 uploads via
  `/api/animations` return `{"status":"ok"}`; the API lists all 5 as valid
  with correct durations. The earlier `{"error":"csrf"}` failures were an
  artifact of the token extraction in the curl session (the page has 6 CSRF
  inputs; `tr -d 'value="'` ate characters of the hex token), not a panel
  bug.
- "Cannot add several files": regression from `788e64a` (library split onto
  the ANIMATIONS screen dropped the per-row `+` button; `on_anim_add`
  became dead code). Fixed in `f7f84cf`: `+` on every valid library row,
  none on invalid ones. Host PNG audit clean; HW confirmation pending.
- The play safety gate works: playing before homing was refused
  (`[anim] HOME required: board 0 axis 2; play refused`), and after HOME
  ALL the show loaded and ran to `finished`.
- "Super slow": no remaining code path identified; needs a timed HW
  measurement of LOAD SELECTED before any further claim.

### Bugs found (process in this order)

1. **SAFETY - show playback can drive axes into the endstop; the node has
   no range clamp.** Evidence: after `play golden_sine.hbp` the Fly console
   reported commanded positions `pos 0 = 1469, pos 1 = -1470,
   pos 2 = -1472, pos 3 = 1470`; the user observed AX1/AX2 physically at
   the endstop. Code path: `lib/playback/on_motion()` maps the HBP segment
   to physical 0..L_min (`mc_hbp_segment_to_physical`) and `poll()` sends
   `chunk.steps[i]` to `timed_chunk()` with **no** comparison against the
   stored span or any safe range. `pattern_check` validates a pattern only
   against its declared span; nothing validates the bench's real per-axis
   range before play.
   **Confirmed mechanism (code read):** show chunks are computed in a single
   convention - `mc_step_chunk` evaluates µm and converts with
   `mc_um_to_steps_axis` (motion_core.cpp:1701), which is calibrated
   (`g_steps_per_mm_q16`) but has **no up_sign**; `stepper_axes::timedChunk`
   then feeds the int16 delta straight to FastAccelStepper. The jog and
   move-to paths apply the per-axis `up_sign` (fly_node.cpp:126,160);
   the show path does not. On a sign-inverted axis the show therefore runs
   opposite to the pattern - into the endstop - while jog on the same axis
   behaves correctly. This is the coordinate mix the operator reported.
   Fix direction (operator-specified convention): one coordinate system
   where **0 = endstop with margin, negative = endstop zone, playable =
   0..y**. The node must refuse or clamp any commanded target outside
   [0, y] (fault the segment, report); the panel gains a pre-play gate that
   checks each assigned axis's pattern mm range against its stored span.
   Host tests for both.
2. **SAFETY/COORD - the step-sign convention is not identical across
   steppers.** Three sign sources exist and can disagree: hardcoded
   `kAxisUpSign[]` (`lib/homing/src/homing.cpp:445`), the per-home
   `direction` override persisted in the node config (`fly_node.cpp:258-260,
   418-419`; panel DIR+/DIR- commands, `main.cpp:211`), and panel config v2
   `axis_up_sign[]` (`config_store.cpp:158`). The observed +-1470 symmetry
   (identical physical excursion with opposite signs on different axes) is
   the signature of mixed signs. Additionally, after re-homing the node
   `pos` values did not change while the operator saw the home position: the
   step counter is not a reliable position reference, yet the show seeds
   playback from it (`show_player.cpp:281`, "seeding from step counters").
   **Confirmed:** motion_core axis state carries per-axis calibration but no
   sign; signs live in three places (homing `kAxisUpSign[]`, the persisted
   per-home direction override, panel config v2) and the show path reads
   none of them. Fix: normalise at exactly one hardware boundary - invert
   the stepper direction per axis at init/home so the raw counter equals
   the convention on every axis - or route every crossing through one
   conversion helper; delete the other sign applications. Home must reset
   the reference. Related UI naming: todo/23 (DIR+/DIR- -> Normal/Revert).
3. **PROCESS - no pre-play safety check.** Neither pattern_check nor the
   panel validates the pattern range against the stored span before play;
   the assistant also pressed play without verifying calibration. Covered
   by the fix in item 1.
4. **OBS - CAN resilience during a 1 s show:** ~22 `resend group` warnings
   and error counters `err=4 bus=4` (baseline `bus=1 err=1`). Playback still
   completed; separate investigation, not safety-critical.
5. **OBS - serial push of SD-installed images/commands is still missing**
   (deferred follow-up todo from the previous session).

## Fixes landed (host-verified; HW re-test pending)

- **9eba1f4** motion_core: one convention<->hardware crossing. Per-axis
  hardware crossing sign (`mc_set_axis_hw_sign`, default +1); the crossing
  is applied only inside `mc_um_to_steps_axis` / `mc_steps_to_um_axis`.
  `mc_step_chunk` faults `MC_FAULT_RANGE` for a target outside the band
  instead of driving the axis into the endstop.
  `fly_iterate::axisFacts` pushes `hw_sign = -up_sign` and the playable
  band from the same homing truth the planners use. Host test E-SGN.
- **ac78134** playable band = persisted span minus the bottom safety
  margin: `[top_margin, top_margin + l_axis]` in the show's from-endstop
  coordinates, where `l_axis` is the double-home span persisted on the
  panel until the next double home (top+bottom margins deducted);
  fallback is the node's own `spanTurns` end-to-end minus the bottom
  margin. New per-axis floor (`mc_set_axis_floor_um`).
- **aeffdd9** panel pre-play gate: `pc_play_spans_complete()` and
  show_player refuse the load when an assigned board axis lacks its stored
  double-home span ("run HOME x2 before play"). Host test R6-G5.
- Follow-ups split out: todo/34 (CAN resend storm), todo/35 (console
  replay/push).

Operator convention (confirmed 28 Dec): 0 = endstop with margin, negative
= endstop zone, playable = positive 0..y downward. Inverting a stepper is
the direction-pin polarity, applied at the single crossing; no mixed +/-
coordinates anywhere outside it.

## Next step

1. Tag the chain (f7f84cf -> aeffdd9) v0.1.106; flash panel and Fly from
   the tagged commit.
2. HW re-test of the same bench show: (a) play before double-home is
   refused by the gate; (b) after HOME x2 on all axes, golden_sine plays
   inside the band with no endstop contact; (c) a pattern beyond the band
   faults MC_FAULT_RANGE and stops the show. Record in doc/bench/.
3. Close items 1-3 here once HW-verified; items 4-5 live in todo/34 and
   todo/35.
