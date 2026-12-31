# Panel animation playback is completely broken

Status: resolved — precaution fixes (9eba1f4/ac78134/aeffdd9) confirmed on HW, with
later geometry-push (todo/36) and show-convergence (todo/55) fixes verified on
v0.1.117 (full sine sweep, in-band, no endstop contact). Operator: fixed.
Group: panel-animation (esp32gui SHOW / SD animation library)

## Observed (reported by user, 22 Dec; no webapp is involved)

- Animation playback does not work at all and ends with an error.
- Files are now on another page and not in the library: SD `.hbp`
  files do not appear where expected.
- Loading is super slow.
- Cannot add several files to be played as a playlist.

## Lessons learned — incident #2 (28 Dec, after v0.1.106)

v0.1.106 was flashed and HW-tested; the pre-play gate worked (play before
double-home refused), HOME ALL X2 stored spans, `golden_sine.hbp` loaded —
and AX1/AX2 still drove into the endstop. Post-incident fly counters:
`pos 0 = 3764, 1 = 696, 2 = 428, 3 = 3335` steps.

### Root cause (read from unmodified production code)

- The **only** push of wiring sign, span and floor into `motion_core` is
  `fly_loop::axisFacts()` (`fly_iterate.cpp`), and it is called for
  `Jog`/`MoveTo` command frames only. A show is SYNC plus motion frames and
  never sends those, so the show path ran with default `hw_sign = +1` and
  `span = 0`: the `mc_step_chunk` clamp was inert and no sign correction
  happened. The precaution logic was correct and wired to a chokepoint the show
  never passes through.
- Contributing: the Fly is **stateless by design** — it has no persistent
  memory; the panel is the only persistent store (span NVS, config v2).
  The node receives geometry only when the panel sends a geometry frame
  (`can_node.cpp` `apply_geometry` → `playback::set_geometry`), and the
  panel sends it only on assign/span-change events, never after a node
  reboot or at show start.  After a flash the node therefore ran the
  default nominal 2000 mm stroke while the stored bench spans are
  1433-1525 mm: a pattern baked for the nominal stroke commands positions
  up to ~450 mm beyond the real endstop.  The stored span was never
  "lost" — it was simply never carried to the enforcing layer.

### Host reproduction (test-first, against unmodified production code)

`tests/test_show_endstop.cpp`, "SE1 show never leaves the real band":
boot the production node loop, stream one show SYNC through the CAN path
(no jog/move-to ever arrives), then drive the show's own primitives —
`mc_hbp_segment_to_physical` with the playback module's production-default
nominal geometry, `mc_trajectory_push`, `mc_step_chunk` — as 41 join-compatible
windows climbing the wire scale toward ~1900 mm.

- **Unmodified code: the test FAILS.** 41/41 windows accepted (no clamp),
  commanded travel 49514 steps ≈ 1944 mm against a band limit of 36723
  steps ≈ 1462 mm — the endstop command seen on the bench, ~480 mm past the
  band edge.
- With the per-iteration fact push (below) the clamp engages, travel stays
  inside the band, and the same test passes.

### Lessons

1. **Precaution invariants belong at a chokepoint every motion producer passes
   through, or on a periodic push inside the control loop** — not inside a
   command decoder that some producers skip. Per-frame pushes miss frame
   kinds; a per-`iterate()` push cannot.
2. **Optimistic fallbacks are unsafe defaults.** "No span info → nominal
   2000 mm" turned unknown geometry into permission to run past the real
   endstop. Unknown span must refuse motion, not guess the large value.
   The node is stateless and the panel is its persistent memory, so the
   panel must keep the node updated: push geometry/posmap/span on node
   (re)boot and at show start, not only on assign/span-change events.
3. **Defence-in-depth holes align where two layers each assume the other
   clamps.** The panel gate checked that spans exist; the node clamp trusted
   facts that were never pushed. Each enforcing layer must be proven at its
   own layer.
4. **658 green tests coexisted with a live endstop path** because no test
   drove the show path with un-pushed facts. Every motion/precaution fix must
   ship with a host repro that fails against the previous code. SE1 is the
   first such test; keep the pattern.
5. **Reproduce at the layer where the property lives.** The show engine's
   join/adjust machinery made an end-to-end host run a maze of faults; the
   endstop property is at the `motion_core` boundary (push + step_chunk),
   and SE1 tests exactly that boundary.
6. **A loaded show is not a protected show.** "loaded golden_sine.hbp …
   finished" said nothing about the band. Telemetry must report per-axis
   max commanded position against the band.

### Rules going forward

- Any change to the motion path ships with a host repro that fails against
  the previous code.
- Node facts (hw_sign, span, floor) are pushed into `motion_core` every
  `iterate()`, before playback polling — not per command frame.
- Animation and any multi-motor command refuse to run when a motor has
  no range. A manual command to one motor runs as requested when the
  range is unknown, and stays inside the stroke when the range is known.
  The 2000 mm authoring scale is never a stroke. A take that fits the
  stored range plays as authored; a larger take is scaled down to the
  stroke (`FR-MOT-017`, todo/40, todo/41).
- The Fly is stateless: the panel is the only persistent memory and must
  keep the node updated (geometry, posmap, span) on node boot/reconnect
  and before play (todo/36).

## Next step

1. Fix: per-iteration fact push in `fly_loop::iterate()`; SE1 green; full
   host suite; rebuild `fly_micro4_katapult`.
2. Tag per discipline (v0.1.107), flash panel and Fly from the tagged
   commit, HW re-test: HOME ALL X2, then `press play golden_sine.hbp`;
   in-band playback, no endstop contact; record in `doc/bench/`.
3. Close items 1-3 here once HW-verified; items 4-5 live in todo/34 and
   todo/35.
