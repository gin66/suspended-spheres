# Show-path hardening — work plan

Tracking the fixes and design changes agreed after the `5acb16b` review.
Keep this file and the task list in sync; tick items only after the host
tests pass.

## HBP2 parser

- [x] Validate wire-field bounds at load: `n <= 255`, `dt_ms <= 65`
      (`dt_ms*1000` must fit `uint16`), and `window_ms` long enough to carry
      `1+balls` frames inside the 60 % bus budget. Reject with a clear error.
      Test: S10.
- [x] Make block-table size/offset arithmetic 64-bit so crafted headers
      cannot overflow the `uint32` products.
- [x] Make the CRC32 table compile-time / init-once thread-safe
      (function-local static).

## Show node

- [x] Validate the sync sequence and drop duplicate/older sync frames so
      `window_start` cannot rewind. Test: S11.
- [x] Replace the fixed 2-deep pending array with a ring.
      `SHOW_PENDING_RING = 256` (~24 KB); the master caps its lookahead at
      `RING × window_ms`. Test: S12.
- [x] Bound the first-order drift correction (2 ms per sync). Test: S16.
      "Anchor-only" becomes relevant once send-ahead lands.

## Show player / concurrency

- [x] Read `s_status.state` under `s_lock` in the cross-task accessors
      (`show_player_running`/`playing`).
- [x] Move the 121-frame CAN burst out of the show task. A static 256-frame
      TX queue and a `can_tx` worker (core 0, priority 4) drain at bus speed;
      `can_transport_send_timeout` now means "queued". A STOP fits behind at
      most one window (~16 ms). esp32usb builds.

## Protocol

- [x] Wire ID map: bit 10 = 1 motion (`field<<3 | window`), bit 10 = 0
      control (`type<<6 | board<<1`, board 31 = all). Katapult IDs decode to
      reserved types and stay illegal. DRUM is one frame with 4 × 12-bit
      circumferences. Tests I1–I10, P4/P12, S4/S15 updated. 205 host tests.
- [x] Miss report: 4 motors × 8 rolling tags + group id in one 8-byte frame
      (S17). The node accumulates tag receipt and sends the group report on
      the tag wrap; the panel maps `group·8 + tag` and re-sends clear
      (window, position) frames whose sync has not gone out. On resume the
      first partial group is dropped by both sides; full groups align.
      Docs: §4.5. Node send and panel resend compile in rp2040/esp32usb.
- [x] Pause/stop acknowledgement: after the STOP broadcast the panel waits up
      to 100 ms for every reported node to be idle (`commission_all_stopped`);
      offline nodes are ignored. The hardwired E-stop remains the safety path.
- [x] Send-ahead: both sides DONE. Node: 256-deep ordered queue, tag match
      at the on-time sync (look-ahead ≈ 7.7 s at 30 ms). Panel: window W
      frames at T_W − 1 s, sync at T_W − 20 ms; resume re-sends the buffer.
      Node group miss send and the panel resend (`resend_miss`) are in.

## Calibration / stroke

- [~] Add a global default drum circumference (or diameter) plus a per-motor
      override, persisted in NVS (config schema bump); derive per-axis
      steps/mm Q16.16 at runtime.
      DONE: `mc_set_axis_steps_per_mm_q16` / `mc_um_to_steps_axis` /
      `mc_steps_to_um_axis` (S13); `mc_steps_per_mm_q16_from_circumference_0p1mm`
      (S14); config v3 fields `drum_circumference_0p1mm` +
      `drum_override_0p1mm[]`, `config_store_set_*` / `config_store_drum_*`,
      v2→v3 migration (G3); PARAM/DRUM transport (`mc_pack_param_drum`,
      S15), panel send after ASSIGN/POSMAP, node apply in `can_node::tick`;
      CONFIG screen "drum circ. mm" control (global) wired to
      `config_store_set_drum_circumference` + resend, host PNG reviewed.
      Remaining: a per-motor override control (API/config exists; UI only
      edits the global value).
- [x] Replace the fixed `MC_STEPS_PER_MM_Q16` in the node path with the
      per-axis calibration. `mc_trajectory_push`/`mc_step_chunk` use the
      axis conversion and the node applies the PARAM/DRUM value (0 or
      out-of-range falls back to the default).
- [~] Top→bottom→top run in one spool direction (top stop → bottom
      turnaround → top stop) to measure `N` rotations; thread length
      `L = N·C/2` and one-way stroke = `L`. DONE: node span field and
      `span <axis> <turns>` console command; the homing cap is
      `(N + 1) × 3200` steps and the timeout the search time + 10 s.
      Remaining: the measurement run, the panel PARAM/CAL frame and the UI.
- [ ] Panel UI shows each motor's endstop-to-endstop rotations/stroke;
      regenerate the host PNGs and keep `layout audit: clean`.

## Bench

- [x] Gated bring-up spec: `doc/bring_up_test_spec.md` (gates 0–7, one new
      variable per gate, pass before proceeding). Gate 5 is a five-node
      zero-failure run; boards 6–30 stay host-covered.
- [x] Gate 0 host gate passed 2026-11-18 at `cb04db5`: 206 tests then
      (suite now 209), golden sine clean, `layout audit: clean`, WASM parity
      OK. Gates 1–7 wait for hardware.
- [~] Gate 1 in progress 2026-11-18: scan/stats/moves/run-stop/monitor pass;
      AX0 (c50) homes after a coil-pair swap; AX2 (c100) homes. AX1 (c30)
      needs a stronger thread and a stop that does not touch the thread: the
      thread parted at the stop, where `T_stall/r` is ~3.3× the c100 tension.
      Gate 2 is blocked on a second Fly.
- [x] Tabled: CAN-sender / 30-board gate 5R (no PC CAN interface; run it
      only if the hardware or tooling appears).
- [~] Stress test plan written (`tmc2209_characterization.md` §15): two
      endstop→endstop runs for the span reference, 1 h at max speed, then the
      stop delta; acceptance set from the data. Execution needs hardware and
      a `doc/bench/tmc2209/<date>-<motor>-stress-01/` record.
- [x] Cancelled the load-direction/high-acceleration experiments: the thread
      is the peak load at the homing stop (`T_stall/r`), and an under-rated
      bench thread parted at the stop. No dynamic tests on an under-rated
      thread; the thread rating and the stop design are per axis.

## Bus budget / tests / docs

- [~] Recompute whitepaper §3.3/§4.6. DONE: `mc_bus_load_percent_with_overhead`
      now adds the §4.6 overhead (50 Hz sync + 30×1 Hz status + 30×1 Hz
      health = 110 frames/s → 53/49/36/40/37/27) instead of 350; test B3
      updated. Remaining: fold in the miss report (~1.3 %, send/resend is
      implemented) and the CAL cadence once CAL exists.
- [x] Host tests: S10–S17, R6-G3 and **SYS1** (virtual CAN, 30 boards in
      turn, ppm drift + a clock step, send-ahead + sync timing) are in. The
      harness found two real bugs, both fixed: motion frames were dropped
      before the first sync (send-ahead), and `mc_trajectory_push` re-rounded
      `step_pos` per window instead of carrying the sub-step remainder. The
      drift step response is now proportional with a deadband. 209 tests.
      Remaining: CAL decode test.
- [~] Docs. DONE: `Fly_Micro4_addressing` (type 9 `MISS`, `DRUM`),
      `motion_streaming_whitepaper` §4.5/§4.6/§4.9, `motion_streaming_tdd`
      §12.1 (S10–S17, SYS1), `memory_map` §6, `esp32gui_ui_design` (drum
      control), `tmc2209_characterization` §15 (stress plan),
      `mechanical_analysis` §4/§5/§8 (doubled drive and thread stall force),
      `RISK.md` #20 (thread at the stop). Remaining: `doc/bench` execution
      records.

## Parked

- [x] 11-bit mm + 5 spare-bit max-stroke reference — parked by request; the
      16-bit position code stays.
