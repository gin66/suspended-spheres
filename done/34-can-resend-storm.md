# CAN resend storm during show: err=4 bus=4 vs baseline bus=1 err=1

Status: resolved — root-caused and fixed on host (30 Dec 2026), HW-confirmed
on v0.1.114 the same day (see Close-out). The node finalized the show-miss
group on EVERY tag-0 frame, but a window carries one frame per axis, so
window 0's second-to-fourth axis finalized the group spuriously
(single-axis masks), each bogus report triggered a resend (tag-0 frames
included, which finalized again) — the self-feeding storm of the 30 Dec
bench shows (SYNC_LOST / FOLLOWING faults, err/drop growth). The group now
finalizes once per 8-window cycle (an axis that has seen tag 7 wrapping).
Host repro PM14 red against the old code; suite 698 green. Bench re-test on
v0.1.114: storm dead — three shows, at most one bounded MISS+resend (a real
loss, correctly reported and recovered), no fault cascade, no node queue
drops.
Group: bus (resilience)

## Observed

- 2026-12-28 bench (panel v0.1.105, Fly v0.1.97 node): during the
  golden_sine playback the panel logged ~22 `[W][show] resend group N
  board 0` warnings and the status line moved from the idle baseline
  `bus=1 err=1` to `err=4 bus=4` with `st=1 tec=5 rec=0 arb=0`. The show
  still finished, but the resend storm indicates the node missed or
  rejected sync/motion frames under load (todo/18 HW session,
  /tmp/panel_serial.log).
- The same session also hit the precaution incident (axis ran into the
  endstop); that part is fixed by the motion_core crossing/clamp work
  (commits 9eba1f4, ac78134) and the panel pre-play gate (aeffdd9). This
  todo is the residual bus-resilience question only.

## Scope

1. Reproduce with a fresh build and capture the CAN error counters
   (`st= tec= rec= arb=`) before/during/after a 30 s show.
2. Decide whether the resend path is too aggressive (group resend window,
   retry cap) or the node RX path drops under playback load (queue depth,
   sync ordering).
3. Baseline a no-show idle run for comparison; record in doc/bench/.

## Acceptance

- A 30 s show on the 4-axis bench ends with `tec/rec/arb` back to baseline
  (no growth) and at most a small bounded resend count, or the resend
  policy is changed and host-tested (tests/test_bus*.cpp) with the new
  behaviour documented.

## Close-out (30 Dec 2026, bench, fly v0.1.114 / panel v0.1.113)

- Fix: commit `70443ea` (tag v0.1.114) — `lib/playback/src/playback.cpp`
  finalizes the show-miss group only when a tag-0 frame arrives after the
  group has seen tag 7 (axis wrapped 7→0): one finalize per 8-window cycle.
  Helper `group_seen_tag7()` (OR of `s_rx[]`, test bit `SHOW_MISS_TAGS-1`).
  Host repro PM14 (`tests/test_playback_module.cpp`) red against the old
  code, green after; PM3 + send-miss updated to the wrap contract. Suite:
  698 green (`./tests/run.sh`, re-confirmed at close-out).
- Bench baseline (storm era, v0.1.113, same day, earlier): two show runs
  logged 166 and 348 `MISS board` + `resend group` pairs. The first masks
  were the single-axis fingerprint (`01 00 00 00`, `00 01 00 00`,
  `00 00 01 00` at groups 0/1/2 — window 0's spurious finalizes); both runs
  ended `fault board 0 state 5 flags 0x20` + "node fault during show"; the
  fly logged drop +130 (node RX queue overflow from the resend flood).
- Bench verification (v0.1.114, build 1798634252 dirty 0; panel v0.1.113;
  all four axes homed in-session; show `sine_1p45m.hbp`, 120 balls /
  1200 windows / 36000 ms, 4 of 120 positions active; 3 runs):
  - Run 1: finished (41 s); exactly one `MISS board 0 group=64 ctr=64
    ff bf ff ff` + one `resend group 64 board 0` — a multi-axis mask
    mid-show (window ~520), i.e. one real single-window loss, reported
    once with its exact mask and resent once. No fault; state back to
    IDLE; all four axes moved.
  - Run 2: one intermittent `FOLLOWING` fault at 11.6 s with no MISS or
    resend activity before it — a different failure mode, recorded as
    todo/55 (not this storm: no resends were involved).
  - Run 3: finished; zero MISS, zero resends, no fault; all four axes moved.
  - All runs: `tec/rec/arb` back to baseline (0/0/25), fly `drop=0`,
    panel `txfail=0`.
- The single bounded MISS+resend of run 1 is the fixed behaviour working as
  designed: a real loss is reported once with its exact mask and recovered
  by a targeted resend; there is no feedback loop. The storm (hundreds of
  reports, blocking 5 ms resends starving the send-ahead, fault cascade,
  node queue drops) is gone.
- Acceptance met: every show ends with `tec/rec/arb` at baseline and at most
  one bounded resend; the new behaviour is host-tested (PM14) and documented
  here.
- Recorded, not this todo's scope:
  - The CAN counters still grow under show load — fly can2040 RX stalls
    (`err`, ~2% of frames) and panel TWAI bus errors (~4–6% of frames). The
    storm-era runs show the same rates, so this predates the fix and is a
    bench/bus-load characteristic, not a resend-storm residue. The show's
    miss/resend net caught run 1's loss. See todo/55 (frame loss as a
    candidate trigger) and the handover.
  - AX1 (the "show-no-move" question) moved in all three verification runs
    (counter 1469 → 8050 → 24017 → 37000 across runs); the no-move did not
    reproduce once every axis was freshly homed in-session with geometry
    re-pushed.
