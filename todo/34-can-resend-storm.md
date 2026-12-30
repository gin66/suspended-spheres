# CAN resend storm during show: err=4 bus=4 vs baseline bus=1 err=1

Status: root-caused and fixed on host (30 Dec 2026) — the node finalized
the show-miss group on EVERY tag-0 frame, but a window carries one frame
per axis, so window 0's second-to-fourth axis finalized the group
spuriiously (single-axis masks), each bogus report triggered a resend
(tag-0 frames included, which finalized again) — the self-feeding storm of
the 30 Dec bench shows (SYNC_LOST / FOLLOWING faults, err/drop growth).
The group now finalizes once per 8-window cycle (an axis that has seen
tag 7 wrapping). Host repro PM14 red against the old code; suite 698
green. Awaiting the bench re-test on v0.1.114.
Group: bus (resilience)

## Observed

- 2026-12-28 bench (panel v0.1.105, Fly v0.1.97 node): during the
  golden_sine playback the panel logged ~22 `[W][show] resend group N
  board 0` warnings and the status line moved from the idle baseline
  `bus=1 err=1` to `err=4 bus=4` with `st=1 tec=5 rec=0 arb=0`. The show
  still finished, but the resend storm indicates the node missed or
  rejected sync/motion frames under load (todo/18 HW session,
  /tmp/panel_serial.log).
- The same session also hit the safety incident (axis ran into the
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