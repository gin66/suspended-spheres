# DRV_STATUS "ola/olb" (bits 6-7) set on a healthy driver — verify bit mapping

Status: resolved (2026-12-31: datasheet rev 1.09 §5.5.3 confirms decoder labels; ola/olb bits 6/7, stealth bit 30, stst bit 31; flags are informative and false-detect at standstill/fast motion; documented in doc/bring_up_test_spec.md).
Group: tmc2209 (register observability)

## Observed

- 2026-12-28 bench (Fly v0.1.105 build 1798450108): after a panel HOME ALL
  and a home/cancel run, `status` shows `drv=0x800800c0 ola=1 olb=1` on
  tmc1@1 while the other axes show `drv=0x80080000 ola=0 olb=0`. The flag
  is sticky (persists across re-reads, doc/bench/
  todo10_status_after_cancel_20261228.log) and the motor is fully healthy:
  it homes, StallGuard reads work, it moves. Earlier the same day the same
  axis read ola=0 olb=0 (drv=0x80080000).
- Historical bench logs show the same pattern on a healthy M0: 8 samples
  with `drv=0x800800C0 ola=1 olb=1` in the 2026-11-10 sessions
  (M0-uart-05/07/08, M0-valid-01) against 130 samples with 0/0.
- 2026-12-28 update (doc/bench/todo11_reinit_20261228.log): after a full
  `reinit` (all registers rewritten, motor stationary), tmc1's init read
  already shows `DRV_STATUS=0x800800c0` while the other three axes read
  `0x80080000`. The bits are a sticky driver-internal state, not set by
  today's motion, and they survive a register re-init (the driver was not
  power-cycled).
- Related mapping question (doc/bench/todo13_inhome_status_20261228.log):
  during an in-home dump the early move read `stst=0 stealth=0` while a
  later dump read `stealth=1` — if the bit-30 label is also wrong (or the
  bit has a different meaning across the move), the `stallArmed` gate and
  the stall shadow flag inherit the error. Fold the bit-30 (and bit-31)
  labels into the same datasheet cross-check.

## Question

The firmware decodes ola=bit 6, olb=bit 7 of DRV_STATUS (0x6F)
(tmc2209.cpp printDriver + the read dump). Either:

1. the decoder labels are wrong — bits 6-7 of the TMC2209 DRV_STATUS are
   not open-load A/B (check the datasheet layout before assuming the chip
   has open-load detection at all) — and the bench print plus the bring-up
   checklist ("no otpw, ot, short, open load") mislabel a benign state; or
2. the bits really are open-load-related and set under normal operation on
   this wiring — then the flag semantics need bench verification.

Scope check: ola/olb are print-only — no production code path consumes them
(no fault gate, no panel health line). Cosmetic/diagnostic, not a motion
precaution issue.

## Next step

Cross-check the DRV_STATUS (0x6F) bit layout against the TMC2209 datasheet
or a known-good reference read. Fix the decoder labels + docs if the mapping
is wrong; investigate the set condition (wiring, chopper state, event) if
the bits are real open-load flags.
