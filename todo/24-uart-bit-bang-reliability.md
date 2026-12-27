# UART bit-bang reliability: time delta in interrupt

Status: open (instrumentation in place 27 Dec; HW measurement run pending —
needs a flash, see below)

Group: uart-bit-bang (UART bit-bang interrupt timing)

## Observed

- The UART bit-bang is not as reliable as expected.
- To verify the code I like to include us time measurement inside the interrupts.
- Time delta between start and end must be within a window.
- If outside, then there was a mechanism at play, which is not yet clear.

## Hypotheses

1. An external device/sync source interrupts the bit-bang window.
2. The bit-bang window is too tight; jitter or latency from other sources pushes the delta out of window.
3. Something else modulates the UART baud / clock outside the core.

## Instrumentation 2026-12-27 (code + host tests; HW run pending)

The bit-bang masks interrupts (`irq_save` … `irq_restore`) and busy-waits on
the 16-bit systick; there is no per-bit ISR, so the measurable span is the
masked section itself. `lib/tmc_wire` now stamps it exactly as specified:
`irq_save -> start = us_now32 -> bit-bang -> finish = us_now32 -> irq_restore`
(both timestamps inside the mask; a timestamp after the re-enable would count
the pending ISRs). Every `read_reply()`/`send()` records the delta; the
window is the engine's own protocol bound (TX bits + idle + one 64-bit-time
start window + 10 sample bits per reply byte + 16 slack bits), computed
outside the mask. `over` counts deltas past the window — an overrun is a
stretch from outside the engine (flash fetch stall, non-maskable exception,
clock modulation), which is what this todo hunts.

Bench readout: `wiretime` prints `count/last/max/window/over` in us;
`wiretime reset` clears. `time_us_32` is a pure 1 MHz hardware timer read
(pico-sdk `timer_time_us_32`), so stamping inside the mask is safe.

Host: TW11 (clean read+send land inside the window, `over==0`) and TW12 (a
wall stall from `bsp_pc::set_wait_stall` pushes the section past the window
and trips `over`, while the reply itself still decodes). 644 tests green;
`fly_micro4` and `fly_micro4_katapult` build. The PC BSP's `us_now16/32` now
convert sim cycles to real us (they returned raw cycles — 133x wide).

## Next step

- Flash the instrumented build (tag first, per the version discipline) and
  run `wiretime` after bench activity (homes, `timeuart`, `diag path`):
  - `over > 0` or `max` far above the healthy cluster → a stretch from
    outside the engine; then investigate the mechanism (jitter, other UART
    activity, clock drift, flash stalls).
  - `over == 0` with a tight max → the wire sections are clean and the
    todo/01 Mode fault must be sought elsewhere (e.g. the write path above
    the wire engine).
- If outside, investigate the mechanism (e.g. jitter, other UART activity,
  clock drift).

## HW symptom 2026-12-27 (todo/01 re-verification)

Two endurance runs aborted on a silent homing fault (`FaultReason::Mode`:
`startSearch`'s GCONF write + readback failed 3× in a row; see todo/25 for
the missing fault line). 2 of 15 homes that day, axes 0 and 1, both in
endurance context; 8/8 single-axis `home 0` repeats were clean
(`doc/bench/home0_repro_20261227.log`). GCONF/CHOPCONF read back nominal
(0x1C4 / 0x14020054) between faults, so the failure is intermittent, not a
dead axis.

Per Jochen: do not assume an externally noisy bus — suspect the bit-bang
implementation itself (the hypotheses above). The `ola=1 olb=1`,
`tstep=10485`, non-zero `sg_result` DRV_STATUS pattern on axes 0/1 at rest
(axes 2/3 read 0x80080000 / 104857 / ~0) is a decode-or-latch question to
settle separately; it is not evidence of axis hardware failure — the motors
moved normally throughout.
