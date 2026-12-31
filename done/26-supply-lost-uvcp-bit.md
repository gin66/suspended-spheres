# supplyLostMask() reads the wrong DRV_STATUS bit ("uv_cp is bit 1")

Status: resolved — fixed + bench regression green (28 Dec; TDD: TM20
red→green; 656
tests green; `fly_micro4_katapult` builds; v0.1.105 flashed, 5-cycle
home-cycle regression green with zero false supply-lost, see "Bench
evidence" below). Datasheet-verified; the OT bench A/B needs heat (declined)
and stays host-covered; the two follow-ups below are separate decisions,
not part of this fix. Original status text:

## Observed (code + datasheet, 27 Dec)

`lib/tmc2209/src/tmc2209.cpp`, `supplyLostMask()`:

```c
/* A missing VM makes DRV_STATUS unreadable on this port; uv_cp is
 * bit 1 of the register. ... */
} else if ((s_status[i].drv_ok_mask & bit) != 0 &&
           (s_status[i].drv_status & (1u << 1)) != 0) {
```

TMC2209 DRV_STATUS (datasheet rev 1.09 §5.5.3) has **no uv_cp bit**:

| bit | name |
|---|---|
| 0 | otpw |
| 1 | **ot** (overtemperature) |
| 2 / 3 | s2ga / s2gb (short to GND) |
| 4 / 5 | s2vsa / s2vsb (low-side short) |
| 6 / 7 | ola / olb (informational only) |
| 8–11 | t120 / t143 / t150 / t157 comparators |
| 16–20 | CS_ACTUAL |
| 30 / 31 | stealth / stst |

So the "uv_cp" arm actually fires on **overtemperature**: an OT driver is
declared supply-lost → axes disabled, `tmc_ready` cleared, WAIT_DRIVER —
the wrong diagnosis and the wrong recovery path (OT needs cooling and is
already owned by the health-frame OT/OTPW masks and the held-DIAG thermal
policy).

## Impact

- Real VM loss is still caught by the 6-consecutive-failed-read debounce
  (that arm is sound); the bit-1 arm adds nothing for VM — with VM missing
  the port simply cannot read DRV_STATUS.
- OT is misrouted: duplicate stop with the wrong label, driver-disable plus
  a supply-retry state instead of the thermal path.

## Fix sketch (TDD)

1. Remove the bit-1 arm. On the 2209 there is no VM-related status bit;
   "VM missing => DRV_STATUS unreadable" (read-failure debounce) is the
   only observable.
2. Host test: DRV_STATUS with only bit 1 (ot) set must NOT raise supply
   loss; the existing 6-failure debounce test (TM20) stays and its
   "uv_cp" wording is corrected.
3. Check the fly_loop `SupplyLoss` effect and the panel's supply/OT labels
   for the same mix-up.

## Why split from todo/15

todo/15's register-decides policy needs a trustworthy fault-bit source;
`driverFaultMask()` (the s2g/s2vs bits) is independent of this bug, so
todo/15 can close once its bench re-verification passes. This is a separate
precaution-relevant fix with its own test plan.

## Fix (implemented 28 Dec, TDD: TM20 red first)

- The bit-1 arm is gone from `supplyLostMask()`
  (`lib/tmc2209/src/tmc2209.cpp`): supply loss is now only the
  six-consecutive-failed-read debounce ("VM missing => DRV_STATUS
  unreadable"). The `s_drv_ok_mask` static lost its only reader and was
  removed with it.
- TM20 (`tests/test_tmc2209.cpp`): DRV_STATUS with only bit 1 (ot) set must
  NOT raise supply loss — red against the old code (it returned 0x02), green
  after the fix; the 6-failure debounce arms are unchanged; the "uv_cp"
  wording is corrected (fix-sketch item 2).
- Wording sweep: `tmc2209.h` header comment (also fixed the stale
  "three-failure" — the debounce is six), `fly_loop.cpp`, `fly_loop.h`,
  `test_fly_iterate.cpp` ("report uv_cp" comments).
- Callers checked (fix-sketch item 3): the fly_loop `SupplyLoss` message
  ("motor supply lost") stays accurate — the mask now means unreadable-only;
  the panel has no supply label (the health line carries OT/OTPW +
  DIAG-suspect only); OT is owned by `otMask()` (bit 1, correct) → health
  frame → `fly_precaution::thermal_step`.
- Evidence: 656 host tests green; `pio run -e fly_micro4_katapult` SUCCESS.

## Datasheet verification (28 Dec, boards/Fly-Micro4/TMC2209_datasheet_rev1.09.pdf)

- DRV_STATUS (0x6F, §5.5.3): bit 1 is `ot` (overtemperature), there is no
  `uv_cp` — the todo's premise is confirmed; the old arm read the OT bit.
- **`uv_cp` does exist on the chip — in GSTAT (0x01), bit 2**: "Indicates an
  undervoltage on the charge pump. The driver is disabled in this case. This
  flag is not latched." `reset` (bit 0) and `drv_err` (bit 1) are GSTAT too.
  The old comment was a register confusion: GSTAT's uv_cp applied to
  DRV_STATUS bit 1.
- The production code never reads GSTAT (only the bench `read` dump table
  lists it); `status`/`printDriver` decodes DRV_STATUS only.

## Doc correction (28 Dec)

`doc/tmc2209_characterization.md` carried the same confusion — it attributed
`uv_cp`/`reset` to DRV_STATUS in §3.4 ("Read DRV_STATUS at the event"), the
§5 driver-fault definition, the session-0 and session-1 checklists, and the
§9.1 supply-monitor row. Corrected: `uv_cp`/`reset` are GSTAT (0x01) bits,
visible via `read`, not `status`. `doc/motion_streaming_whitepaper.md`'s
GSTAT line (R+WC; read does not clear reset/drv_err/uv_cp) is correct as
written — untouched.

## HW verification plan (28 Dec)

Gate first (AGENTS.md): commit, tag `v0.1.105`, push, clean tree; build with
`SS_FW_VERSION=v0.1.105` + `SS_BUILD_ID` = the tagged commit's time; flash
(`bootsel` + `picotool load`, or `pio run -e fly_micro4_katapult -t
upload`); verify the running version before testing.

1. **No false supply-lost (regression, always run).** Idle board, then a
   full `tools/home_cycle_test.py` (or 4× `home N`): the fly USB serial must
   show no `tmc: motor supply lost` line; `stats` rd_fail/nostart/stoplow
   unchanged. The six-deep debounce must absorb the bench UART noise
   (todo/16).
2. **Kept arm — supply loss.** The Fly-Micro4 has one 24 V net: VM and the
   buck share `+24V_PROT` (controller_analysis.md, "Motor rail" — no separate
   motor-supply input), so pulling the supply kills the node; the debounce
   cannot be observed from inside and the panel only sees the board go
   offline/stale. A clean VM-pull test needs a motor rail this board does
   not have; the arm stays host-covered (TM20), with an optional bench-supply
   brownout (current limit / slow ramp) only if a window can be produced
   where the Pico survives but DRV_STATUS reads fail. The recovery line
   `tmc: motor supply present; re-init` needs that same window.
3. **Removed arm — OT is no longer supply loss (optional, heat).** Default
   OTTRIM %00: OTPW = 120 °C, OT = 143 °C (datasheet rev 1.09, OTP_PROGRAM
   table). The old arm fired on bit 1 (OT), so the A/B needs real OT: heat
   one driver (controlled hot air, one axis, motor unloaded, watch the
   package). Expect after the fix: panel BOARDS health `TMC OT` (red) + LOG
   `OT mask` line + fly serial `precaution: emergency stop kind=thermal…` +
   thermal latch — and NO `motor supply lost` line, no WAIT_DRIVER. Pre-fix
   firmware showed the supply-lost line + WAIT_DRIVER for the same event.
   TM20 pins the logic; this is the A/B confirmation only.
4. **Panel side:** no behaviour change from this fix; the usual screen walk
   (host PNG audit + one live look) suffices.

## Bench evidence (28 Dec, board v0.1.105 build 1798450108, dirty 0)

Plan test 1 (regression) executed: `tools/home_cycle_test.py --loops 5`
ran green (exit 0), 5 cycles × 4 axes, log
`doc/bench/home_cycle_v01105_20261228.log`.

- **No false supply-lost**: zero `supply` lines in 928 lines of captured
  serial over ~15 min of heavy homing. The corrected `supplyLostMask()`
  never fired falsely.
- **Kept debounce arm validated under real noise**: each driver took ~3 870
  DRV_STATUS reads with rd_fail 26–33 (~0.8 %), rd_nostart 22–26 — the
  six-consecutive-failure debounce absorbed every one; no run reached six
  deep, so no supply-lost. This is the bench UART/motor noise todo/16
  tracks, correctly absorbed.
- No OT/thermal/`WAIT_DRIVER` misroute (normal temps), no reject/abort
  (`abort=0` throughout), `wr_fail=0`, `rd_badframe=0`.

Scope honesty: this regression proves the new code raises no false
supply-lost and the debounce holds under noise — but it ran at normal
temperature, so it does **not** exercise the removed OT (bit-1) arm. The
OT→thermal routing (plan test 3) needs a driver heated to ~143 °C; per
Jochen the driver will not be heated, so that arm stays host-covered (TM20)
and is the one part of the fix without bench confirmation. The kept
read-failure debounce arm (plan test 2) is not cleanly observable on this
single-`+24V_PROT` board and stays host-covered (TM20); the ~0.8 % rd_fail
absorbed above is indirect confirmation it works.

## Open follow-ups (decision, not implemented)

1. **Should the supply guard read GSTAT.uv_cp?** The fix sketch's "no
   VM-related status bit on the 2209" holds only for DRV_STATUS:
   GSTAT.uv_cp (bit 2) is a real charge-pump-undervoltage flag with the
   driver disabled, and the firmware never reads it today. The debounce
   covers full VM loss (chip unpowered => unreadable); GSTAT.uv_cp would
   additionally catch the droop middle case (chip alive, charge pump below
   threshold). Adding it means one more register read in the round-robin
   health poll (or a folded read) plus its own test — a behaviour change
   beyond this todo's sketch. Designer's call; if adopted, it gets its own
   todo with a TDD plan.
2. **Bench checklist reachability**: the corrected checklists now say `read`
   shows GSTAT — confirm on the next bench session that `read <axis>` prints
   the GSTAT row (the dump table lists it; no production consumer).