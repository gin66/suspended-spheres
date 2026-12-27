# supplyLostMask() reads the wrong DRV_STATUS bit ("uv_cp is bit 1")

Status: open (found 27 Dec during the todo/15 work; split out so todo/15 can close)
Group: sg-diag / supply loss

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
safety-relevant fix with its own test plan.