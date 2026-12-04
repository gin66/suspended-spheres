# Thermal / overheat emergency stop

DIAG is not purely a stall latch: the TMC2209 DIAG pin also indicates
overtemperature, so a DIAG rising edge during normal operation can be a
thermal event, not only a StallGuard trip. DIAG is ACTIVE-HIGH: datasheet
Rev. 1.08 pin description says "Hi level upon stall detection or driver
error"; §15.4/Figure 15.1 gates DIAG by TPWMTHRS<=TSTEP<=VCOOLTHRS and
drives it from drv_err (charge-pump undervoltage, ot, short circuit s2vs/s2g,
power-stage disable) plus Power-on reset. A DIAG asserted means the
driver cannot work normally; resetting an error needs ENN=high. The
firmware latches rising edges, which is the correct polarity.

Current behaviour: `fly_loop` treats any DIAG latch as an abort — it stops
the affected axes, stops generators, invalidates homes and raises a fault
(`lib/fly_safety/src/fly_safety.cpp`, `lib/fly_loop/src/fly_loop.cpp`). That
is a stop, but it is not an overheat emergency-stop: the code does not read
OT/OTPW/MCU temperature to classify the event, raise a distinct thermal
fault, or gate resume on thermal acknowledgement. The panel only shows
`ot_mask`/`otpw_mask`/`mcu_temp_c` (amber OTPW / red OT) with no action taken
beyond the DIAG-abort.

- [x] Classify a DIAG edge for thermal vs stall: read `DRV_STATUS` (OT/OTPW)
      and MCU temp at abort time; do not assume all DIAG = stall.
      `fly_safety::thermal_step` requests one `refresh()` of the masked
      drivers after a 1 s hold and classifies `Thermal` vs `DriverError`.
- [x] Define a thermal emergency-stop policy and an explicit thermal fault
      path distinct from the generic DIAG fault. Held DIAG >= 1000 ms drops the
      generators, decelerates all axes, waits for confirmed standstill, then
      disables the drivers (ENN high) to remove the heat;
      it invalidates the homes and sets `MC_STATUS_FAULT_THERMAL`
      (`fault_flags` bit 7). See `doc/motion_streaming_whitepaper.md` §5.6
      (held-DIAG thermal emergency).
- [x] Gate resume: the latch is RAM-only and ignores every motion/animation
      frame until a power cycle. No operator acknowledgement path exists yet;
      a power cycle is the documented recovery "for now".
- [x] Add host tests for the classification and the thermal stop sequence:
      `FS6`–`FS11`, `FL14`–`FL16`, `IT11`. The DIAG level cannot be produced
      on the bench, so these are the oracle. The MCU threshold is a constant
      (`kThermalMcuTempC = 85`); it is not yet cross-checked against measured
      drift.
- [x] Update `doc/system_requirements.md` / `doc/RISK.md` NFR-SAFE-010 if the
      thermal trip becomes a MUST (or document why it stays advisory).
      Added `FR-MOT-016` (MUST) with `T-THERMAL-001` as its host-test
      verification. `NFR-SAFE-010` is unchanged: this is an operational stop,
      not a safety-rated function.
