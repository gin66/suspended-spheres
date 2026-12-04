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

- [ ] Classify a DIAG edge for thermal vs stall: read `DRV_STATUS` (OT/OTPW),
      the driver temperature and MCU temp at abort time; do not assume all
      DIAG = stall.
- [ ] Define a thermal emergency-stop policy (trip threshold, hysteresis,
      per-board and aggregate view) and an explicit thermal fault path distinct
      from the generic DIAG fault.
- [ ] Gate resume: require explicit operator acknowledgement (panel banner /
      reset) before re-enabling axes/generators after a thermal trip.
- [ ] Add host tests for the classification and the thermal stop sequence;
      cross-check thresholds against `doc/mechanical_analysis.md` and
      `doc/tmc2209_characterization.md` (thermal drift).
- [ ] Update `doc/system_requirements.md` / `doc/RISK.md` NFR-SAFE-010 if the
      thermal trip becomes a MUST (or document why it stays advisory).
