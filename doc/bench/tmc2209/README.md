# TMC2209 bench record — index

This directory is the evidence trail for `doc/tmc2209_characterization.md`.
Each `run_id/` holds `note.md` plus the unedited `serial.log` (and
`samples.csv` where generated). Read the note, not just the log. The raw
`serial.log` files stay on the bench host and are intentionally **not
committed**; `note.md` and `samples.csv` are the committed record. Keep the
logs with the bench machine until the session is accepted.

Board: Fly-Micro4 as built, unmodified. Date: 2026-11-10. No tach, scope,
temperature or supply meter; motion calls below `f_stall` and stall calls were
operator-confirmed by the sound/shaft stopping.

## Runs

| run_id | What it established |
|--------|---------------------|
| `2026-11-10-identity-01` | Identity, no motion. IFCNT `mism` is a retry-counter artefact; M3 driver answers, motor absent. |
| `2026-11-10-M0-SC-SP-300-16-01` | Session 1 classification. `sg 0 0` does not silence DIAG; SG high while stalled; the "20k is fine" claim withdrawn after the operator saw the stall. |
| `2026-11-10-M0-SC-300-16-02`, `-03` | Continuous staircases; invalid (rotor stalled, points above the loss meaningless). |
| `2026-11-10-M0-SC-300-16-04` | Coarse StealthChop climb: clean to 18.25k, DIAG burst at 18.5k. |
| `2026-11-10-M0-SC-300-16-05` | 18.3k fails; confirms the limit just above 18.25k. |
| `2026-11-10-M0-SC-300-16-06` | 18.25k marginal (one fail), 18.275k not reached. |
| `2026-11-10-M0-SC-300-16-07` | **StealthChop `f_stall` = 18.0 kstep/s, 3/3 clean.** |
| `2026-11-10-M0-SC-300-16-08` | **StallGuard window:** stable above ~750 step/s; homing-band values; no DIAG in free run. |
| `2026-11-10-M0-SP-300-16-01` | **SpreadCycle `f_stall` ≈74 kstep/s** (76k lost); supply 210 mA at 20 V. |
| `2026-11-10-M0-SP-300-16-02` | 74k repeat with 12 s dwell. |
| `2026-11-10-M2-SP-300-16-01` | **M2 SpreadCycle ≥94 kstep/s**, stopped for mechanical noise. |
| `2026-11-10-M2-SC-300-16-01` | Invalid for StealthChop: harness wrote `0x1C4`, actually SpreadCycle. |
| `2026-11-10-M2-SC-300-16-02` | **M2 StealthChop `f_stall` ≈21 kstep/s.** |
| `2026-11-10-M2-SC-300-16-03` | **M2 StallGuard window:** stable ≥1000 step/s; ~half of M0, so per-axis `SGTHRS`. |
| `2026-11-10-M0-valid-01` | Firmware `60acd5a` validation: mode, `sg off`, 20-bit TSTEP, IFCNT, 18k/74k smoke. |
| `2026-11-10-M0-uart-01` | **G6:** SG read 1.5–1.9 ms, refresh 8.6–10.7 ms; no 5 ms sampler. |
| `2026-11-10-M0-uart-02` | **Baud study:** 250 kBaud is the exact 12 MHz/48 divisor; 369–391 kBaud clean only in short runs; the 4× loop overruns near 80 cycles/sample. No change adopted. |
| `2026-11-15-M0-SC-300-16-01` | **Load direction / low current:** M0 NEMA-17 pancake + 40 mm spool. −steps up, +steps into the bottom stop. 100–300 mA lift cleanly; 30 mA slips (STALL 60–73 % of lift samples). Top endstop estimated 15–18 turns (48k–58k µsteps). |
| `2027-01-01-uart-cold` | **Quiet UART soak:** gaplog image, `ENN` high, 600.4 s, axes 0–3. `sg_fail=0`, `rd_fail=0`, `wr_fail=0`. One GCONF capture: gap 100.5 µs, reply +1.7 % vs the request, CRC ok. `otpw=0`. |
| `2027-01-01-uart-hot` | **Stepping UART soak:** gapstep image, CAN off, recorder on PIO1. Axis 3 at 300 mA, ±800 steps at 400 step/s, 600.5 s. `sg_fail=0`, `rd_fail=0`, `wr_fail=0`, `otpw=0`. Capture during the pattern: gap 100.3 µs, reply +1.4 %. |
| `2027-01-01-uart-mcu` | **Same soak with the RP2040 die sensor.** 600.8 s, counters still zero, gap 100.1 µs, reply +1.4 %. `mcu_temp_c` stayed 45 °C. |
| `2027-01-01-uart-four` | **Four axes together.** 602.8 s, counters still zero, gap 100.5 µs, reply +1.6 %. `mcu_temp_c` rose from 47 °C to 50–51 °C. |
| `2027-01-01-uart-canquiet` | **CAN on, outputs off.** Production sources with `SS_BENCH_OUTPUTS_OFF=1`; the show initially died at ~14 s (scaled-take quantization) then at 39.2 s (late-sync re-anchor bug), both fixed on the host; after both fixes the 10-minute soak ran 600.2 s clean: all counters zero, `mcu_temp_c` 45–46 °C, `can err=0 drop=0`. |
| `2027-01-01-uart-outputs-on` | **CAN on, outputs on — final row.** Production `fly_micro4` v0.1.132, HOME ALL plus an operator double home on axis 1; `sine_60s.hbp` cycle ran 600.5 s with the power stage on and the take scaled inside the stored stroke. Baseline UART counters never moved in 21 snapshots; `mcu_temp_c` 51–52 °C; `can rx` ~4000 frames/s, `err=0 drop=0`, panel `txfail=0`. No fault. |

## Gates

| Gate | State |
|------|-------|
| G1 | closed — true stall at ~18.5k; DIAG burst; no fault; stop-flood is re-capture |
| G2 | closed for M0/M2 in StealthChop vs SpreadCycle; **hybrid open**; noise number not measured |
| G3 | partial — speed passes for 40 mm in SpreadCycle; 20/10 mm optional tiers outside margin; **acceleration unmeasured** |
| G4 | partial — free-run window found for M0 and M2; loaded lift at 100–300 mA; 30 mA slips at every tested speed; **hard-stop repeatability pending** |
| G5 | partial — free-hang up/down SG separation at 100–300 mA (2026-11-15); not calibrated to mNm, friction/repeatability pending |
| G6 | closed — SG read 1.5–1.9 ms, refresh 8.6–10.7 ms; 250 kBaud is the max; DIAG-only |

## Open items

Homing rig (Session 4), 500/800 mA, hybrid crossover, interpolation on/off,
acceleration (needs a firmware command), thermal repeat, three-axis run on the
installation supply. Top-endstop location (estimated 15–18 turns from bottom)
and hard-stop repeatability; minimum reliable lift current between 30 and
100 mA.

UART cold, one-axis, die-temperature, four-axis, CAN-on/outputs-off and
CAN-on/outputs-on rows are recorded (`2027-01-01-uart-cold`,
`2027-01-01-uart-hot`, `2027-01-01-uart-mcu`, `2027-01-01-uart-four`,
`2027-01-01-uart-canquiet`, `2027-01-01-uart-outputs-on`). None of them
raised `otpw`. See `doc/uart_thermal_test.md`; all five rows of that
plan are recorded. The span fast-move incident (section 3 of
`work/handover.md`) is the open thread.
Queued: CHOPCONF/PWMCONF tuning matrix — see
`doc/tmc2209_characterization.md` §8 Phase 4a. The measured SpreadCycle numbers
used the StealthChop bring-up `CHOPCONF`, so they are an untuned lower bound.
