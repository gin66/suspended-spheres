# AX1 home runs long with no accept while AX0 accepts

Status: keep open — original no-accept symptom not reproduced (re-verified
27 Dec), but the HW endurance gate is NOK on a different defect (silent
homing fault: todo/25, bit-bang write failures: todo/24). Close only when
`tools/home_cycle_test.py` runs green.

## HW verification 2026-12-23 (port /dev/cu.usbmodem1134201)

`home 1`, twice: accept via SG at t=2416 / travel=3832 and again
t=2140 / travel=3280, sg_min 8–12 → sg_max ~260 vs thr=180; `home log`
shows the SG band rising then plateauing (~230s), not frozen. The
previously reported no-accept / sg=0 behaviour is gone.
Note for later (todo/16): `sg_fail` stays high during the search
(39–41 fails against 59–71 reads). Recorded, not chased here.
Group: homing-ax1 (AX0/AX1 asymmetry)

## Re-verification 2026-12-27 (board: v0.1.97, build 1798321854 == tag timestamp, dirty 0 — contains the fix 2724f61)

Host: 642 tests green at c7bfa21. AX1 accept is covered through the
production `homing::poll` by FH1 (10 recorded AX1 traces) and TRACE-10X;
the pre_fix/post_fix fixtures have no live consumer since 2f587dc dropped
the tautological `test_homing_trace.cpp` (whitepaper §homing and
`doc/rp2040_audit.md` still cite it — stale).

HW gate: `tools/home_cycle_test.py` exists (multi-loop home→down→home on all
four axes, requires accept + `ok home_steps` per home, verifies the down-move
positions, exit 1 on any reject/cancel/fault/timeout). Two fresh runs, both
NOK with the same signature — a home goes silent after `phase=retract` and
times out at 120 s:

- Run 1 (5 loops, `doc/bench/home_cycle_reverify_20261227.log`): cycle 1
  axis 1 home-again. Post-abort `home status`: `state=fault reason=mode`.
  `start()` clears `reason`, so the Mode fault was set by that home:
  `startSearch`'s GCONF write+readback failed 3× (`FaultReason::Mode`).
- Run 2 (3 loops, `doc/bench/home_cycle_reverify_run2_20261227.log`): the
  first home (axis 0), same silent timeout; post-abort `state=fault
  reason=mode` again, `sg_read=71` ≈ measure-only sampling, axis at the
  retract target.
- Single-axis repeats: 8/8 `home 0` OK (`doc/bench/home0_repro_20261227.log`),
  state idle each time. The original symptom (search runs to the cap with SG
  above thr, no accept) did not recur — AX1 accepted at travel=3010 in run 1.

Faults are intermittent (2 of 15 homes, both in endurance context, none in
single-axis repeats) and silent on the console. Per Jochen: suspect the
bit-bang implementation (todo/24), not external noise; the axis hardware is
not implicated (the `ola/olb=1` DRV_STATUS bits on axes 0/1 are a
decode/latch question, the motors moved normally).

## Observed

Bench run, `home 1`:

- Measure: SG climbs through ~160–194 and levels off (thr=180).
- Search then runs to `travel=10000`, t≈5500 ms, with no accept.
- SG in Search stays at or above the threshold (194 > thr=180), so no DIAG accept ever fires.

The same board's `home 0` accepts normally in this range. AX1 needs a specific
explanation — stalled endstop detection, wrong direction to the stop,
SG_RESULT not updating in StealthChop at this speed/current (300 mA), or the
TSTEP window disarming StallGuard.

## Next step

Reproduce with `status 1` / register dumps during the Search: confirm
StealthChop is active (`drv=0x… stealth=`), `sgthrs`, TSTEP vs
TCOOLTHRS, and whether SG_RESULT updates at all while the axis is moving.
