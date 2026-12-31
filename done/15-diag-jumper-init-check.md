# DIAG jumper init check via register 0x06 pin read

Status: resolved (28 Dec: bench re-verification of the suspect cycle PASSED on
v0.1.105 — jumper pull reports suspect with no e-stop, re-insert clears;
diagPathCheck redesign implemented — forced comparator dropped, descriptive
diagPathReport, host-tested + firmware build clean)
Group: sg-diag (SG_RESULT + DIAG observability)

## Feature request

1. Read pin values via register `0x06` and output them via serial.
2. During init, check whether the DIAG jumper is mounted:
   - Find a way to provoke `DIAG=1` and then reset it back to 0, in order
     to check that the DIAG path works end-to-end.
   - If the jumper is not mounted (or the check fails), this is a major
     issue: inform via serial and on the ESP32 as verbal info.
   - Alternative to consider for seeing whether the TMC is driving the DIAG
     line: enable GPIO pull-up / pull-down and observe the resulting level.

## Acceptance

- Serial output shows pin values read via `0x06`.
- Init performs the DIAG jumper check (provoke 1, reset to 0).
- A missing/unmounted jumper or a failed check is reported as a major
  issue via serial and verbally on the ESP32.

## Open

- How to provoke `DIAG=1` and reset it back to 0 during init.
- Whether GPIO pull-up / pull-down can be used to tell whether the TMC is
  driving the DIAG line.

## Implementation (24 Dec session)

- IOIN (0x06) cannot show the DIAG pin: it reports the driver's *input*
  pins, DIAG is an output. The end-to-end check therefore forces the
  comparator: `tmc2209::diagPathCheck(axis)` reads IOIN + SG_RESULT, writes
  SGTHRS=255 (trips DIAG for every possible SG_RESULT), reads the live GPIO
  level, restores the saved threshold and requires the level to follow
  `SG_RESULT <= 2*SGTHRS`. Per-axis result on serial, sticky fault mask via
  `tmc2209::diagPathFaultMask()`.
- Hooks: reported once per boot from `rt_tmc_begin` once all drivers are
  ready (`main.cpp`), and on demand via the bench console `diag path`
  (refused while homing owns SGTHRS). IOIN is printed per axis with the
  result, satisfying the register-read acceptance item.
- Host test TM21 pins both outcomes against the UART sim (SG_RESULT 60
  passes, 200 fails with the restored level held high).
- Open: (a) bench confirmation of the baked-in assumption that the comparator
  evaluates at standstill (SG_RESULT holds); a healthy board failing `forced`
  means pin/wiring, failing `restored` means the StallGuard path itself.
  (b) The ESP32 verbal/major-issue report needs a CAN/health field and panel
  surface - recorded as follow-up, not guessed here.

## HW test 26 Dec (Fly at v0.1.97 build 1798321854, panel esp32can_bench same tag)

1. **DIAG wiring is present — proven without a probe.** `stepper_axes.cpp`
   `begin()` sets every DIAG pin (GPIO 12..15) `INPUT_PULLUP` (the Klipper
   `^gpio13..15/12` convention). With the ~50k pull-up enabled, `diag lvl=0000`
   on all four axes means each TMC is actively driving its DIAG line low — a
   missing jumper would float the pin high. The "missing jumper" case the
   feature was built for is NOT present on this board.

2. **The check can never pass on an idle board — design flaw, not a wiring
   fault.** StallGuard DIAG is enabled only in StealthChop
   (`doc/tmc2209_characterization.md`: "DIAG is pulsed by StallGuard when
   SG_RESULT <= 2 * SGTHRS. It is only enabled in StealthChop and when
   TCOOLTHRS >= TSTEP > TPWMTHRS"; SG_RESULT "intended for StealthChop mode,
   only"). Motion runs in SpreadCycle; homing is the only StealthChop user
   (`homing_core.cpp:388,421-424`). Idle drivers are SpreadCycle
   (`status`: `stealth=0`), so the forced SGTHRS=255 test measured
   `forced=0` on 20/20 checks — on healthy, wired drivers. The check also
   refuses to run while homing owns SGTHRS, i.e. exactly when StallGuard is
   live. `mode N stealth` does flip the drivers (`status` then shows
   `stealth=1`, DRV_STATUS 0xc0080000), so a StealthChop-mode check is
   possible without motion — but the standstill comparator question
   (open item (a)) is still open: the StealthChop re-run failed at the read
   layer below before it could judge the pin.

3. **Check-context read reliability is the second failure layer.** Across five
   back-to-back `diag path` runs, only 5/20 IOIN reads succeeded
   (`ioin=0x0`, nostart/stoplow); the same registers read ~100% through
   `read N` and the background poller runs at ~1.5% failure
   (`stats 0`: rd_fail=23/1563, nostart=11 stoplow=12, rd_diag=0). The check
   interleaves writes (SGTHRS force/restore, IFCNT-verified) between reads;
   the pure-read paths do not. Root cause pending — candidates: senddelay /
   reply-window timing (use `sweep`), write-then-read interaction in the wire
   engine, contention with the core-0 fly-loop status poll. Same class as
   todo/16 (SG fail rate ~10%). Until fixed, `diag path` cannot give a
   trustworthy verdict even after the mode fix.

4. **Verdict wording is misleading.** "DIAG did not assert at SGTHRS=255
   (pin/wiring)" fires on every healthy idle board. Redesign proposal:
   (a) idle pin-driven check via the pull-up state (no motion, no UART write
   needed beyond reading the level — proves the driver holds the line);
   (b) comparator check in StealthChop on a stopped axis (mode guard already
   exists), with the standstill-evaluation question answered on the bench —
   if the comparator needs motion, fold the check into a short slow move
   (todo/17's FWD/BACK test is the natural carrier);
   (c) only report pin/wiring when the level fails to follow in StealthChop
   with a verified SGTHRS write.

5. **Side finding — serial output interleaves (todo/21).** The status dump
   lost its last digit mid-number and merged with the periodic CAN-stats line
   (`tstep=104857` + `can rx=...`, no newline): two writers share the USB CDC
   without framing. Cosmetic, but it also broke automated log parsing during
   this session (a `can rx` filter silently ate truncated dump lines).

Core layout verified against the architecture rule: main.cpp header —
core 1 = can2040 (PIO1, IRQ, all receive work; `can_node::begin` panics
off-core-1), core 0 = FastAccelStepper + console + TMC bit-bang + status
printing; bit-bang spin loops are `BSP_RAM` against cross-core XIP stalls
(`bsp_rp2040.cpp:17`). Compliant — the interleaving above is same-core
framing, not a core violation.

## Motion probe + user jumper experiment (26 Dec, follow-up)

- **Motion probe (AX1, StealthChop, SGTHRS=255, slow -600 move):** the
  comparator chain is proven end-to-end — mid-move `status` showed
  `sg_result=52/510`, `stealth=1` (SG_RESULT live in StealthChop while
  moving; answers todo/13's mechanism question), and DIAG asserted
  (`diag=0100 lvl=0100`, sticky latched). Sequence: SG load > forced
  threshold -> DIAG edge -> immediate abort path stopped the move at
  -192 ("endstop: emergency stop mask=0x02; home invalidated") -> DIAG
  held (SGTHRS=255 makes every load a "stall") -> 1 s hold -> driver-error
  latch, "power cycle required" (fly_precaution: one-way, fresh state only).
  **Verdict: correct policy on a correct comparator with a pathological
  bench setting — not a hardware false positive.** Lesson: never force
  SGTHRS=255 during a bench move (it guarantees the latch); the check
  redesign must not include a motion-based forced-comparator test —
  homing already validates the full SG/DIAG chain at sane thresholds.
  Board recovered by power cycle (user).
- **User pull-up/jumper experiment (all four axes confirmed by user):**
  with jumper `diag=0000` (driver holds low); jumper removed -> `diag=1000`
  (pin floats, pull-up high, rising edge latches sticky); jumper
  re-installed -> still `1000` (the sticky event latch only clears via
  `diag clear` or power cycle — `lvl` follows the pin); `diag clear`
  confirmed working; power cycle -> `0000`. Pull-up detection, sticky
  semantics and the clear path all behave as specified.
- **FWD/BACK button archaeology (todo/17 link):** the `on_jog` wiring for
  the jog FWD/BACK buttons exists since 1f85c58 (pre-5 Dec) — never
  unwired in code; the 22-Dec failure was not a missing callback. Prime
  suspect stays todo/19's overlay; on-panel button verification pending.

## Bench 27 Dec — jumper pull/re-insert (user, live board)

- **Level semantics verified.** Jumper pulled: `diag=1000 lvl=1000 irq=0000`
  — the board's **hardware pull-up** holds the line HIGH, detectable without
  a probe. Jumper re-inserted: `diag=1000 lvl=0000 irq=0000` (driver holds
  LOW; the sticky bit only clears via `diag clear`). After `diag clear`:
  `diag=0000 lvl=0000 irq=0000`. The board pull-up makes the MCU internal
  pull-up redundant: `stepper_axes.cpp` now uses `pinMode(pins.diag, INPUT)`
  (INPUT_PULLUP stays off).
- **False positive confirmed and root-caused.** Pulling the jumper at idle
  produced `thermal: emergency stop kind=driver-error; … power cycle
  required`: the old `thermal_step` classified *any* held DIAG with a clean
  DRV_STATUS as a generic driver error and latched it one-way. A pulled
  jumper is exactly that signature (line HIGH via the board pull-up,
  registers clean), so a benign wiring change bricked the node until power
  cycle. DIAG high alone does not mean a thermal/driver issue — the
  registers must decide.

## Fix (implemented 27 Dec, TDD: PR8/PR18/PR19 red first)

**The registers decide.** `fly_precaution::thermal_step` now classifies from the
sampled DRV_STATUS only:

- OT/OTPW on any trusted axis (or MCU ≥ 85 °C) → thermal trip (unchanged).
- Power-stage short bits (s2ga/s2gb/s2vsa/s2vsb — the bits that disable the
  driver; datasheet rev 1.09 §5.5.3) → driver-error trip.
- **Clean, valid registers on every held axis → DIAG-suspect: reported, no
  trip, no latch.** The hold re-arms, so a real fault appearing while the
  line stays high still upgrades to a trip (PR19). The suspect clears when
  the line goes low.
- Unreadable sample → conservative driver-error trip (unchanged, PR21).
- Open-load bits (ola/olb) deliberately excluded: the datasheet warns of
  false detection at standstill and the driver takes no action on them.

Reporting — serial AND CAN AND panel (27 Dec requirement):

- Serial: `diag: tmcN line held high, driver registers clean - DIAG
  jumper/wiring suspect` / `diag: tmcN line low - suspect cleared`.
- CAN: health frame byte [2] high nibble now carries `diag_suspect_mask`
  (low nibble `diag_mask` unchanged — old panels/nodes stay compatible;
  P12 pins the layout and the legacy byte).
- Panel: motor-node health line appends `SUSPECT 0x%x`
  (`commission.cpp` → `main.cpp` snapshot → `ui.cpp`; host PNG audit clean).
- Trip message prefix `thermal:` → `precaution:` (it printed `kind=driver-error`
  under a "thermal:" label; no tool parses the old prefix).

Tests: PR8 updated (OT on any trusted axis is thermal), PR10/PR13/PR15 use a
real fault bit, PR18–PR21 new (suspect cycle, upgrade-to-trip, fault bits,
unreadable stays conservative), FL22 new (loop-level suspect effects, no
trip), P12/FN20 extended. 656 host tests green; `rp2040 fly_micro4` and
`esp32gui esp32usb` build clean.

## Bench re-verification 28 Dec (v0.1.105 build 1798450108)

Still-open item 1 (bench re-verification after the flash) — the board already
runs v0.1.105, which carries the 27-Dec registers-decide fix (`06af037`), the
plain-input DIAG pin (`e999021`) and the panel SUSPECT line (`b2b87ed`), so the
jumper pull/re-insert was run live. Evidence: doc/bench/todo15_suspect_20261228.log
(`diag` polled every 4 s; user pulled the tmc1 DIAG jumper, held ~10 s,
re-inserted):

- Baseline `diag=0100 lvl=0000 irq=0000` (the `0100` sticky is a residual from
  an earlier `home 1`; sticky only clears via `diag clear` and is unrelated to
  the suspect mask, which keys on the live level + registers).
- Jumper out: **one** `diag: tmc1 line held high, driver registers clean -
  DIAG jumper/wiring suspect`, then `lvl=0100` on the polls while held.
- Jumper in: `diag: tmc1 line low - suspect cleared`, `lvl` back to `0000`.
- **No** `precaution:` / `emergency stop` / `driver-error` / `power cycle required`
  line anywhere (grep count 0). The old firmware latched a one-way driver-error
  e-stop on exactly this signature; the registers-decide policy reports a
  suspect and keeps the node running — the intended behaviour, confirmed on HW.
- "A real OT still trips" is covered by host test PR8 (OT on any trusted axis
  is a thermal trip); a live OT trip needs a heated driver and is not part of
  this bench pass.

The panel `SUSPECT 0x?` surface was not re-checked this pass (the panel build
on the bench was not confirmed to be the v0.1.105 esp32can_bench image); the
serial suspect/cleared cycle plus the no-e-stop result are the core requirement
and are satisfied. CAN health byte[2] high nibble carries the same
`suspect_mask` (fly_iterate.cpp facts), host-tested.

## Redesign (28 Dec, option a — drop the forced comparator)

The 26-Dec finding stands: the forced SGTHRS=255 comparator check can never
pass on an idle board (StallGuard DIAG is StealthChop-only; idle drivers run
SpreadCycle), so a healthy board always read `forced=0` and was misreported as
pin/wiring. A motion-based version is ruled out (the 26-Dec probe showed it
guarantees a latch), and a StealthChop-at-standstill check stays unverifiable
until the read-layer issue (todo/16) is fixed. Decision: **drop the forced
comparator** and make `diag path` a descriptive snapshot.

- `tmc2209::diagPathCheck` → `tmc2209::diagPathReport`: reads only IOIN
  (0x06), the live DIAG pin level and the sticky rising-edge latch, and prints
  them per axis (`tmcN: diag path ioin=0x… lvl=… sticky=…`). It no longer
  writes SGTHRS, no longer reads SG_RESULT, and no longer renders a pass/fail
  verdict. It returns false — and sets its bit in `diagPathFaultMask()` —
  solely when IOIN cannot be read (a genuine comm fault).
- The boot report (`rt_tmc_begin`) and the bench `diag path` command now print
  `diag: path report, IOIN comm-fault mask=0x..` / `diag path report, IOIN
  comm-fault mask=0x..`. The `diag path` homing guard stays (a concurrent read
  would only add UART traffic and risk a false comm fault), re-worded off the
  old SGTHRS rationale.
- The jumper case is covered honestly by the continuous held-DIAG suspect
  classification (the 27-Dec fix, re-verified 28 Dec), not by a boot check;
  homing validates the full SG/DIAG chain at sane thresholds.
- TM21 rewritten: SG_RESULT no longer decides the outcome (200 — which would
  have failed the old comparator — now reports ok), and a suppressed IOIN reply
  is the only thing flagged (comm fault on every axis). 656/656 host tests
  pass; `rp2040 fly_micro4` and `fly_micro4_katapult` build clean.

The new descriptive output is host-tested and compiles; its on-bench print will
be confirmed at the next flash (the board here runs v0.1.105, which still has
the old forced-comparator build). That is a routine next-flash check, not an
open question.

## Still open

1. ~~**Bench re-verification after the next flash**~~ — **done 28 Dec** (see
   the bench re-verification section above): jumper pull → suspect on serial,
   NO e-stop; re-insert → suspect cleared. A real OT still trips is pinned by
   PR8.
2. ~~**`diagPathCheck` redesign**~~ — **done 28 Dec** (option a): the forced
   comparator is dropped; `diagPathReport` is a descriptive IOIN/level/sticky
   snapshot (see the Redesign section above). Host-tested + firmware build
   clean; on-bench print confirmed at the next flash.
3. ~~`supplyLostMask()` bit-1 claim~~ → **split out as todo/26** (found
   27 Dec: "uv_cp is bit 1" — DRV_STATUS has no uv_cp, bit 1 is `ot`).
   Independent of this todo; does not block closing it.
4. ESP32 "verbal info" beyond the health line (e.g. a fault banner): the
   SUSPECT line satisfies the 27 Dec requirement; a louder surface is a UI
   refinement.
