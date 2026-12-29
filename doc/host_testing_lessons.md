# Lessons learned: the rp2040 host-test program

- **Date:** 2026-12-04
- **Tree:** `v0.1.88` (`de5a929`), the first image built from the completed
  `rp2040-e01` … `rp2040-e11` work and taken to the bench under
  `doc/todo/rp2040-e12-bench.md`.
- **Scope:** the Fly-Micro4 host harness (`tests/`, `lib/`) against the node
  program (`rp2040/src/hw_untested/`). The panel is out of scope.
- **Evidence:** the bench session that produced `version 0.1.88 build
  1796380640 dirty 0`, the serial home trace, and the test sources named
  below.

---

## 1. What happened

The e01–e11 program was the response to `doc/rp2040_audit.md`: the host suite
passed while the program that runs on the Fly was untested. The program added
tests and a coverage gate, and finished with 535 passing tests and a clean
`tests/fly_coverage.sh`.

Measured against its own objective, the program failed. It raised the test
count and the coverage number, but it did not deepen coverage of the boundary
it was created for, and the first image built from it regressed on that
boundary.

The image failed on the bench. On AX0 (c30, 106.67 steps/mm) a CAN home
reached the stop and then kept going. The accept was finally taken through
the SG read's `DiagAbort` (`abort=1`), with no event visible to the DIAG poll
(`ev=0`); the DIAG level had been high for roughly 1.2 s before the accept was
recorded. The previous image on the same rig did not show this run-on.

The failure is not in a planner formula. It is in the accept/stop boundary:
`homing.cpp` → `fly_bsp_hw.cpp` → `stepper_axes.cpp` → FastAccelStepper, and
the RP2040 DIAG latch. None of that code is linked into `motion_core_tests`
(`doc/rp2040_audit.md:21`). The suite therefore had no way to see it, and it
did not.

---

## 2. Why the tests passed

### 2.1 The failing code is not in the test binary

`tests/CMakeLists.txt` links `homing_core`, `stepper_core`, `tmc2209`,
`diag_latch`, and the other shared libraries. It does not link `homing.cpp`,
`fly_bsp_hw.cpp`, `stepper_axes.cpp`, `bsp_rp2040.cpp`, or FastAccelStepper.
The audit said this before the e-series started (`doc/rp2040_audit.md:13-36`).
e01–e11 moved orchestration into `lib/fly_loop` and got coverage on the moved
functions, but the adapters that turn a planner result into a motor stop still
run only on the board.

### 2.2 SC6/SC7 test the premise, not the library

`tests/test_stepper_core.cpp` contains a `ContractDouble` written with the
fix. Its stop methods are:

```cpp
void force_stop_and_new_position(int32_t p) {
    ++fsn_calls;
    move_active = false;
    move_dropped = true;      // the queue stops; the following move is dropped
    position = p;
}
```

`SC7` then asserts that `forceStopAndNewPosition` drops the backoff and that
`getCurrentPosition` drops it, while `SC6` asserts that `forceStop` + `resume`
keeps it. The double is the oracle for the claim. It never links
FastAccelStepper, so it cannot see what the real library does:

- `FastAccelStepper::forceStop()` suspends new commands but the stepper
  command queue is still processed; the header bounds that to about 20 ms
  (`FastAccelStepper.h:440`).
- `FastAccelStepper::forceStopAndNewPosition()` stops the stepper interrupt
  and empties the queue (`FastAccelStepper.h:456`).

The double models `force_stop()` as a clean stop and
`force_stop_and_new_position()` as a move-dropper. Neither call executes the
library. Whether the bench run-on came from that difference, from the DIAG
latch path, or from both is for the next fix to establish; the point here is
that this test cannot tell.

The rationale “e06 removed `forceStopAndNewPosition` to stop dropping the
backoff” is therefore not a measurement of FastAccelStepper 2.0.2. It is a
property the test double was given in the same commit that changed the code.
The test cannot fail on the real behaviour, because the real behaviour is not
in the binary.

### 2.3 The DIAG tests use a bool latch

`OVR1b`, `OVR2`, and `OVR8` (`tests/test_homing_overrun.cpp`) drive
`PhaseInput.diag` as a boolean the test sets and clears. They test the
decision policy. They do not model the RP2040 IO-bank rising-edge latch, the
sticky bit, the read-and-ack ordering, or a sustained level after the
window-open clear. The audit had already listed `OVR1`, `OVR3`, and `OVR8` as
false confidence (`doc/rp2040_audit.md:104-118`); moving the clear into
`homing_core::stepPhase` did not add the missing mechanism.

### 2.4 Coverage is not behaviour

The e11 gate made `fly_coverage.sh` clean, including `fly_loop` and the moved
homing/span functions. Coverage says the linked lines executed under the
doubles. It says nothing about `homing.cpp`, `fly_bsp_hw.cpp`, the GPIO
peripheral, or the library's queue. The audit's own conclusion was that a
100 % line on that gate “cannot see the table above”
(`doc/rp2040_audit.md:36`).

### 2.6 The audit's closure condition was met by something that cannot close it

`doc/rp2040_audit.md:141-143` names the functions that “still run only on the
bench until `doc/todo/rp2040-e11-gate.md` is done”. The list is `main.cpp`
`setup`/`loop`/`handle_frame`/`guard_endstop`/`apply_stop`; `homing.cpp`
`poll`/`applyResult`/`serviceSearchSg`/`beginAxis`; `fly_bsp_hw.cpp`'s stepper
ops; `stepper_axes.cpp`; and `bsp_rp2040.cpp` `rp_wait16` and the GPIO IRQ.

The e11 file asks for three things: `./tests/run.sh` exits 0, `fly_coverage.sh`
is clean for `fly_loop` and the moved homing/span functions, and `pio run`
links. None of those can execute any function on that list on the host. The
commit `de5a929` then deleted the file with the message “tests: close the
rp2040 e11 host gate”.

So the record says the gate closed while every item it was defined to cover is
in exactly the same place: on the bench. This is the central failure. The audit
did not merely warn about a risk; it made e11 the condition for closing that
risk. e11 was then scoped to something that cannot meet the condition, and the
condition was declared met anyway.

### 2.5 Tests written beside the change inherit its model

The audit records several cases where the oracle was rewritten in the commit
that changed the formula: `HC10` moved from 50 to 49 in `75799b4`, `span
sequence height` was rewritten with each sequence change, and the replay
thresholds were fitted to the November recordings
(`doc/rp2040_audit.md:88-92`). The e-series continued the pattern: SC6/SC7
were added with the rebase change, and OVR8 was rewritten with the clear
change. A test that is written from the implementation's model cannot detect
that the model is wrong.

---

## 3. Root causes

1. **The boundary was drawn at the wrong place.** The doubles sit at
   `force_stop` / `set_position`, where the application calls the library.
   The mechanism that failed — a queued step stream and a hardware edge latch
   — is on the far side of that boundary. A call-count double there is a
   model of the application's intention, not of the hardware.
2. **The tests encoded conclusions instead of measurements.** “`forceStop`
   keeps the backoff; `forceStopAndNewPosition` drops it” was never
   reproduced against FastAccelStepper 2.0.2. It became a comment, then a
   contract, then a test.
3. **“Done when `./tests/run.sh` exits 0” rewarded tests that could not
   fail.** Every e-file had that exit condition. None required the new test
   to fail on the parent commit, or to use a recorded trace, or to be checked
   on the board.
4. **Coverage became a completion target.** e11 removed guards to make the
   gate clean. That made the code smaller and the record greener, while the
   unlinked adapters stayed exactly as risky as before.
5. **The plan mistook a coverage gate for the audit's gate.** The audit made
   e11 the condition for closing the bench-only list. e11 only measured linked
   lines and a link, then deleted its own file. The list was never touched, and
   deleting the file made the contradiction invisible in the record.
6. **The only remaining bench gate was last, and it was manual.** e12 is a
   checklist run after the code work. It found the regression only because a
   person watched the mechanism. A release gate that depends on someone
   noticing a run-on is not a gate.

---

## 4. What to do differently

### 4.1 Contract rules

- Every hardware-boundary contract must have one of:
  1. a recorded bench trace replayed on the host (the existing SG replay is
     the pattern);
  2. a host build of the real third-party library behind a thin shim, so its
     documented queue and timing semantics are executed; or
  3. a named bench gate with an operator-visible pass criterion.
- A call-count double is acceptable only for the application's own call
  policy. It is not acceptable as the oracle for a mechanism inside the
  library or the peripheral.
- If a double states a library property, the property must be cited to the
  library source or a bench measurement in the same commit. “The comment
  says so” is not a citation.
- A fault the bench run does not produce is injected on the host into the
  state where it happens. Overtemperature reported over the TMC UART
  during animation is the example: the bench does not overheat, so the
  animating case injects that UART status. StallGuard and the endstop are
  a recorded trace or a synthetic trace, replayed in the unhomed case.
  The cases start in unhomed, range defined, or animating. A test does
  not have to cross all three.

### 4.2 Test rules

- A test added with a fix must fail on the parent commit. Record the failure
  in the commit message.
- Do not rewrite an oracle in the same commit as the formula it judges,
  unless the new value comes from a measurement and the measurement is in
  `doc/`.
- Keep invariants that survive calibration: “the backoff is issued”, “the
  stop does not run past N steps”, “a sustained DIAG before the window is
  still an accept”. Do not assert today's constant.
- Delete the 100 % line/branch gate as a completion criterion. Keep coverage
  as a diagnostic.

### 4.3 Process rules

- The bench gate belongs in the release path, before a tag, not after it.
  `doc/todo/rp2040-e12-bench.md` is a good checklist; it is not a substitute
  for an automated or recorded bench result.
- Keep an explicit `bench-only` list (the audit's §8 is the start) and treat
  every entry as open risk. e11 did not close that list.
- When a change touches a stop, a latch, a queue, or a hardware timing, the
  commit must name the bench evidence or the replay that covers it. If it
  has neither, it is not done.

---

## 5. Corrections this session requires

- The comments in `lib/stepper_core/include/stepper_core.h` and
  `rp2040/src/hw_untested/fly_bsp_hw.cpp` that describe
  `forceStopAndNewPosition` as “dropping the backoff” are unproven against
  FastAccelStepper 2.0.2 and must be rewritten or removed.
- `SC7` must not be presented as evidence that the rejected call is wrong.
  It proves the double was written to reject it.
- `doc/motion_streaming_whitepaper.md` §5.7/§5.10 must state the real stop
  semantics: `forceStop()` lets already-queued steps run (the header bounds it
  to about 20 ms) while `forceStopAndNewPosition()` empties the queue. The
  accept path's choice needs a measured justification, not a comment.
- The next homing change needs a host test that models the queue-drain
  difference, or a recorded trace that includes the DIAG edge, the accept,
  and the commanded steps between them.

---

## 6. What we will not claim again

A green `./tests/run.sh` is not evidence that the Fly homes safely. A clean
coverage gate is not evidence that a hardware boundary behaves as modelled.
The audit said this on 2026-12-04 before the e-series; the e-series added
tests without changing that fact, and the bench found the difference on the
first image.
