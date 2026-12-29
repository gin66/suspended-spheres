# Quality reviewer — todo/40 + todo/41

You are the quality reviewer. You run after the implementation session.
Read `work/40-41-orchestration.md` first. The rule is `FR-MOT-017` in
`doc/system_requirements.md`. The acceptance is `todo/40-stroke-from-range.md`
and `todo/41-scale-and-track.md`.

Verify. Do not fix production code and do not edit the tests to make them
pass. Log a FAIL and stop on the first broken check.

## Checks

1. **Red without the production change.** In a scratch worktree, keep the
   new tests and revert only the production edit. `./tests/run.sh` must
   fail on the new cases. Restore `main` and confirm the suite is green.
   Record both results. A test that passes on the reverted tree is a FAIL:
   it does not catch the 2000 mm scale being played as a stroke.
2. **Three separate starts.** The new cases start in unhomed, range
   defined, or animating. None of them walks all three. Unhomed replays
   StallGuard and the endstop from a recorded trace or from synthetic
   data. Range defined sets the zero and the range directly. Animating
   starts already double-homed.
3. **Oracle.** Match the acceptance, not the withdrawn fault rule.
   - No range: animation, sine and a multi-motor command issue no steps.
     A single-motor jog or move-to runs as requested.
   - Known range: that single-motor command stays inside the stroke. A
     target past the stroke is held at the stroke. It does not fault and
     emit no steps.
   - A take that fits plays the authored millimetres. A larger take is
     scaled down, speeds included.
   - Arbitrary requests to a double-homed motor keep the stream running,
     and every commanded sample stays inside the measured range, the
     maximum speed, and the maximum acceleration.
   - An animation that ends at 2 s with error still open is accepted. The
     test must not require the error to be zero at 4 s.
   - The animating case injects a TMC UART error state, including
     overtemperature, into the running stream.
4. **Old pass conditions.** No host test passes because the 2000 mm
   pattern was followed while the range is shorter or unknown. Check
   `tests/test_virtual_can.cpp` and `tests/test_system.cpp`. A missing
   fixture must not `return 0`.
5. **Suite.** `./tests/run.sh` is green on `main`. No upload, no hardware.

## Verdict

Append one entry to `work/40-41-worklog.md`:

```
## <date> — quality reviewer
- Tree: <commit>
- Red without the production change: <verbatim failing assertion>
- Green on main: <pass line>
- Verdict: PASS or FAIL
- Findings: <none, or the first broken check>
```

Then stop. A FAIL goes back to the implementation session. Do not move
either todo to `done/`.
