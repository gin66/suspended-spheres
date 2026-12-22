# Suspended Spheres — implementation plan

## Release goal

- Commit the completed changes with a new release number.
- Final release tag: `v0.1.93` (the previous release was `v0.1.92`).
- Build and flash the final ESP32 image with the Fly image included.
- Run the host tests and firmware builds before flashing.

## Homing / endstop sequence

Current behavior: when the stepper hits the endstop, it rests for 10 s and then backs down.

Required behavior:

1. Hit the endstop.
2. Wait 1 s.
3. Back down very slowly: move 1 cm in 9 s.
4. Then move to the normal back-down position.
5. Apply this sequence to every homing at both endstops.
6. During back down from homing, use the ramp generator.
7. Start the next motor homing already during the back-down phase; do not leave the next motor idle while the current axis backs down.

## Animations / playback

Reported problem:

- Animations are not working.
- `LOADING` is very slow.
- `sine_60s.hpp` needs approximately 10 s (?) before it can run.
- Trying to run it stops immediately with `FAIL`.
- Expected behavior: from whatever positions the balls are in, accelerate with an animation-like profile (not maximum acceleration/speed) toward the moving target position until the axes are in sync.
- Execution must be possible with only one assigned motor.
- The host tests are apparently not sufficient; the `MOVE_TO` commands for the boards are not executed.

Relevant log evidence:

```text
[2690.143][I][show] loaded sine_60s.hbp: 120 balls, 2000 windows, 60000ms
[2690.144][I][show] 4 of 120 positions active
[2690.144][I][commission] MOVE_TO board 0 axis 0 target 505 mm
[2690.156][I][commission] MOVE_TO board 0 axis 1 target 530 mm
[2690.156][I][commission] MOVE_TO board 0 axis 2 target 513 mm
[2690.168][I][commission] MOVE_TO board 0 axis 3 target 478 mm
[2690.168][I][show] start transition: 4 axes moved to first position
[2692.340][I][show] play sine_60s.hbp
[2692.381][W][commission] MISS board 0 group=0 ctr=0 01 00 00 00
[2692.381][W][commission] MISS board 0 group=1 ctr=1 00 01 00 00
[2692.393][W][commission] MISS board 0 group=2 ctr=2 00 00 01 00
[2692.393][W][commission] MISS board 0 group=3 ctr=3 00 00 00 01
[2692.382][W][show] resend group 0 board 0
[2692.622][W][commission] MISS board 0 group=6 ctr=6 fe fe fe ff
[2693.619][W][commission] fault board 0 state 5 flags 0x20
[2693.619][E][show] node fault during show
```

The log also contains repeated `MISS` reports for groups 4, 5, 7–24 and repeated `resend group ... board 0` messages. These are evidence of missing board responses and must be investigated rather than treated as a host-test-only issue.

## Motor directions

- Check whether motor directions are currently hardcoded.
- AX0/AX1 use one direction and AX2/AX3 use the other, while the spool winding alternates AX0/AX1/AX2/AX3.
- Make the directions configurable from the **ALIGN MOTORS** screen.
- Store the configured directions in non-volatile configuration.

## Motion safety margin

- If homing was done, the FORWARD/BACKWARD buttons must not run into the endstop.
- If double-homing was done, this must be valid for both directions.
- Add a 0.5 cm safety margin.

## Panel UI / language

- Changing the panel UI language back to English does not work: the switch takes effect only after a reset. Changing away from (or into) English at runtime must apply without reboot, and the persisted preference is already in place — find why a language change back to English specifically fails (e.g. stale cached string table / only re-rendering on reset) and fix it.

## Documentation and verification

- Update the documentation for the homing sequence, ramp-generator back-down, next-motor homing, animation playback, motor-direction configuration, and safety margin.
- Host tests alone are not enough for the reported animation failure; verify the actual board command path and real-panel behavior.
- Run all relevant host tests and firmware builds before the final release.
