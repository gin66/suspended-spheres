# Frame composition

Contract: `doc/motion_streaming_whitepaper.md` §5.8.2.
Why: `doc/rp2040_audit.md` §4.1.

`handle_frame`'s decisions move into `fly_loop` (or into functions `fly_loop`
calls). `fly_node::classify`, `plan_stop`, `plan_home`, `plan_jog`, and
`plan_move_to` stay the planners. The new tests cover the fan-out the
planners do not.

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] `STOP` and re-identify return the `plan_stop` actions in order: cancel span, cancel homing, stop playback, stop sine, stop axes. Re-identify does not disable axes.
- [ ] `MOTOR_DISABLE` returns cancel homing, cancel span, stop playback, stop sine, then disable of the mask (`0` means every axis). `MOTOR_ENABLE` returns enable of the mask and no cancel.
- [ ] A HOME frame returns stop playback and stop sine, then either span start or homing start. `HOMING` is set only when that start effect is accepted by the caller-supplied `start` result. A `HomeKind::Reject` returns no start and does not change node state. Span start failure is the same.
- [ ] `ENTER_BOOTLOADER` returns cancel homing, stop playback, stop sine, and sets `bootloader_pending`. The early return is the poll-order test.
- [ ] Jog and move-to return stop playback, stop sine, and the `fly_node` plans. `fly_loop` does not call `currentPosition`. The caller passes `current_steps` in the facts, the same way `plan_jog` already consumes them.
