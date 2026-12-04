# Bench acceptance

Only after an explicit flash request. These checks accept
`rp2040-e06-stepper-rebase.md`, `rp2040-e07-uart-window.md`, and
`rp2040-e10-serial-arm.md`. They are not a substitute for the host tests.

- [ ] On an `SS_RELEASE=1` image, USB serial is silent through boot.
- [ ] `help` prints the command list. `pos` answers. A reboot is silent again.
- [ ] A CAN home while disarmed still runs and prints nothing. The same home after `help` prints the trace.
- [ ] One home completes and the backoff runs (the `703bf78` failure). The node does not freeze on accept (the `b0beb9e` failure).
- [ ] A span run still completes at the slowed fast-move speed from `e073d69`. The reported height is unchanged by the move of the Hz conversion.
- [ ] UART `status` and `timeuart` still read `SG_RESULT` on the current rig. The 64-bit window was not narrowed.
- [ ] Re-measure the per-bit UART reader: turnaround for `SENDDELAY` 2 with idle 4, abort/retry, and a reply at 0.95 of the request baud. The baud stays 250 kBaud.
