# UART window: name the measured contract

Contract: `doc/motion_streaming_whitepaper.md` §5.6.2.
Why: `doc/rp2040_audit.md` §4.6.
Test rule: `doc/motion_streaming_tdd.md` §15.

Do not change the 64-bit width. Do not restore `drain_reply`.

Done when `./tests/run.sh` exits 0. Do not flash.

- [ ] Replace the two identical `64u * 4u` expressions in `tmc_wire.cpp` with two named constants, both 64 bit-times, byte 0 and later bytes. The comment states that both are 64 bit-times because the bench rejected a two-bit later-byte search (`0c2c65c`), and that a later byte is still contiguous so a distant edge inside 64 bit-times is accepted on purpose.
- [ ] Add a waveform whose byte-1 start sits outside two bit-times and inside 64. `read_reply` accepts it. A second waveform whose byte-1 start sits outside 64 bit-times is `NoStart`. `TW1`–`TW7` stay on-time replies. `sim_wait_start`'s private 64-bit copy is deleted or it calls `tmc_wire::wait_start`.
- [ ] `TW8` stays the slow-stop-bit case (reply 0–5% slow). The default sim reply may stay 3% fast. The new waveform is explicit, so the fast default no longer hides the window.
