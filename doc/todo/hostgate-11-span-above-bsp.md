# Span policy leaves the BSP file

`lib/span_measure` is the sequencer. `span_measure_bsp.cpp` still chooses
policy: `d.settle_ms = 1000`, and it pulls homing defaults, microsteps,
and `steps/mm` by calling firmware functions.

- [ ] `settle_ms`, the fast-move speed, and the step conversion are
      arguments `span_measure` already has, or fields of its config in
      `lib/`. The BSP file copies driver readings into that config and
      does not pick the numbers.
- [ ] `op_send_report` packs with `mc_pack_span_report` and sends. The
      pack is already tested. The BSP file does not format a second
      meaning of the same fields.
- [ ] A host test of the span sequence uses the recorded AX2 accept
      (`results.txt`, clean rows, N about 28.74). The reported turns
      come from that accept. `height == n_steps / 2` is not the oracle
      unless the sequence's own definition says so, cited next to the
      assert.

Done when `span_measure_bsp.cpp` contains no numeric literal except a
register address or a pin.
