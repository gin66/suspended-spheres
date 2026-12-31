# 44 — Production core: int32 only, no 64-bit or float arithmetic

Status: open. Independent of todo/40-41; the band-edge math is already int32 (`mc_edge_steps_q16`, todo/40-41) and is the pattern for the rest.

## Rule

Production code — everything that runs on a Fly (RP2040, Cortex-M0+) or on the panel (ESP32-S3) — uses no `int64_t`, `uint64_t`, `float` or `double` arithmetic. Both targets emulate 64-bit operations and floating point in software. (User instruction, 29 Dec 2026.)

Millimetre precision is sufficient for the visual effect during movement; the µm-scale domain is over-engineering for the product. The precaution band hold is the exception: it stays exact in step space (SE1), and `mc_edge_steps_q16` shows that exactness fits in int32.

## Current state (29 Dec 2026 audit, partial)

- `lib/motion_core/src/motion_core.cpp`: int64 is the arithmetic mechanism — `round_div`/`div_round`, `mc_um_to_steps_q16`, `mc_steps_to_um*`, `mc_stop_decel_steps_s2`, the segment evaluation (`seg_eval_um`, a per-chunk hot path), the whole Q24 transition planner (`i64_isqrt`, `tr_*`), `mc_position_payout_0p1mm` / `mc_position_from_endstop_0p1mm`, `mc_segment_stop_estimate` (uint64), `mc_fasthash64` (uint64), `mc_bus_*` / `mc_window_plan_ok`. The `int64_t t_us` timebase runs through the public API; the sync `t_us_low` wrap is reconstructed as 64-bit.
- `lib/sine/src/sine.cpp`: float on the Fly (`kPi`, `cosf`, `lroundf`, float speed/accel state) plus uint64/int64 in the range check.
- Not yet audited: `lib/show_core` (int64 parse and bus budget), `lib/playback`, `lib/fly_node`, `lib/fly_loop`, `lib/can_core`, `esp32gui/src` + `ui`, `rp2040/src`.
- The `H3` source check (`doc/motion_streaming_tdd.md`) fails only on `float`/`double` in the core directory; it does not cover 64-bit types or `lib/sine`.

## Work

1. Audit every production source (`lib/`, `esp32gui/src`, `esp32gui/ui`, `rp2040/src`) for int64/uint64/float/double and list every use.
2. Move the position/band domain to a coarse scale (mm, or 0.1 mm — the geometry unit) with integer steps/mm. The wire contract (codes, µm/s speed encoding) is the panel/node boundary and changes only if the audit shows a cleaner break. Verify the chosen domain against FR-MOT-002 / ASM-014 (≤ 50 µm quantisation at the drum) and the T-VISUAL-001 viewing test, and record the decision.
3. Replace the int64 sites one at a time. Exact q16 edge conversion follows the `mc_edge_steps_q16` decomposition. The timebase decision — wrap-aware 32-bit counters versus keeping 64-bit solely for the sync reconstruction — is made explicitly and recorded in `doc/motion_streaming_whitepaper.md`.
4. Replace the float sine in `lib/sine` with integer arithmetic (phase accumulator plus table or polynomial); amplitude, speed and accel state stay integer.
5. Extend the `H3` source check so it also fails on `int64_t`/`uint64_t`/`float`/`double` in the production cores, including `lib/sine`. Host-only directories (`tests/`, `tools/`, `wasm/`) are exempt.
6. Update the host tests that assume the µm/q16 domain. The todo/18 oracles (SE1, E-SGN) and the todo/40-41 repros (FS, PS, ES) stay green unchanged.

## Acceptance

- The extended source check passes on the production tree; `./tests/run.sh` is green.
- `pio run` (rp2040) and `pio run -d esp32gui -e esp32usb` compile.
- Bench motion is visually unchanged (T-VISUAL-001); the band hold stays exact in step space.
- `lib/sine` carries no float; the sine host tests stay green.

## References

- `doc/system_requirements.md` FR-MOT-002, ASM-014, ASM-015.
- `doc/motion_streaming_tdd.md` U4, H3.
- todo/40, todo/41 (the `mc_edge_steps_q16` pattern, SE1/E-SGN oracles).