# Audit — Board Support Package of `rp2040/src/hw_untested`

- **Audit date:** 2026-12-01 (local session)
- **Scope:** `rp2040/src/hw_untested/` (all `.cpp`/`.h`), the shared libraries it calls into, and the host side (`tests/bsp_pc.cpp`, `tests/fly_bsp_stub.cpp`, `tests/*_bsp_pc.*`, `tests/fly_coverage.sh`).
- **Method:** source read of the BSP layers, the shared policy libs, and the host fakes; cross-checked against `doc/todo.md` §1–§11 and `doc/host_test_coverage.md`.
- **Out of scope:** hardware bring-up, release packaging, `esp32gui/`, the web app, `lib/panel_core`, `lib/net_core`, `lib/fleet_core`, `lib/pattern_core`, `lib/release_core` (except where they touch the Fly path).

The §1–§11 and R9/R10 citations below refer to the work order this audit was checked against. That order is retired. The placement rule it named is now `doc/motion_streaming_whitepaper.md` §5.10. Open Fly work is `doc/todo/rp2040-e*.md`.

## 1. The rule under audit

The board-support split must be:

1. **BSP (`lib/bsp` + the hardware impl in `rp2040/src/hw_untested/bsp_rp2040.cpp`) owns only registers and low-level drivers.** Timing primitives, GPIO/SIO/I-O-bank register access, IRQ save/restore, the UART bit-bang, the watchdog/Katapult path. It is reached by the policy code through `bsp::Ops` / `fly_bsp::Ops` function pointers plus a context pointer.
2. **The BSP contains no state variables.** State lives in the policy modules in `lib/` (gated, host-tested) or in the node wiring (`rp2040/src/hw_untested/main.cpp` and the module state of the deferred policy files).
3. **Changing a BSP variable/state is a side effect.** That is the point of the rule: a side effect that only the RP2040 executes is invisible to the host tests, so it cannot be caught by the coverage gate.

## 2. Finding 1 — the one clear violation: DIAG latch state lives in the BSP library

**File:** `lib/bsp/src/diag.cpp` (new in this work; moved off `rp2040/src/hw_untested/bsp_rp2040.cpp` and the `bsp::Ops` struct in `lib/bsp/include/bsp.h`).

```cpp
// lib/bsp/src/diag.cpp
namespace bsp {
namespace {
    int8_t  s_watch = -1;
    bool    s_trip = false;
}
void BSP_RAM(diag_watch)(int8_t axis) { s_watch = axis; ... }
bool BSP_RAM(diag_tripped)()       { ... uses s_watch, s_trip ... }
bool BSP_RAM(diag_trip_taken)()   { ... }
}
```

The register primitives (`diag_pin`, `gpio_irq_events`, `gpio_irq_ack`) are correctly ctx-addressed ops inside `bsp::Ops`; the **latch policy** is a module-scope mutable state singleton in a library that is compiled for both the RP2040 and the host.

Consequences against the stated rule:

- The BSP library now **owns mutable state**, contradicting "the bsp shall not contain state variables".
- The free functions ignore the `ctx` (no `bsp::Ops&` parameter), so the state is global to the process.
- The policy is placed in the BSP library rather than in a policy lib (`homing_core`, `fly_precaution`), which is why the host tests reach it through `bsp::diag_watch/diag_tripped/diag_trip_taken` and the `tests/fly_bsp_stub.cpp` register file.

Verdict: **violation.** The fix direction implied by the project rules is to hand the latch state over through the ops context (or move the policy behind the ctx-based ops, as `fly_bsp::Ops` already does for the register ops).

## 3. Finding 2 — state that still lives in the firmware package instead of in shared lib code

These are module/node-level instances in `rp2040/src/hw_untested/` that the host tests cannot reach, so any bug there is undetected by the host tests (the exact risk the user calls out).

| File:line | State | Category |
|---|---|---|
| `rp2040/src/hw_untested/stepper_axes.cpp:16-18` | `FastAccelStepperEngine engine; FastAccelStepper* axes[4]; bool s_enabled[4];` | enable mirror + engine singleton |
| ~~`rp2040/src/hw_untested/homing.cpp`~~ | `s_defaults`, `s_config`, `s_up_sign_override`, `s_pending_mask`, `s_axis`, `s_homed_mask`, SG stats, `s_phase`, `s_ring`, `s_sg_log`, `s_written_sgthrs` | homing policy instance — **resolved 2026-12-04**: the file is gone and the state is one `homing::Controller` in `lib/homing`, owned by the caller (`doc/todo/hostgate-04`) |
| `rp2040/src/hw_untested/can_node.cpp:36-67` | CAN queue/counters, `board_id`, disc/reident/version pending, posmap/drum pending, `own_version` | node runtime state |
| `rp2040/src/hw_untested/main.cpp:41-50` | `s_node_state`, `s_tmc_ready`, `s_tmc_retry`, `s_boot_done`, `s_bootloader_pending`, `s_boot_start_ms`, `s_status_beat`, `s_health_beat`, `s_health_seq` | node policy state |
| `rp2040/src/hw_untested/bench_console.cpp:18-24` | `s_move_accel[4]`, `s_line`, `s_quiet`, `s_reinit_requested` | bench policy state |

Note that pure decisions from most of these have already moved into gated libs (`homing_core`, `can_core`, `fly_node`, `bench_core`, `fly_precaution`, `playback`, `sine`, `span_measure`). The remaining instances are the wiring/state holders.

## 4. Finding 3 — the binding layer itself is clean

- `rp2040/src/hw_untested/bsp_rp2040.cpp`: register primitives only; the mutable local function-pointer table is bound into a `static const bsp::Ops`. No module state. ✅
- `rp2040/src/hw_untested/fly_bsp_hw.cpp`: stateless op implementations over the shared libs. ✅
- `rp2040/src/hw_untested/sine_bsp.cpp`, `status_led_bsp.cpp`, `playback_bsp.cpp`, `span_measure_bsp.cpp`: only `static const Ops` function-pointer locals. ✅
- The host side mirrors this: `tests/bsp_pc.cpp` implements `bsp::Ops` with virtual time + simulated line; `tests/*_bsp_pc.cpp` implement the module ops over fakes. The one exception is the DIAG latch policy in `lib/bsp/src/diag.cpp` (Finding 1).

## 5. Finding 4 — duplication audit (R10 status)

Already resolved in the current tree (no action required, recorded here for the audit trail):

- `can_node.cpp` `is_motion/field/type/window` + `Type` enum → `motion_core` ✅
- `main.cpp` `move_to` duplicate reject → `fly_node::plan_move_to` ✅
- `can_node.cpp` `parse_version` → `release_core::rc_semver_parse` ✅
- `tmc2209` local register formulas → `tmc_regs` ✅

Still known as deliberate residual state (not duplication): the mutable sequencer/config instances listed in Finding 2.

## 6. Verdict

- **BSP purity: 1 violation found** (`lib/bsp/src/diag.cpp` latch policy state; free functions without context).
- **BSP register-layer purity: clean** (all primitives via ctx; no policy logic in `bsp_rp2040.cpp`).
- **Firmware-package purity: 2nd-order finding** — module state instances remain in `rp2040/src/hw_untested/` that belong in shared lib code per the no-state-in-bsp rule (notably `stepper_axes` enabled mirror, `homing` instance, `can_node` runtime state, `main` node state, `bench_console` state).
- **Host-side detectability:** the current design still allows state in the firmware package and in the BSP layer, which the host tests cannot see. The DIAG policy is the only place where shared-lib state is exercised by host tests, so the gate currently covers it; the other instances are not covered.

## 7. Recommended next steps (no code changed during this audit)

1. Move the DIAG latch policy out of module-scope state in `lib/bsp/src/diag.cpp` into the ops context / a policy lib, so the bsp carries no state.
2. Move the remaining module-state instances listed in Finding 2 into the owning policy lib (or an explicit shared state struct handed over on need).
3. Re-run `./build/motion_core_tests` and `tests/fly_coverage.sh` after any such change; record new gate evidence in `doc/host_test_coverage.md`.

No variables or states were modified during this audit.

## 8. Rule reconciliation (R11, 2026-12-01)

§2 stated the state rule as "policy modules **or** node wiring", while Finding 2
treated node-wiring state as a violation. The binding project rule is
`doc/todo.md` R9/R10, now `doc/motion_streaming_whitepaper.md` §5.10:
`rp2040/src/hw_untested/` holds hardware binding and thin wiring/state; every
**decision** belongs in a gated lib with a host test. The review-failure
trigger is "a decision branch lives in `hw_untested`", not the presence of a
state holder.

Consequences:

- **Finding 2 is not a violation as written.** The listed instances are the
  wiring/state holders the audit itself says remain after the pure decisions
  moved into `homing_core`, `can_core`, `fly_node`, `bench_core`, `fly_precaution`,
  `playback`, `sine` and `span_measure`. They stay where they are, provided no
  decision branch is added to them (already enforced by R9/R10).
- **Finding 1 stands.** `lib/bsp/src/diag.cpp` holds the rising-edge *decision*
  and its state as a hidden module singleton, in a lib that is not on the
  coverage gate. Move it into a gated policy module with explicit, passed-in
  state; keep `lib/bsp` register-only.

Recorded as the binding reading for R11.

## 9. Resolution status (R11, 2026-12-01)

**Finding 1 — resolved.** The DIAG latch is now a gated policy module with
explicit state, and `lib/bsp` is header-only:

- New `lib/diag_latch/{include,src}`: `State { int8_t watch; bool trip; }` and
  `arm(State&, axis)`, `poll(State&, const bsp::Ops&)`, `take(State&)`. No
  module-global; the caller owns the instance.
- `lib/bsp/src/diag.cpp` deleted; `bsp.h` keeps only the register primitives
  and `kEdgeRise`.
- `lib/tmc2209` owns one `diag_latch::State`; `lib/tmc_wire::Config` carries a
  `diag_latch::State*` and polls it once per bit. Host `bsp_pc` is unchanged
  apart from dropping the old global reset.
- Host evidence: `DIAG1`–`DIAG5` cover arm/poll/take, re-arm without a lost
  trip, disarmed poll, no edge, unmapped pin, and ack-once. `motion_core_tests`
  passes (463). `lib/diag_latch/src/diag_latch.cpp` is on the gate at
  100.00 % lines / 100.00 % branches.
- Firmware evidence: `pio run -d rp2040` links. `rp2040/check_bsp_ram.py` now
  requires `diag_latch::poll` and prints "BSP RAM check: wire entry points are
  in RAM".

**Finding 2 — confirmed, not extracted.** Per §8 these holders are permitted
wiring/state; their control decisions already run through gated helpers
(`homing_core`, `can_core`, `fly_node`, `bench_core`, `stepper_core`). The
remaining branches in those files are hardware adapters, wire-boundary guards,
state-holder bookkeeping, and display/print formatting — the reasons those
files are off the gate. Two residuals were checked and kept: the `0xF`
driver-fault predicate in `homing.cpp` is a chip status-mask read, and the
`can_node.cpp` field→axis lookup is a runtime state read (its pure predicate
already exists in `can_core::owns_field`). Neither is mutable policy state in
the BSP.

**Finding 4 — confirmed no-action.** `can_node.cpp` uses `mc_id_make` /
`MC_TYPE_*`, `main.cpp` uses `fly_node::plan_move_to`, and version parsing uses
the tested `release_core` path.

**Gate.** `tests/fly_coverage.sh` is clean: every required unit, including the
new `lib/diag_latch/src/diag_latch.cpp`, is at 100.00 % lines and branches.
The former R10 branch misses are closed by `tests/test_motion_edges.cpp`, the
malformed-HBP2 suite in `tests/test_show.cpp`, and the best-effort current read
in `tests/test_tmc2209.cpp`; a few provably dead defensive branches were
removed. `pio run -d rp2040` links for `fly_micro4` and
`fly_micro4_katapult`, and the BSP RAM check passes.