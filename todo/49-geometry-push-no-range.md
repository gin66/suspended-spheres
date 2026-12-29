# 49 — Geometry push turns the authoring scale into the stroke when no span is stored

Status: open (found 29 Dec 2026 while preparing the bench re-test of the
stroke rule; code-evidenced, not yet HW-exercised). Fixed 29 Dec in the
todo/47 work: the geometry push now carries `l_axis = 0` through the
host-tested `pc_axis_range_0p1mm` (panel_core), host repro R6-G6 + PS4;
awaiting HW test.

Group: geometry / stroke rule (FR-MOT-017)

## Observed

`esp32gui/src/commission.cpp`, `commission_send_geometry`:

```cpp
const int32_t l = span_store_usable_0p1mm(span_store_get(board_id, (uint8_t)a), circ);
g.l_axis_0p1mm[a] = l > 0 ? (uint16_t)l : g.l_min_0p1mm;
```

When an axis has no stored span (`turns = 0` → usable 0), or the stored
span does not cover both margins (usable ≤ 0), the panel pushes the
global span setting (`l_min`, default 2000 mm) as that axis's range.

The node reads `l_axis` as range knowledge (`lib/fly_loop/src/fly_iterate.cpp`,
`axisFacts`): `l_axis > 0` becomes `span_steps`. The node contract
(`lib/fly_node/include/fly_node.h`, `AxisFacts.span_steps`) says
`span_steps == 0` is the "no range" state that makes FR-MOT-017 refuse
multi-motor runs, and the `axisFacts` comment states the intended
contract: `l_axis` is "0 when no span is stored".

So after any geometry push the node never sees "no range": an axis with
no stored span is treated as having a 2000 mm stroke. The authoring
scale silently becomes the stroke — the failure class of the 28 Dec
endstop incident. The panel's own show gate still refuses play (it
checks the stored turns, not `l_axis`), which masks the hole in the UI.
The host suite misses it: the fly_node tests set `span_steps` directly
and nothing covers the panel-push fallback.

Introduced by 5688992 ("position: one 15-bit PARAM frame; geometry and
HBP mapping in the fly"), before the stroke rule; the stroke-rule work
did not address it.

## Impact

- FR-MOT-017 node-side refusal — "a command that moves more than one
  motor is refused when any motor it would move has no stored range" —
  is unreachable through the panel-push path.
- A streamed multi-motor run on an axis without a stored range is held
  at a 2000 mm band instead of being refused.
- The bench no-range acceptance cases cannot pass until the push sends 0.

## Next step

1. Host repro that fails against the current code: with no stored span
   the panel-push path must carry `l_axis = 0`, and the node must then
   refuse a multi-motor plan. `commission.cpp` is device-only code; the
   repro seam is an open question — move the l_axis computation into the
   host-tested panel core, or unit-test the panel-side fallback
   separately from the fly_iterate zero-l_axis boundary.
2. Fix: push 0 when no span is stored; decide and document the
   usable ≤ 0 case (a stored span too short for the margins).
3. Bench: re-run the no-range acceptance cases afterwards.

## Acceptance

- No stored span → the geometry push carries `l_axis = 0` → the node
  refuses animation, sine and all-motor commands, while a manual
  single-motor move runs as requested (FR-MOT-017 exception).
- Stored span → the push is unchanged (usable stroke) and the node
  holds the stroke.
- The host repro is red against the tree before the fix.

## References

- `doc/system_requirements.md` FR-MOT-017.
- `doc/motion_streaming_whitepaper.md` geometry section.
- `esp32gui/src/commission.cpp` `commission_send_geometry`.
- `lib/fly_loop/src/fly_iterate.cpp` `axisFacts`.
- `lib/fly_node/include/fly_node.h` `AxisFacts.span_steps`.