# Static pose fields (todo 43 amendment)

A pose is a time-independent position field over the grid, evaluated by the
shared `lib/pattern_core` (`OP_POSE`, `pose_value_um`) so `pattern_check`,
the panel, the tests and the webapp use one definition.  Values are in
micrometres on the 2000 mm authoring scale: 0 is the top, 2 000 000 is the
end.  A pose layer is an absolute position field, not an offset from
`base_um`.

| # | Name | Field on a `cols × rows` grid (authoring scale) |
|---|------|-----------------------------------------------|
| 1 | ALL ZERO | 0 |
| 2 | ALL MID | 1 000 000 (½ stroke) |
| 3 | ALL END | 2 000 000 (end of stroke) |
| 4 | TILTED PLANE | `z/H = 1 - (c/(cols-1) + r/(rows-1))/2` |
| 5 | CENTRE PEAK | `A·exp(-r²/(2σ²))`, `A = 0.20 m`, `σ = 2` cells |
| 6 | SINE XY | `H/2 + A·sin(2π(c/cols + r/rows))`, `A = 0.20 m` |

The plane is linear because it is the additive form in normalized grid
coordinates; it equals `H` at `(0,0)` and `0` at `(cols-1, rows-1)`, and
every value satisfies `z/H + c/(2(cols-1)) + r/(2(rows-1)) = 1`.  It is flat
and tilted relative to the ground plane.

The centre peak uses the grid cell centers: `r²` is distance from
`((cols-1)/2, (rows-1)/2)` in cells, implemented with integer doubled
coordinates and an integer Q16 exponential.  Outside `r > 3σ` the value is
exactly zero, so the corners and the outer field are at pos 0.

For SINE XY the default reading from the open point in the todo is kept: one
two-dimensional diagonal wave `sin(2π(x/X + y/Y))` (diagonal ridges), not the
orthogonal egg-crate sum.  It completes one period across the grid in each
axis: phase advances by 1 over `cols` cells in x and over `rows` cells in y.
The amplitude defaults to 0.20 m.

## Relation to the stored stroke

The shown scale is the authoring scale.  The panel bakes a pose take for the
configured grid and scales each assigned motor's target by that motor's
stored usable stroke `L_i`:

* ALL ZERO / ALL MID / ALL END / TILTED PLANE / SINE XY are fractions of
  `L_i` (`target = nominal · L_i / 2 000 000`), so "mid" and "end" are the
  motor's own stroke.
* CENTRE PEAK is a physical depth (`A = 0.20 m` downward from pos 0); a
  stroke shorter than the field is scaled down by the node's normal
  take-extent rule.

The take extent sent to the boards is the maximum target over assigned
motors.  A pose that exceeds a shorter motor's stroke is therefore scaled
down by `mc_take_segment_to_physical` exactly like any other take
(FR-MOT-017).

## Stream duration

The node's gap-closing tracker reduces the position difference with a time
constant of about 4 s (whitepaper §4.2).  The tracker only runs while the
stream is active, so the panel streams the static field for the configured
transition time plus the gap-closing bound `PC_POSE_GAP_CLOSING_MS = 16 000`
ms (four tracking time constants).  With the default 4 s transition the
take is 20 s long; all motors land on the field before the stream ends.
STOP is always available and stops the stream and every board.

## Fleet simulation

`tests/fleet_sim_engine.cpp` runs each pose through the production bake,
HBP encoder/planner, `fly_loop::iterate` and `playback` on the host BSP
stubs for 30 boards / 120 motors.  `tools/fleet_sim` writes the nodes'
actual reported positions and facts (homed, range, fault) as JSON lines to
`work/fleet_sim.jsonl`; the webapp `Simulated installation` switch reads
the last line through the Vite `/api/sim` endpoint and renders it.
