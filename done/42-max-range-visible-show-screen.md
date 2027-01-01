# 42 — Effective max range visible on the SHOW screen

Status: resolved (2027-01-01) — implemented in 422ad10, flashed in panel
v0.1.131/v0.1.132; host PNGs EN/IT audit clean; SHOW max-range line
bench-confirmed by the operator; display and pushed value share
commission_effective_l_min_0p1mm(); payload honesty fixed (unmeasured
axes push 0, no nominal fallback). Reported 28 Dec during the todo/40+41
design discussion:
"nominal we should have 2m. current bench using a smaller value.
consequently the actual range is the minimum range of all steppers. This
means, the 2m is actually not so much valid. … and that max range distance
should be visible - e.g. in animation screen."

## Problem

HBP animations are authored on the 2000 mm wire scale (code 0 = 0 mm,
code 65535 = 2000 mm). The stroke they can play is `L_min`, the shortest
stored range. A take that fits plays as authored millimetres. A take larger
than `L_min` is scaled down to it (whitepaper §geometry, `FR-MOT-017`,
todo/41). On the bench the real usable stroke is ~1.4–1.5 m. The 2000 mm
figure is an authoring scale, never a stroke (todo/40).

Nothing on the panel shows the operator that stroke: the SHOW screen lists
the animations but never the range they are limited to, so a "2 m"
animation is either scaled down or, as on 28 Dec, was played as 2 m and
hit the endstop (todo/18).

## Work

1. SHOW screen (playlist / library): show the effective max range in mm —
   the `L_min` the panel pushes — updated when the span / `L_min` config
   changes. The host PNG harness (`esp32gui/host`) covers the screen change
   (AGENTS.md screen-preview rule).
2. Implement the decided source (decision 28 Dec, owner): **derive the
   minimum.** `L_min` = the minimum stored usable stroke
   (`span_store_usable_0p1mm`) over all commissioned axes with a measured
   span; the operator cap (the existing `span L_min` config) may only sit
   below that minimum, never above. HBP files stay authored on the 2000 mm
   wire scale. A take that fits `L_min` plays as authored; a larger take
   is scaled down to `L_min`, speeds included (todo/41). The displayed
   value must always equal the pushed value.
3. Payload honesty: an axis without a measured span must be pushed as
   unknown (0), never as the nominal `L_min` — `commission.cpp:722`
   currently falls back to `l_min_0p1mm`, which would publish the 2000 mm
   authoring scale as a range. `FR-MOT-017` forbids that. May move to
   todo/36 if the owner prefers; the node side of the refusal is todo/40.

## Acceptance

- On the bench (`L_min` < 2000 mm) the SHOW screen shows the effective max
  range in mm; changing the span / `L_min` config changes the display.
- The displayed value equals the `l_min_0p1mm` of the geometry frame the
  panel pushes (host test or bench evidence).
- The pushed `l_min` is min(configured cap, minimum usable stroke over all
  commissioned axes); a cap raised above that minimum is refused or clamped
  with a visible reason.
- Work item 3 is fixed, or explicitly re-assigned to todo/36 with a
  reference.