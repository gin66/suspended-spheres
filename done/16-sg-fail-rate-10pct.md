# SG read failure rate is nearly 10%

Status: resolved (28 Dec: does NOT reproduce on v0.1.105 — dedicated SG loop
0/2000, fresh home ~1%, cumulative read layer 0.5%; not 10%)
Group: sg-diag (SG_RESULT + DIAG observability)

## Observed

- `sg_fail` rate is nearly 10%.
- In the past, much better values were seen.

## Next step

Investigate why SG reads now fail at ~10% where they previously failed
rarely, and restore the previous behaviour.

## Re-verification 28 Dec (v0.1.105 build 1798450108) — does not reproduce

Re-checked the current SG read fail rate before treating this as live. Evidence:
doc/bench/todo16_current_sg_failrate_20261228.log.

- **Dedicated SG loop (`timeuart <axis> 500`, idle, all four axes): `ok=500/500`
  on every axis — `nostart=0 stoplow=0 diag=0 badframe=0`.** 0/2000 SG reads
  failed. Timing is tight and consistent (sg_read mean ~647 us, max 706-815 us;
  refresh ~3894 us).
- **Fresh homing (`home 0`):** measure `sg_fail=1 / sg_read=69` (~1.4%),
  search/retract `sg_fail=0 / sg_read=87` (0%). The odd measure-phase failure
  is a *while-moving* read — the bit-bang TMC UART shares core 0 with step
  generation — while the idle dedicated loop is 0%.
- **Cumulative read layer since boot (`stats 0`): `rd_fail=83 / rd_att=17370`
  = 0.48%** (nostart-dominant: 68 nostart, 8 stoplow), far below 10%.
- Today's other home logs agree: `home_cycle_v01105` shows many phases at
  `sg_fail=0` even at `sg_read=223`, measure-phase failures topping out around
  3/67; the 28-Dec todo02/03/08/13 traces show sg_fail 0-4 early then 0.

The ~10% figure (filed 22 Dec, fc4c65b) does not reproduce on v0.1.105. The
current rate is 0% (idle dedicated loop) to ~1-4% (while-moving homing
measure), and the read layer as a whole is ~0.5%. Context: the 1-Dec wire-layer
work (6a5a8a3 size the byte-0 start window from SENDDELAY; d04a072 drop the
3x read retry so the true per-attempt rate is what gets reported; 03edc9d
add the timeuart SG-loop breakdown) plus the todo/15 redesign that removed the
interleaved-write diag-path context (no more SGTHRS force/restore writes around
reads — the 26-Dec note tied that context's 5/20 IOIN reads to this todo) left
the SG read path reliable. Nothing to restore: the behaviour is already at or
better than the "previously much better values" this todo asked for. The exact
22-Dec trigger is not pinned (no 22-Dec data retained), but the measured current
state is unambiguous.

Residual note (not a blocker): while-moving SG reads still fail at ~1% (vs 0%
idle), consistent with bit-bang UART timing under step generation on core 0.
Homing tolerates it (the band/DIAG logic counts sg_fail and continues), and it
is far from the reported ~10%. If it ever needs squeezing, the gaplog recorder
(19fde07, todo/24) is the tool; no action warranted now.
