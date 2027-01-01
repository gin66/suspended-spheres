# 70 — Fly CAN chattiness and arb-lost scaling to 30 boards

Status: open. Measured on the bench 2027-01-01, production v0.1.132.

Group: bus (CAN)

## Observed

During the 600.5 s single-board outputs-on soak
(doc/bench/tmc2209/2027-01-01-uart-outputs-on/soak-10min-183106.log),
with the one Fly **alone** on the bus, the Fly `arb` counter climbed
22 → 39: **17 arbitration losses in 10 minutes** (~0.03/s) while the
panel pushed ~4 000 frames/s. Fly `err=0` `drop=0` throughout; the
panel counted no new bus errors (todo/60). Every arb loss is a Fly
transmit that had to retry, so it is latency, not loss.

## Concern

At 30 boards each Fly adds its own periodic traffic (heartbeats, status
reports, span/health pushes) to the same bus the panel floods with the
motion feed. If each node loses arbitration at the single-board rate or
worse, the aggregate retries and the panel's frame pacing degrade with
node count. The bench cannot see this with one board.

## Questions

1. What does a Fly actually transmit periodically, and at what rate?
   (Inventory the chatty senders before changing anything.)
2. Are the 17 losses concentrated in the show's sync/window boundary or
   spread evenly?
3. Does the delivered design need every node on one bus at 1 Mbit/s, or
   is segmentation (todo/60 discussion) the real answer?

## Suggested next step

With 2–3 boards paired, log Fly `arb`/`err` deltas and panel
`bus=`/`txfail` deltas per board count; the slope in boards is the
scalability number. Do not change send rates until the inventory in
question 1 is on the record.