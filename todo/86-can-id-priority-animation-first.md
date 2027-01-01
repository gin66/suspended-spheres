# 86 — CAN-ID priority: panel animation must win arbitration, all else lower

Status: open. Operator decision 2027-01-01, after closing todo/60.

Group: bus (CAN)

## Motivation

- The arb counters are what remain on the bus. With one board alone the fly
  lost 17 arbitrations in 10 minutes (todo/70); arb scales with the number
  of nodes because each of up to 30 flies adds its periodic traffic
  (health at 1 Hz, status, span/miss reports) against the panel's ~4 000
  frames/s flood. The external CAN monitor reads ARB failures as CAN
  errors — that is the residual in the closed todo/60.
- The current 11-bit layout (`doc/Fly_Micro4_addressing.md` §4) sorts
  control frames (0x000–0x3FF, bit 10 = 0) **below** motion frames
  (0x400–0x7FF, bit 10 = 1). Lower ID wins arbitration, so today every
  control type — health, status, command, home, parameter, sync, discovery
  — beats every animation frame. That is the inverse of the required
  order.

## Required order (operator)

1. Panel animation: type-0 motion frames and the sync frames that pace
   them, highest priority.
2. Everything else lower: operational commands, node periodic traffic
   (health / status / miss / span), discovery and assignment, version.

## Constraints

- 11-bit standard identifiers only; the 3-bit window tag stays in bits
  2:0 of the motion ID. Within animation the send-ahead window order must
  not be inverted by the new sort.
- Katapult owns 0x1E8 / 0x1E9 / 0x3F0 / 0x3F1 on the wire. Any re-layout
  must keep those four illegal or reserved; today that is enforced by the
  type 7/15 reservation and must be re-derived under the new decode.
- Every ID pack/unpack changes with the layout (motion_core, show_core,
  fly node, panel). `doc/Fly_Micro4_addressing.md` §4 and
  `doc/motion_streaming_whitepaper.md` §4.5 carry the layout and must be
  updated with the code.
- Host tests exercise the ID layout; adjust them before any flash.

## Suggested fix

Reallocate the halves so the animation range sorts below all control
ranges (e.g. motion 0x000–0x3FF, control 0x400–0x7FF) or an explicit
priority order within one range; keep the Katapult reservation valid;
re-derive the type/board and reserved-ID tables.

## Acceptance

- `doc/Fly_Micro4_addressing.md` §4 documents the new order and matches
  the list above.
- Host tests green; the layout tables in doc and code agree.
- Bench, 2–3 boards with the new image: fly `arb` deltas fall, or the
  panel pacing holds, as the board count rises (the slope measurement of
  todo/70).