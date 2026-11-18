# Fly-Micro4 — node identity and CAN addressing

> The installation node is the Mellow Fly-Micro4 V1.0. Selection, termination and
> physical-layer limits are in `controller_analysis.md`: termination is
> jumper-selectable — J3 inserted only on the last board, open on every other
> node. R39/R58 stay fitted; no desoldering is needed. This file owns board
> identity, discovery, the volatile board ID, and CAN-ID allocation. The host
> owns the map from a local axis to a grid position and sends it to the board
> with `PARAM`/`POSMAP`. Motion frames are then addressed by grid position;
> the host does not translate a position into a board and an axis.
>
> Motion payloads, sample timing and the bus budget stay in
> `motion_streaming_whitepaper.md`. Do not copy the ID layout back into that
> paper. The CAN bootloader that occupies four of these identifiers is
> `katapult_whitepaper.md`.

---

## 1. Hardware identity

The RP2040 has no on-chip unique identifier. All RP2040 silicon instances are
identical and have no persistent state. On the Fly-Micro4 the raw material is
the 8-byte unique ID of the external QSPI NOR:

- `pico_get_unique_board_id()` / `flash_get_unique_id()`
- It is a **board identity, not a secret**; flash unique IDs are readable and
  some are only lot/serial-derived.
- The QSPI flash is soldered to the board, so this ID stays with the board
  for its life.
- Confirm the exact flash part supports the unique-ID command (most NOR flash
  do; the SDK handles 8- or 16-byte variants). The hash below takes the first
  8 bytes, which is what the RP2040 read-unique-ID command returns.
- RP2350/RP2354B (the custom carrier) has an OTP-based unique ID, so the
  source bytes differ on that board. The on-wire name is still the 6-byte
  UUID computed the same way.

The value on the wire, in the host map, and in Katapult is not those 8 bytes.
It is the **6-byte UUID** Katapult and Klipper derive:

1. `hash = fasthash64(unique_id[0..7], seed = 0xA16231A7)`, the function in
   Klipper `src/generic/fasthash.c`.
2. The UUID is the little-endian low 6 bytes of `hash`. Byte 0 of the UUID
   is bits 7..0 of the hash. Byte 5 is bits 47..40.
3. `DISC`, `ASSIGN`, and Katapult `SET_NODEID` all send byte 0 first.

The raw 8-byte flash ID is not a payload and is not a CAN identifier. A
48-bit UUID does not fit in an 11-bit identifier, so the UUID is only a name.
The short board ID in §2 is the runtime alias.

## 2. Board ID and motion addressing

The 6-byte UUID is the only identity that survives power. The short board ID
is RAM. A power cycle clears it, and the board is unidentified until the
master assigns it again.

- Board IDs are **0–29**. The master assigns one. The board does not choose
  it and does not store it in flash.
- Local stepper axes are **0–3**, in silkscreen order Drive0–Drive3.
- The position field skips **63**, because `(63 << 4) | 0` is Katapult's
  admin identifier `0x3F0` (`katapult_whitepaper.md`):

  | Position | Field |
  |----------|-------|
  | `0 … 62` | position |
  | `63 … 119` | position + 1 |

  The board ID still selects the node for status, command, home, version,
  parameter and health frames. It does not select a motion field.
- **Motion is addressed by grid position.** Position 0–119 uses the same
  skip-63 encoding, so there are still 120 legal type-0 fields:
  `field = position` for 0–62, `field = position + 1` for 63–119. Field 63
  stays free for Katapult's `0x3F0`, and fields 121–127 are never motion.
- The host stores `(uuid, axis 0–3) → position 0–119`. It sends that map to
  the board with `PARAM`/`POSMAP` (type 6) after `ASSIGN`, after a mapping
  change and before a show. The board keeps it in RAM and accepts type-0
  frames only for those four position fields. It never derives a position
  from its board ID or from `board × 4 + axis`.
- A node that reboots loses its RAM board ID and its map, advertises on the
  next `ASK`, and receives `ASSIGN` and `POSMAP` again.

A known UUID is given the same board ID it already has in the host map,
so its status, command and health identifiers stay put. An unknown UUID
receives the lowest free board ID and starts with all four positions
unassigned until the operator maps them.

## 3. Discovery and assignment

The master repeats this until a request draws no advertisement. It also
sends the request every **5 s** for the life of the run, so a board that
lost its RAM ID can rejoin. One 8-byte advertisement is negligible next to
the motion stream.

At boot the master broadcasts **re-identify** (type 4, field 127, action
`0x7F`) before the first `ASK`. Every board drops its RAM board ID and stops
its axes, so the `ASK` that follows re-discovers boards that were still
powered when the master rebooted. Without it an assigned board stays silent on
`ASK` and the fresh master has an empty node table. The master also schedules
the same broadcast when it receives a status, health or version frame from a
board ID that is not in its node table, so a board that missed the boot
broadcast is recovered on the next cycle. That recovery is sent to the single
board ID (`field = board ID`), not as a broadcast; a board accepts
re-identify when the field is its own board ID or 127.

| Step | Who | CAN ID | Payload |
|------|-----|--------|---------|
| 1. Ask | master | field 0, type `ASK` (11) | 8 × `0x00` |
| 2. Advertise | each board with no board ID | field 0, type `DISC` (8) | 6-byte UUID, then `0x00`, `0x00` |
| 3. Assign | master, once per UUID it received | field = board ID, type `ASSIGN` (10) | that same 8-byte payload |

- Advertisements use one shared identifier. Two different payloads on that
  identifier at the same moment produce an error frame, not two deliveries.
  Each unidentified board sends **once**, `1 ms × (UUID byte 0 mod 10)`
  after the ask, so the sends fall inside the **10 ms** window and most of
  them do not overlap. The master keeps every `DISC` it receives. Boards
  that were lost in a collision answer on a later ask.
- A board accepts `ASSIGN` only when the first 6 bytes equal its own UUID
  and the last two bytes are zero. It then stores the 7-bit field as its
  board ID and stops answering `ASK`.
- A board that already has a board ID stays silent on `ASK`. The exception
  is the re-identify broadcast: the board drops its ID, so it has none and
  answers the next `ASK`.
- `HELLO` and the two-frame `SET_ID` split are not part of this protocol.
  The board ID is in the `ASSIGN` identifier, and the payload is only the
  UUID, so one frame is enough.
- The 5 s `ASK` runs during a pattern. Only unidentified boards reply.

## 4. CAN-ID allocation (11-bit standard only)

Every frame on this bus uses a **standard 11-bit identifier**. 29-bit extended
identifiers are not used for motion, sync, status, commands or discovery.
Time is carried by the sync frame in `motion_streaming_whitepaper.md` §4.5,
not by the identifier.

```
[ 10:4 ]  7-bit field: motor, board 0–29, 127 = all boards, or 0 = broadcast
[  3:0 ]  4-bit type
```

Four identifiers are reserved for Katapult and are never a legal show frame.
`katapult_whitepaper.md` owns how they are used:

| Identifier | Why it is free under the rules below |
|------------|----------------------------------------|
| `0x1E8` | field 30, type 8. `DISC` allows field 0 only |
| `0x1E9` | field 30, type 9. Type 9 is rejected |
| `0x3F0` | field 63, type 0. Field 63 is not a motor |
| `0x3F1` | field 63, type 1. Type 1 is rejected |

| Type | Meaning |
|------|---------|
| 0 | motion: cubic segment `p0, v0, a0, j` (whitepaper §4.2) |
| 1 | reserved (was four position samples; do not send) |
| 2 | sync / window header |
| 3 | status |
| 4 | command |
| 5 | home |
| 6 | parameter; sub-command 1 is `POSMAP` (motor 0–3 → grid position), sub-command 2 is `DRUM` (per-axis circumference) |
| 7 | fault / E-stop |
| 8 | `DISC` — unidentified board, payload is the 6-byte UUID plus two zero bytes |
| 9 | `MISS` — node → master missing-frame report; 8-byte `show_miss` record, field is the answering board ID |
| 10 | `ASSIGN` — payload is the UUID plus two zero bytes, field is the board ID |
| 11 | `ASK` — master asks unidentified boards to advertise |
| 12 | `VERSION_REQ` — field is a board ID or 127 for every board |
| 13 | `VERSION_RSP` — field is the answering board ID |
| 14 | `HEALTH` — periodic temperature/health record; field is the answering board ID |

The 7-bit field is a motor field, a board ID, 127, or zero. The type says which:

| Types | Field |
|-------|--------|
| 0 (motion) | position field from §2: `0–62` and `64–120`, i.e. grid position 0–119 with 63 skipped. Field 63 and fields `121–127` are rejected |
| 1 | reserved; reject |
| 9 (`MISS`) | the answering board ID, 0–29 |
| 2 (sync), 8 (`DISC`), 11 (`ASK`) | 0 |
| 3–7 (status, command, home, parameter, fault) | board ID 0–29, or 127 for every board |
| 10 (`ASSIGN`) | the board ID being given, 0–29 |
| 12 (`VERSION_REQ`) | board ID 0–29, or 127 for every board |
| 13 (`VERSION_RSP`) | the answering board ID, 0–29 |
| 14 (`HEALTH`) | the answering board ID, 0–29; field 127 is invalid |

- Type 4 `COMMAND` carries `action, axis_mask, distance_mm, speed_mm_s,
  seq` (whitepaper §4.5). Action `0x7F` is re-identify: field 127 reaches
  every board, a single board ID reaches one. Action 3 on field 127 with
  mask `0x0F` is the operational stop. Type 5 `HOME` carries only the axis
  mask.
- Type 0 carries a motor field, never a board ID by itself. Motor 0 is
  board 0 axis 0; it is a legal motion field. The same numeric value can
  be motor 5 or board 5 because the type is different.
- Field 127 on types 3–7 addresses every board. Field 0 on those types is
  board 0, not a broadcast. `ASK` and `DISC` are the broadcasts, and both
  use field 0.
- Board *b* accepts motion for the four motor fields §2 assigns it, frames
  addressed to board *b*, frames with field 127 on types 3–7, and field 0
  on types 2, 8 and 11. Every other motion frame is discarded before the
  payload is parsed. The receive-path timing is in
  `motion_streaming_whitepaper.md` §5.5.
- Identifiers `0x1E8`, `0x1E9`, `0x3F0`, and `0x3F1` are dropped even if a
  later type code would have produced them.
- Types 12 and 13 are the version query and response; type 14 is the periodic
  health record; type 9 is the node → master missing-frame report. Type 15
  remains reserved.
- Type 9 (`MISS`) is node → master only. The board sends one 8-byte record
  after every 10 windows (4 motors × 10 received bits, plus base, counter and
  flags); nodes ignore received type-9 frames.
- Type 14 (`HEALTH`) is node → master only. The board sends it at 1 Hz with a
  `33 ms × board_id` phase offset after it has a board ID; it ignores received
  type-14 frames. The payload is in `motion_streaming_whitepaper.md` §4.5.
- Type 6 `DRUM` carries the drum circumference (0.1 mm) for the board's four
  axes in two frames; byte 1 is the base axis (0 or 3). 0 means the firmware
  default. The master sends it after `POSMAP`.
- The motion payload layout is in `motion_streaming_whitepaper.md` §4.2. Sync, status, command and parameter payloads are in §4.5 of that paper.
