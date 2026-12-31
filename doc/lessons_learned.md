# Lessons learned — the DIAG abort drives into the TMC reply

## Incident

DIAG is asynchronous. `tmc_wire::read_reply` polls it after each request bit
and after each reply stop sample. On a trip it drives the pad high and restores
interrupts immediately. When the trip happens while the TMC is still clocking
out its reply (start/data bits low), the RP2040 and the TMC drive the shared
`PDN_UART` line against each other until one of them stops. The line model
already counts collisions; the DIAG tests only asserted the return value, so
nothing failed.

## Why the tests did not find it

- I tested the abort's **return value** (`!read_reply`), not its
  **post-condition** (who drives the line afterwards).
- The simulator's collision detector was opt-in. Only the success test asserted
  `collision_events == 0`; the DIAG test would have passed with any number of
  collisions.
- I reasoned in BSP calls (`gpio_drive`) instead of in continuous time and
  ownership. In the model a direction change was instantaneous and harmless
  unless a test explicitly asked about it.
- I carried the old `bb_tx_read` abort behaviour ("drive high and return") into
  the refactor without re-deriving the physical timeline. The move preserved
  the bug.
- I optimised for the coverage gate. 100 % lines/branches proves the abort
  branch executed; it says nothing about the bus invariant.

## Engineering principles violated

1. **Invariants must hold on every exit path.** The shared line has one owner at
   a time. An error/abort must return ownership by the protocol's handover, not
   by grabbing the line. The return value is not the contract; the post-state
   is.
2. **Tests must assert observable invariants, not implementation returns.**
   "It returned false" is not "the abort was electrically correct".
3. **The oracle must be independent of the implementation.** I wrote the code
   and the simulator with the same assumption — that a direction switch is
   harmless — so the simulator could not falsify the code.
4. **Shared resources are continuous-time objects.** A BSP call is not a local,
   instantaneous action: every direction change has a time extent and an effect
   on the peer.
5. **Refactoring is re-derivation, not transcription.** Moving an error path
   without re-deriving its physics carries its defects forward.
6. **Coverage is not correctness.** Branch coverage measures which paths ran; it
   cannot prove the absence of races, contention, or illegal states.

## How to prevent this

- Make the simulator's collision detector **fatal by default**: any collision
  fails the test, independent of what the test asserts.
- For every error/abort test, assert the line state after the call: no drive
  while the peer is active, `collision_cycles == 0`, and the pad is `INPUT`
  until the peer is done.
- Add a failure-injection matrix: each async event (DIAG, late deadline, no
  start, low stop) at each phase (pre-idle, every request bit, idle, every reply
  byte), each with post-conditions.
- Write and review a **phase → owner → handover** table, including aborts,
  derived from the datasheet/protocol rather than from the current code.
- Encapsulate direction changes in one place that enforces the handover rule
  and asserts on illegal transitions. Do not expose raw `gpio_drive` to the
  engine.
- Keep an independent check (bench measurement or a second model). A
  self-authored simulator alone is not evidence.
- Add one review question to every `return`/abort: "What is the state of each
  shared resource at this instant, and who owns it next?"
- Treat coverage as a floor, never as the goal. Pair it with invariant/property
  tests.

## Correct behaviour (not implemented)

An abort during the reply must not take the line. Stop consuming samples, keep
the pad as `INPUT`, restore interrupts and return. The TMC finishes its
datagram and releases; the board pull-down then holds the line low. The next
request drives high for its 12-bit pre-idle before the first start bit, so the
line is re-acquired by the protocol, not by the error path. A DIAG trip during
our own request is the other case: the TMC is not driving then, so stopping the
request and driving high is protected.
