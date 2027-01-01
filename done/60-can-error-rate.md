# 60 — Stable ~1.3 % CAN bus errors: what process can produce that rate

Status: resolved (2027-01-01) — operator decision on bench evidence;
Run A / Run B not executed. The analysis below is kept for the record.
The sample-point sweep is finished and is not the cause.
Group: bus (panel TWAI ↔ Fly can2040, 1 Mbit/s)

## Observed

Measured on the one-node bench, all-120 motion feed, frames delivered,
`txfail=0`, Fly `err=0` `drop=0`, panel `rec=0`. `bus_error_count` rises
and the transmit-error counter visits 5–6 and returns to 0. No bus-off.

| Run | Frames | Errors | Rate | One error per |
|-----|--------|--------|------|----------------|
| sine_30s, two runs (v0.1.119) | 121 009 | 1 865 – 1 926 | 1.54 – 1.59 % | 63 – 65 frames |
| sine_10s timing sweep (v0.1.120) | 40 426 | — | 1.24 – 1.41 % | 71 – 81 frames |
| same sweep, hub USB-C on | 40 426 | — | 1.25 – 1.50 % | 67 – 80 frames |

The sweep covered 8 and 20 time quanta, sample points 50–87.5 %, single
and triple sampling, SJW 1 and 4. The rate does not move with those
knobs. One point (20 TQ, 60 %) reached 1.50 %; the rest of that sweep
sits in 1.25–1.42 %.

### Non-reproduction: 2027-01-01 outputs-on soak (v0.1.132)

The 600.5 s CAN-on/outputs-on show soak (doc/bench/tmc2209/
2027-01-01-uart-outputs-on/) produced **zero new panel bus errors**
while delivering ~2.4 M frames at ~4 000 frames/s with all four drivers
energised and stepping: `bus=` frozen at 32161828 on every one of the
301 can status lines, `twai_ecc n=2275362` frozen, `tec=0 rec=0`
throughout, panel `txfail=0`. The 32 M error count and the 2.3 M ECC
samples are cumulative history from earlier sessions; only the delta
counts, and the delta was nil. The 1.25–1.4 % band therefore did not
reproduce in this session, in the exact configuration (drivers on, show
playing) the earlier runs measured. Whatever sets the rate is
session-dependent, as the two-session shift already suggested, or it was
cured by a change between v0.1.120 and v0.1.132. Fly `arb` climbed
22 → 39 during the run: 17 arbitration losses with one board alone on
the bus (see the CAN-chattiness todo), but arb-lost retries do not
increment `bus_error_count` — the panel still retransmits and finishes.
The Run A / Run B experiment sequence above remains the way to close
this; a repeat of the sine runs with the current image is the first
check of whether the band still exists at all.

### Non-reproduction, 2027-01-01, longer continuous run; endpoints clean, monitor sees 33

The operator ran continuous animation for perhaps 12–15 minutes. The
external CAN monitor counted **33 errors from 68 700 messages** — 0.048 %,
one error per ~2 080 messages — about 26× below the 1.25–1.5 % band. The
endpoints themselves report nothing for the same run: the panel shows
`bus=0`, `twai_ecc n=0`, `tec=0 rec=0`, `txfail=0`, and those counters
accumulate from boot (uptime ~29 min), so zero-since-boot is itself the
baseline; no separate baseline is needed. The fly shows `err=0 drop=0` on
`rx=5 370 380`. The monitor's 68 700 messages is far less than what the bus
actually carried (the panel alone is at `tx=5 249 590`), so the monitor
observes only a small fraction of the traffic, and its 33 are either its own
decode errors (listen-only or mismatched bit timing) or a few wire error
frames that neither endpoint's logged counters would catch — the fly's
`err=` counts RX-FIFO stalls only, not can2040 transmit retries. What is
established: the panel's ~1.3 % transmit-error band did not reappear in this
session, the third session in a row without it and the second observed with
an external counter. Run A / Run B remain the way to close; the todo stays
open.

The v0.1.119 "TX bit error, segment 0" line is a zero error-code
register. The driver's interrupt reads `TWAI_ERR_CODE_CAP` (device
offset 0x30) to rearm the bus-error interrupt and discards the segment.
The logger reads it later, from the alert task. A zero register decodes
as bit error, transmitter, segment 0, and segment 0 is not a CAN field.
Five samples still held a code; all five were the ACK slot. The rate
above is from the interrupt counter, which is real. The segment label
is not.

## What 1.25 % actually counts

1.25 % is one failed frame in 80. 1.40 % is one in 71. The 30 s runs are
one in about 64. An 8-byte standard frame is 108 bits before stuff bits
(SOF through EOF) and roughly 115–125 bit times on the wire once stuff
bits and the 3-bit gap are counted.

80 × 108 = 8 640. So "one frame in 80" and "one bit in about 8 000" are
the same count **only when each failed frame contains about one bad
bit**, spread through the frame. They are different mechanisms:

- A frame event (ACK withheld, parser abort, one dropped attempt) hits
  one frame and leaves the other ~100 bits alone. The matching bit rate
  is then a fiction.
- A bit event (one disturbed bit time) kills the frame that contains it.
  With independent bits and one count per failed frame,
  `p_bit ≈ p_frame / 108`. At 1.30 % that is 1.2×10⁻⁴, one bit in 8 300.
  At the show's ~4 000 frames/s that is about 50–65 disturbed bit times
  per second.

The width of the 1.25–1.4 % band is what counting noise looks like. For
40 426 frames at p = 1.32 %, the standard deviation of the measured rate
is 0.057 percentage points. A dozen such runs spread over roughly
±0.15 points. The sweep's 1.24–1.41 % band is that spread. It is not
evidence of a counter that fires on every 80th frame. A rigid cadence
would repeat to a frame or two.

The 30 s runs at 1.54–1.59 % are about six standard deviations above the
sweep's 1.32 %. Those two sessions do not share one fixed probability.
The rate is stationary inside a session — that is the repeatability —
and it moves by a few tenths of a percent between sessions. A divider
built into the protocol (every 80th frame, every 80th bit) cannot sit
at 1.32 % for a whole sweep and at 1.56 % for the 30 s runs. A
probability that depends on the session's workload can.

It is also not an integer number of identifiers. A window is 121 frames
(120 motion + one sync). One identifier failing every time is 0.83 %.
Two is 1.65 %. The measured band sits between those.

## The retry eliminates payload-locked causes

CAN resends the same bits. The transmit-error counter gains 8 on a
failed attempt and loses 1 on a success. Thirty-two failed attempts in
a row put the controller bus-off. These runs never go bus-off, and the
counter falls back to 0, so a failing attempt is followed by successful
attempts of that same frame.

Any process that decides from the frame contents alone — a CRC residue,
a stuff pattern, a particular position word — fails the retry as well
and bus-offs that frame in a few milliseconds. Producing this rate
requires the failing condition to clear before the retry. The condition
is a property of the attempt or of the moment, and the error flag (or
the idle gap the error flag inserts) clears it.

Expected counter motion for isolated failures at this rate is a spike
to 8 and a return to 0 within about eight good frames (~2 ms at show
rate). A status line that sometimes reads 5 or 6 and otherwise reads 0
is that spike, sampled mid-decay. It does not mean the faults are rare
in time; at ~60 faults/s the spike is simply short.

## Judgement against the rate

| Candidate | Verdict | What the rate requires of it |
|-----------|---------|------------------------------|
| Panel sample point, 8 vs 20 quanta, triple sampling, SJW | Ruled out | Already moved across the whole legal range. A timing cause would have moved the rate. 75 % and the Fly's 81.25 % (can2040 clock phase 26 of 32) are both valid and do not have to match. |
| Clock offset between the two bit clocks | Ruled out | An offset large enough to spoil one frame in 80 would change sharply between a 50 % and an 87.5 % sample point. Both ends can divide to 1 Mbit/s exactly (80 MHz APB; 125 or 133 MHz PIO clock). |
| Payload CRC / stuff / position-word bug | Ruled out | Same bits are retried. A content test that fails once fails until bus-off. Survives only if the test also depends on state that the error recovery clears, which is a different cause (parser state), listed below. |
| Every 80th frame, or every 8000th bit, by a counter | Ruled out as the installed mechanism | Nothing in the frame format, the 10-bit PIO push, the 32-clocks-per-bit sample, or the 121-frame window is an 80. A hard divider also cannot be 1.32 % in one session and 1.56 % in another. The band width matches a coin flip, not a cadence. |
| can2040 withholds or mis-times the ACK on a stationary fraction of attempts | Fits | can2040 never drives an error flag. It ACKs or it does not. A miss is one panel transmit error in the ACK slot, the retry is spaced out by the error flag, and the same bits then pass. Fly `err=` stays 0 (that counter is the RX-FIFO stall only). The fraction is whatever share of attempts miss the arming window. Under a constant show load that share is a constant in this band, and a different session can sit a few tenths away. The named "duplicate ack" fix (can2040 v1.4.1) is already in the master this tree builds; a remaining miss or a shifted ACK is the open bug. |
| can2040 parser state (10-bit RX chunk, leftover unstuffer, discard/slow-start) | Fits, same family | The RX machine pushes every 10 bits. A fault that depends on chunk phase plus leftover state fires on a fixed fraction of a uniform frame stream and is cleared when the error path resets the state machines. A single residue of a 10-bit machine is a few percent or more; hitting ~1.3 % means a rarer combination, not "the chunk size" by itself. |
| Panel TWAI aborts a stationary fraction of its own transmits | Fits | The timing registers are already exhausted, so the trigger would be internal. The counter really does move (the spike to 8 is the controller aborting the frame). A listen-only third node separates this from the two Fly causes above. |
| ACK race only because the next frame follows on the 3-bit gap | Fits | The show is one stationary schedule, so the miss rate is stationary. Inserting a gap is the test: the per-frame rate falls if the race needs the tight gap, and stays put if each frame is an independent draw. |
| One disturbed bit time in ~8 000, full-bit long | Fits the arithmetic | This is the bit-event reading of the same percentage. Fifty to sixty-five pulses per second during the show. A pulse that lasts most of the 1 µs bit is seen at every sample point from 50 % to 87.5 %, which is why the sweep is flat. A short edge spike would have peaked at one sample point. Hub USB power changing nothing means the pulse is not the 5 V rail sagging; a digital aggressor (step edge, a coupled clock) still can. |
| Stepper edges or TMC2209 chopper current coupled into CAN | Fits, as electric noise | A steady show is a steady edge and chopper rate, so the hit rate stays in the band for the whole session and can shift a few tenths when the motion changes. The pulse has to last most of the bit: triple sampling did not help, and the sample point did not matter. |
| Electric noise, continuous floor or ~60 full-bit hits/s | Fits, with a size requirement | A stationary noise floor is exactly a coin flip at a fixed BER, which is this band. Short spikes and the hub 5 V rail are already ruled out (triple sampling, USB-C on/off). What remains is a differential disturbance of several hundred millivolts lasting ≥ 200 ns. See below. |
| Reflections / bad termination as a function of the bit pattern | Ruled out | The retry sends the same edges. A reflection that spoils a pattern spoils the retry and walks that frame to bus-off. |

## Electric noise

A constant disturbance during a constant show is as stationary as a
software coin flip. The band width is what that looks like in a count of
40 000 frames. The session-to-session shift (1.32 % vs 1.56 %) is what a
small change in motor current or cable dress does, and what a protocol
divider does not.

Two shapes produce the rate. A third, the one people usually mean by
"noise on a scope," does not.

- **Short spikes** (nanoseconds, coupled edges narrower than the sample
  aperture). Triple sampling on the TWAI controller takes three samples
  about half a time quantum apart — 25–60 ns at these settings — and
  majority-votes them. The sweep's triple-sample points did not lower
  the rate. A spike narrower than that aperture is ruled out. So is a
  spike that sits on one edge: moving the sample point from 50 % to
  87.5 % would have walked the rate through a peak.
- **A continuous differential noise floor** that flips a bit with
  probability ~1.2×10⁻⁴ (one bit in ~8 300). That is one frame in 80.
  For Gaussian noise, a bit-error rate of 10⁻⁴ means the noise standard
  deviation is about a quarter of the voltage margin. CAN recessive sits
  near 0 V differential and the receiver threshold is near 0.9 V, so the
  margin on a recessive bit is under a volt. The required noise is a few
  hundred millivolts on CANH−CANL, present on every bit. That is a
  visibly dirty eye, not a millivolt of hash. Low-frequency noise
  (chopper, ground wander) is the same voltage at all three triple
  samples, so the majority vote does nothing. That matches the sweep.
- **About 60 pulses per second, each at least ~200 ns and large enough
  to cross the receiver threshold.** Same count, different picture: most
  bits are clean, and the bad ones are whole-bit events. External to the
  frame, so the retry finds the bus quiet and the same bits pass.

The hub USB-C result removes one source, the 5 V feed. It leaves the
path this hardware actually has. The Fly connector is CANH/CANL only;
the nodes share the 24 V star ground and the panel is USB-referenced.
Motor current in that star moves the voltage the panel's TJA1051 uses
as its reference relative to the Fly's MCP2542. A few hundred millivolts
of that shift, at the chopper rate or at step edges, lands on the
recessive bit first. While the show runs, that rate is constant. The
panel sends almost every frame, so the faults count on the transmit
counter; `rec=0` does not clear this.

Pattern-locked reflections are the noise story that fails the retry
test. External noise does not.

What decides it, ahead of any firmware change:

- Motors disabled, same CAN flood. The rate collapsing identifies the
  drives. The rate staying put leaves the protocol and the panel.
- Motors enabled and holding still (chopper on, no steps) against motors
  moving. Holding still that still fails is the chopper and the ground
  shift. Only the moving case failing is the step edges.
- A differential probe on CANH−CANL at each end during the show. The
  floor shape is a noise band of a few hundred millivolts. The pulse
  shape is ~60 excursions per second through the 0.9 V threshold, each
  lasting a large fraction of the 1 µs bit. A clean eye retires electric
  noise and leaves the ACK and parser recipes.

## Processes that manufacture a stable 1.25–1.4 %

Each recipe below is something that can be built, in firmware or with a
pulse, and that will hold the band for a whole run. Matching the bench
means matching the retry as well: the same frame must pass on the next
attempt.

### 1. Withhold the ACK on a coin flip

In the Fly, once a frame's CRC has matched, skip the ACK inject when a
draw is below 1/80 (a fixed `n % 80` is the wrong generator; use a
draw, so the run-to-run spread matches the sweep). The panel counts one
bus error per skip, retries the same frame, the next draw usually
allows the ACK, the frame completes. One session at p = 1/80 and
another at p = 1/64 reproduces the two measured clusters.

What has to be true on the bench if this is the real process: the
error-code register, read inside the interrupt, says ACK slot,
transmitter, on essentially every sample. Fly `parse_error` stays 0,
because the frame was accepted and only the ACK bit was omitted.

### 2. Stall the ACK arming window on that same fraction

can2040 has to arm the ACK injector during the CRC, about 16 µs at
1 Mbit/s. The source already has a path for a missed ACK inject when
that arming does not land. To force the rate, hold core 1 off the PIO
interrupt for longer than that window on one attempt in 80 — a busy
stretch, a higher-priority interrupt, or a flash operation — and let
the error flag's idle gap make the retry's latency short. A real
workload does this without a coin flip: the 98.7th percentile of the
IRQ latency sits past the arming budget, and the show is stationary so
the percentile is stationary. A heavier session (the 30 s run versus
the sweep) moves the percentile and the rate by a few tenths.

What has to be true: same signature as recipe 1 (ACK slot, no
`parse_error`), plus an IRQ-latency histogram whose tail crosses the
arming budget at the measured percentage. A gap of a few hundred
microseconds between frames drops the rate, because the tail no longer
exceeds the budget.

### 3. Disturb one bit time in ~8 000

Drive a dominant pulse one bit time long (1 µs) onto the bus about
60 times a second while frames are in flight, from a timer or a third
transceiver, not synchronized to the frame. Each pulse lands in a
frame with a probability set by the frame's share of the bit times and
kills that one attempt. The retry is later, the pulse is gone, the
same bits pass. Unsynchronized pulses give the Bernoulli spread. A
pulse locked to a 60 Hz clock gives a comb in the error timestamps and
a slightly tighter rate.

What has to be true: the interrupt's error segment is spread across the
frame in proportion to field length (the data field is 64 of the 108
bits, so about 60 % of the captures land there). A capture that is
almost all ACK slot retires this recipe. The sample point does not
matter as long as the pulse covers the sample.

### 4. Reset a sticky parser fault by the error itself

Leave can2040's unstuffer or PIO phase wrong after a fraction of
frames, so the next frame is rejected, `parse_error` increments, no
ACK is sent. The panel's error flag puts can2040 into its discard /
slow-start reset, the PIO is reloaded, and the retry passes. The
fraction is whatever share of frames leave the bad phase. To build it
on purpose, corrupt the unstuffer state after a 1-in-80 draw and let
the existing error path clear it.

What has to be true: `parse_error` rises in step with the panel's bus
errors. Recipe 1 and recipe 2 leave `parse_error` still. This is the
measurement that splits "ACK not armed" from "frame rejected."

### What a content check would have to add

Rejecting frames whose payload matches a pattern gives a stable rate
for a given sine, because the sine keeps producing the same mix of bit
runs. It bus-offs unless the check is turned off by the error flag
before the retry. The process then needs a second input besides the
payload: it must notice the error frame, or the idle gap, and disarm
itself. That second input is the whole of recipes 1–4. The payload test
does no extra work.

## Experiments

The counters already on the bench cannot split what is left. Panel
`bus_error_count` rises for every survivor. Fly `err=` counts only the
RX-FIFO stall, which stays 0 for all of them. The logged error segment
is the consumed register. No new image, no split.

One bench image, then one run. A second run only for the one outcome
that needs it. Nothing is rewired and no scope is required for this
sequence. Playback turns drivers back on, so pressing play after
DISENGAGE is not a motors-off run. The image has to refuse the enable.

The image adds three bench-only pieces:

- Panel: error-segment histogram, read in the interrupt before the
  driver consumes `TWAI_ERR_CODE_CAP`. Printed with the existing CAN
  status line.
- Fly: `parse_error` from `can2040_get_statistics` on the periodic
  `can rx=…` line. That counter is the frame rejections. `err=` is not.
- A `dry` latch. While set, `set_axis_enabled(true)` does not energise
  a driver and no step starts. CAN traffic, the show scheduler and the
  can2040 interrupt path stay as they are on a normal show.

### Run A — dry sine

DISENGAGE is not sufficient by itself. Set `dry`, play the same sine
that produced the 1.3 % band, leave the motors dark. One run records
the rate, the segment histogram and `parse_error`.

| Rate | Segment | `parse_error` | Still possible | Ruled out |
|------|---------|---------------|----------------|-----------|
| ~0 | — | ~0 | — | Every software cause and every noise source that is present with the motors dark. What remains is electric noise from the drivers (chopper, step edges, ground current in the 24 V star). |
| ~1.3 % | ACK slot | ~0 | can2040 parsed the frame and the ACK did not appear. Run B splits a late arm from an inject that fails with time to spare. | Noise across the frame, a Fly CRC/stuff reject, a panel-only readback fault. |
| ~1.3 % | ACK slot | rises with the panel errors | can2040 rejected the frame and withheld the ACK. | A pure ACK-timing miss, uniform bit noise, a panel-only fault. |
| ~1.3 % | spread as the field lengths (data ~60 %) | rises with the panel errors | Differential noise both transceivers see, and it is not the motor current. | ACK-inject and parser-only faults, and drive current as the source. |
| ~1.3 % | spread, or one panel-side segment | ~0 | The Fly accepted and ACKed the bits. The panel's own readback failed: its transceiver, its ground, or TWAI. | can2040 ACK and parser faults, and noise that is actually on the wire. |

A dry run that is clean stops the sequence. The optional follow-up,
only in that row, is the same sine with drivers enabled and holding
still (chopper on, no steps). A failure there is the chopper and the
ground shift. A failure only while moving is the step edges.

### Run B — only after ACK slot and `parse_error` ~ 0

Same dry sine, with a few hundred microseconds inserted between
transmitted frames. The per-frame rate falling means the ACK arm
misses its window only when the next frame is immediate. The rate
staying at ~1.3 % means the inject fails with the window open.

A gap does not separate noise from a per-frame fault. A short
disturbance hits a frame with probability set by the frame's length,
not by the idle gap, so the percentage survives the gap. Run A already
separated that case by the segment spread.

## Acceptance

The analysis closes when Run A, and Run B if its row was reached,
leaves one cell. The closed note names that process and the rate the
dry run reproduced. No bit-timing change is part of the fix; that
sweep is done.

## Resolution (operator decision, 2027-01-01)

Closed on bench evidence, not on Run A / Run B, which were not
executed. The 1.25–1.5 % band did not reproduce in three consecutive
sessions, the last a 12–15 min continuous animation run with both
endpoints clean (panel `bus=0`, `twai_ecc n=0` since boot, `tec=0
rec=0`; fly `err=0 drop=0` on 5.37 M RX). The external monitor's
residual 33 errors from 68 700 messages are attributed to arbitration
losses — the monitor detects ARB failures as CAN errors — and arb is
the counter that scales with node count (up to 30 boards, todo/70).
The band is treated as cured or session-bound and is no longer
tracked here; what remains on the bus is priority and arb scaling,
owned by todo/86 (CAN-ID priority, animation first) and todo/70
(chattiness and the per-board arb slope).
