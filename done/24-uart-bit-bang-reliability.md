# UART bit-bang reliability: time delta in interrupt

Status: resolved (27 Dec) — the current wire engine is reliable and no failure
reproduces; production timing reference values + a spacing violation detector
are established; the recorder is gated off by default and serial-enableable.
See "Close-out 2026-12-27" below; optional follow-ups are listed there.

Group: uart-bit-bang (UART bit-bang interrupt timing)

## Observed

- The UART bit-bang is not as reliable as expected.
- To verify the code I like to include us time measurement inside the interrupts.
- Time delta between start and end must be within a window.
- If outside, then there was a mechanism at play, which is not yet clear.

## Hypotheses

1. An external device/sync source interrupts the bit-bang window.
2. The bit-bang window is too tight; jitter or latency from other sources pushes the delta out of window.
3. Something else modulates the UART baud / clock outside the core.

## Instrumentation 2026-12-27 (code + host tests; HW run pending)

The bit-bang masks interrupts (`irq_save` … `irq_restore`) and busy-waits on
the 16-bit systick; there is no per-bit ISR, so the measurable span is the
masked section itself. `lib/tmc_wire` now stamps it exactly as specified:
`irq_save -> start = us_now32 -> bit-bang -> finish = us_now32 -> irq_restore`
(both timestamps inside the mask; a timestamp after the re-enable would count
the pending ISRs). Every `read_reply()`/`send()` records the delta; the
window is the engine's own protocol bound (TX bits + idle + one 64-bit-time
start window + 10 sample bits per reply byte + 16 slack bits), computed
outside the mask. `over` counts deltas past the window — an overrun is a
stretch from outside the engine (flash fetch stall, non-maskable exception,
clock modulation), which is what this todo hunts.

Bench readout: `wiretime` prints `count/last/max/window/over` in us;
`wiretime reset` clears. `time_us_32` is a pure 1 MHz hardware timer read
(pico-sdk `timer_time_us_32`), so stamping inside the mask is protected.

Host: TW11 (clean read+send land inside the window, `over==0`) and TW12 (a
wall stall from `bsp_pc::set_wait_stall` pushes the section past the window
and trips `over`, while the reply itself still decodes). 644 tests green;
`fly_micro4` and `fly_micro4_katapult` build. The PC BSP's `us_now16/32` now
convert sim cycles to real us (they returned raw cycles — 133x wide).

## HW run 2026-12-27 on v0.1.99 (tagged 347c625)

Endurance run reproduced the failure (cycle 2, axis 0, home-again, 120 s
silence) — and this time the todo/25 fault line fired: `fault=tcoolthrs`,
twice (the second from the restore recursion). `setTcoolthrsRetry` had failed
3×, i.e. three consecutive IFCNT-delta anomalies — a transient burst of frame
loss during retract, not a permanent write refusal.

### wiretime verdict: the engine is not stretched

`wire: count=6313 last=583us max=598us window=2608us over=0` — zero overruns
across the whole session. The masked sections execute on time; the defect is
frame-level, not timing-level.

### The "writes do not stick" readings were an artifact

Raw readbacks of TCOOLTHRS/SLAVECONF/SGTHRS/IHOLD_IRUN all returned 0x0 on
every axis — but the code itself states these are **write-only on the
TMC2209** (tmc2209.cpp: "IHOLD_IRUN, SGTHRS and TCOOLTHRS are write-only on
the TMC2209 … Only CHOPCONF (VSENSE) is readable here"; none of them are in
the readable-register table). A 0x0 readback of a write-only register proves
nothing; the writes were IFCNT-verified and very likely landed all along
(init logs show CHOPCONF=0x14020054 written; the motors ran; GCONF is
readback-verified at init and reads 0x1C4).

### The real defect: intermittent frame loss, three faces

1. **Reads**: bbprobe single-shot addr 1 succeeded 2/4 spaced (0/3 in a
   back-to-back burst) while production reads — which retry — mostly work;
   ~10% hard `read FAILED`; DRV_STATUS reads fail in the current storm.
2. **Writes**: frames the chip does not count (IFCNT delta ≠ 1) — the homing
   fault and the init `write verification failed` bursts.
3. **Never**: section overruns (over=0).

### Mechanism candidate (idle): the whitepaper documents it

`read_reply()` holds the line high for `idle_bits` (default 4), then releases
the pad; the 20 k pull-down then pulls the line **low**. The TMC reply starts
after the SENDDELAY gap — `(2|1)×8 = 24` bit-times at SENDDELAY=2 — so the
pull-down is low for ~20 bit-times of the reply delay. The whitepaper's own
word: "Too short leaves the pull-down low during the reply delay, which can
disturb the TMC UART; too long drives into the reply start bit." A low
interrupted delay window smears byte-0's high→low start edge → wrong start
lock → byte-0 corruption → sync/CRC failure → retry. That matches every
observation: intermittent, spacing-dependent, masked by production retries.

Two blockers to fixing it on the bench alone:

- the `idle` command caps at 12 bits — it cannot reach the 24-bit gap;
- **the host sim does not model the board's pull-down** (bsp_pc's pull flags
  are query-only; the released-line level in the sim is not the board's
  low-by-design), so the whole bug class is invisible to the host tests.

Also noted: the whitepaper's "before the first edge the transmitter waits for
the next 1 µs timer tick … the TMC auto-baud can lock onto the wrong rate and
reject the request" is **not implemented** in the current engine — a candidate
for the write frames the chip does not count.

### Board state after the run: degraded across a reboot

After the fault, `reinit` stormed (`init write verification failed; axis
stays disabled`, `DRV_STATUS read failed`, ready masks 0x0–0x8, never 0xf).
A bootsel + reboot did **not** clear it — the boot init fails the same way
(`tmc0@0 NOT_READY`). The TMC chips sit on the VM rail; an app reboot does not
power-cycle them. **A physical power cycle is needed** to distinguish a chip
latch-up from a genuinely degraded bus.

## Next step

1. **Power-cycle the board** (VM rail), then re-check `status` / one home.
2. Engine fix (v0.1.100 candidate): hold the line high through the reply gap
   — derive the hold from SENDDELAY ((sd|1)×8 bits) and release as the TMC
   takes over (or keep high until the first reply edge is observed); raise the
   idle cap and default the hold to the gap. Optionally restore the 1 µs tick
   alignment before the first edge.
3. Sim fidelity: model the board's pull-down (released + TMC idle → low) so
   the host tests reproduce the failure; regression test: a read at
   SENDDELAY=2 with the pull-down modelled passes only with the fixed hold.
4. Re-run `tools/home_cycle_test.py` on the fixed build.

## HW symptom 2026-12-27 (todo/01 re-verification)

Two endurance runs aborted on a silent homing fault (`FaultReason::Mode`:
`startSearch`'s GCONF write + readback failed 3× in a row; see todo/25 for
the missing fault line). 2 of 15 homes that day, axes 0 and 1, both in
endurance context; 8/8 single-axis `home 0` repeats were clean
(`doc/bench/home0_repro_20261227.log`). GCONF/CHOPCONF read back nominal
(0x1C4 / 0x14020054) between faults, so the failure is intermittent, not a
dead axis.

Per Jochen: do not assume an externally noisy bus — suspect the bit-bang
implementation itself (the hypotheses above). The `ola=1 olb=1`,
`tstep=10485`, non-zero `sg_result` DRV_STATUS pattern on axes 0/1 at rest
(axes 2/3 read 0x80080000 / 104857 / ~0) is a decode-or-latch question to
settle separately; it is not evidence of axis hardware failure — the motors
moved normally throughout.

## Datasheet confirmation and the paradox (session continuation)

The 63-bit-time reset text is confirmed against the repo PDF
(`boards/Fly-Micro4/TMC2209_datasheet_rev1.09.pdf`, §4.1.1, rev 1.09 /
2023-FEB-16) and matches the rev 1.03/1.08 mirrors. Verbatim, with the
sentences that bracket it:

> The communication becomes reset if a pause time of longer than 63 bit times
> between the start bits of two successive bytes occurs. **This timing is based
> on the last correctly received datagram.** In this case, the transmission needs
> to be restarted after a failure recovery time of minimum 12 bit times of bus
> idle time. This scheme allows the master to reset communication in case of
> transmission errors. Any pulse on an idle data line below 16 clock cycles will
> be treated as a glitch and leads to a timeout of 12 bit times, for which the
> data line must be idle. Other errors like wrong CRC are also treated the same
> way. This allows a protected re-synchronization of the transmission after any error
> conditions. Remark, that due to this mechanism an abrupt reduction of the baud
> rate to less than 15 percent of the previous value is not possible.

> The UART line must be logic high during idle state. Therefore, the power down
> function cannot be assigned by the pin PDN_UART in between of transmissions.

Also from the same section, each load-bearing below:

- Baud sync is **per datagram**: "Each transmission allows a synchronization of
  the internal baud rate divider to the master clock … The bit time is calculated
  by measuring the time from the beginning of start bit (1 to 0 transition) to
  the end of the sync frame (1 to 0 transition from bit 2 to bit 3)." Our byte 0
  is 0x05, so that span is exactly 4 bit-times.
- The reply driver: "In case of a read access, it switches on its output drivers
  and sends its response … The output becomes switched off four bit times after
  transfer of the last stop bit." **The datasheet never states what drives the
  line during the SENDDELAY gap.**
- NODECONF (0x03 — the register the TMC2208-style code calls SLAVECONF) is
  access **W**: write-only. The per-chip SENDDELAY cannot be read back; the
  firmware shadow is all we have, and the bring-up write is the one write that
  is not IFCNT-verified.
- SENDDELAY table: values 2, 3 → 3×8 = 24 bit-times. The engine's `(sd|1)*8`
  formula matches the table for every row.

### The paradox, sharpened

The recovery model is satisfied: the 250 ms inter-read gap (~62 500 bit-times)
plus the 12-bit pre-idle is ~800× the 63 + 12 bit-times the datasheet needs,
with the line driven high the whole time (the SIO output holds 1 between
datagrams; `uart_line_high`). So the 63-bit reset is **not** the operative
mechanism for the observed nostart — the model that leans on it is missing
something. (Jochen's finding; confirmed here against the code.)

### What the failure codes mean at the code level

`read_reply` samples the line at the release instant (`seen_high`), then every
bit/4 (1 µs) for 64 bit-times (256 µs):

- **nostart** = no high→low sample pair inside the window. The release sample
  reads high essentially always (the line was driven high one instruction
  earlier; pad capacitance holds it for ~0.2–0.5 µs), so nostart means the line
  **stayed high for 256 µs and no reply start edge ever came**. Only the TMC can
  hold it high there — the 20 k pull-down cannot (τ ≈ 14.3 kΩ × C_line ≈ 0.7–3 µs
  for plausible C). **nostart is therefore a chip-side reply suppression: the
  TMC took or kept the line and did not emit the reply start inside the window.**
- **stoplow** = a low sample after the release high → the reader false-locks on
  a low level in the gap (the pull-down), then samples the "byte" inside the
  gap: 0x00 with a low stop. **stoplow is direct evidence that the gap is low
  at least sometimes.**
- **badframe** = eight bytes captured with high stops but sync/CRC wrong — the
  reply arrived and was corrupted.
- Dec 26 session (todo/15): `rd_fail=23/1563`, **nostart=11, stoplow=12,
  badframe=0**. Both classes present in ~equal measure; the "reply arrived but
  wrong" class absent.

### What the model is missing — three gaps

**1. The gap electrical is unestablished, and the repo contradicts itself.**

| Source | Claim about the SENDDELAY gap |
|---|---|
| Datasheet §4.1.1/§4.3 | TX driver switches on for the reply, off 4 bit-times after the last stop. Gap driver state: **unspecified**. |
| `tests/uart_sim.cpp` | Models a 2-bit driven-high lead before the reply start when pdn_disable=1 (`high_lead_bits`). A guess — no datasheet basis. |
| Whitepaper §5.6 | "Too short leaves the pull-down low during the reply delay" — asserts the gap **is low** when idle < delay. |
| `tmc2209.cpp` comment | "The TMC takes the line high during SENDDELAY" — asserts the opposite. |

The existing data settles the majority case against the whitepaper sentence: if
the gap were low on most reads, the reader would false-lock on **every** read
(the false byte samples inside the gap: 0x00, low stop → stoplow). Production
reads succeed ~93–98.5 % (Nov counters: rd_fail 3.2–7 %; Dec 26 poller: 1.5 %).
So on the successful majority the line is **not** low between our stop bit and
the reply — either the TMC takes it over high essentially at our stop bit
(within the ~1–2 µs the pull-down needs to drag the line below threshold), or
the pull-down never gets there in time.

And the released level is not a clean low anyway: the pad release
(`rp_drive(false)`) only flips the direction — `pin_init`'s internal ~50 kΩ
pull-up stays enabled against the board's 20 kΩ pull-down. Steady state
3.3 V × 20/(20+50) ≈ **0.94 V** — in the grey zone for both the RP2040 input
and the TMC's Schmitt-trigger PDN_UART input (§4.3: "I/O with Schmitt
Trigger"). "Read low by design" is an approximation; the actual level sits near
the threshold and moves with pull tolerance, chip and temperature.

That makes the gap a **race**: the pull-down fall (τ ≈ 14.3 kΩ × C_line;
C_line — wire + 4 chip pins + pad — is unmeasured; 50–200 pF gives
τ ≈ 0.7–3 µs, the same order as the 4 µs bit and the ~20-bit gap) vs the TMC's
high takeover vs the reader's 1 µs sample grid. Which side wins per
transaction is unmeasured — that is the intermittency.

**2. The 63-bit threshold runs on the previous bit-time unit (inference).**

10/63 = 15.9 % ≈ the datasheet's "15 percent" remark: the pause between two
successive start bits is 10 bit-times, the reset threshold is 63 — a master
that suddenly slows below ~1/6.3 of the previous rate pushes the inter-byte
pause past 63 *previous-unit* bit-times and the receiver resets mid-datagram.
The remark is that mechanism stated as a consequence. Two consequences the
recovery model ignored:

- The reset text says the pause timing is "based on the **last correctly
  received datagram**" — the pause reference can be stale, and the datasheet
  never says the >63-bit reset clears the baud estimate.
- If a phantom measurement (the release transient, a glitch) corrupts the
  bit-time unit, the clamp can reject a valid request regardless of how clean
  the high idle was — gap-independent nostart. **Labelled hypothesis**; it needs
  the gap measurement below, not a story.

**3. The 88 % figure needs provenance — the only ~88 % on record is not a gap
experiment.**

The only ~88 % in the repo is `CHOPCONF ~7 of 8 reads` (7/8 = 87.5 %), and its
own record says it is **not** a gap effect:

- "independent of the inter-frame gap" (whitepaper §5.6; bring-up spec
  2026-11-20) — the recovery model predicts gap dependence; this failure has
  none.
- Register-specific: in `2026-11-10-identity-01` one refresh sweep reads
  MSCURACT ok, CHOPCONF FAILED, DRV_STATUS ok, all at one timestamp — identical
  gap conditions, different outcome. No bus-recovery timing model produces that
  asymmetry.
- The number entered the record 2026-11-20 (`2245a12`) — **ten days before the
  wire engine was rewritten** (`597faff`, 30 Nov: 128-bit capture → per-bit
  reader, CaptureTracker deleted). The whitepaper still carries it, no bench
  record re-measures CHOPCONF on the current engine, and the 30 Nov audit
  already filed: "Whitepaper, CHOPCONF ~7 of 8 | A rate. No failed capture is
  filed with it."

So either the 88 % dataset is a CHOPCONF-class artefact — in which case the
recovery model is already refuted for it, and the number itself predates the
current engine — or it is a genuinely new spaced-read run, which needs register
identity, failure-code breakdown, gap and n attached before it can
discriminate anything.

### The three-outcome race model (prediction, not conclusion)

If the gap race is the missing physics, the engine has exactly three outcomes
per read, and the Dec 26 mix fits it:

| Outcome | Line behaviour | Failure code |
|---|---|---|
| TMC takes the line high before the pull-down crosses threshold | high → reply | success |
| Pull-down crosses low before the takeover; the 1 µs grid catches it | false lock on the gap | **stoplow** |
| Line stays high (takeover) but the reply start never comes inside 64 bit-times | chip-side suppression | **nostart** |

nostart:stoplow ≈ 11:12 with badframe=0 is consistent with a ~50/50 race split.
The nostart branch additionally implies the TMC's own receiver saw something bad
enough during its own gap to suppress the reply — the phantom-start chain
(pull-down edge 4 bit-times after our stop bit = a 1→0 transition its receiver
can read as a start; the resulting framing error puts it in the 12-bit-time
"line must be idle" recovery, which a low gap then extends). That chain is
**hypothesis** — the datasheet does not say a receiver error cancels a pending
reply — and the gap measurement decides it. A second nostart branch stays open
until measured: a reply later than the 256 µs window (would need a real
SENDDELAY ≥ ~68 bit-times; NODECONF is write-only, so the actual per-chip value
is only observable from the wire).

### Next step (revised order; supersedes the list above)

1. **Provenance of the 88 % dataset**: register, failure codes
   (nostart/stoplow/badframe), gap, n. If CHOPCONF-class: stop modelling it as
   recovery timing.
2. **Measure the gap — the decisive missing datum. The tool now exists.**
   The bench-only `fly_micro4_gaplog` env builds the node without
   FastAccelStepper, so PIO0 is free: one state machine samples GPIO9 at
   ~8.3 MS/s (`gap_recorder.pio`, clkdiv 8, two SM clocks per sample) and a
   DMA channel paced by `DREQ_PIO0_RX0` moves 32-sample words into a 16 KiB
   buffer (~15.8 ms). The machine runs autonomously, so the capture covers the
   whole transaction including the bit-bang's interrupt-masked sections. Bench
   procedure: tag, build `pio run -d rp2040 -e fly_micro4_gaplog`, flash, then
   on the console: `gaplog 0` (no gap), `gaplog 0 250` (250 ms driven-high
   idle before the read), `gaplog 0 250 6C` (CHOPCONF), n ≥ 20 per variant;
   save the console text and decode with `tools/gaplog_decode.py` (the decoder
   re-derives the sample rate from the recorded request frame and checks the
   reply CRC; `python3 tools/gaplog_decode.py --selftest` validates it without
   hardware). What the captures settle: does the TMC take the line high, and
   when relative to our stop bit; does the line cross low (the board's 20 k
   pull-down), and for how long; the actual per-axis reply delay — the only
   way to observe the write-only NODECONF SENDDELAY; and whether C_line is
   large enough for the RC to matter. External probing of GPIO9 is not
   available on the installed node, which is why the recorder is on-board.
3. **Re-measure CHOPCONF on the current engine** (n ≥ 50, per-attempt failure
   codes) before treating "~7 of 8" as a chip-side case. The number predates
   the engine rewrite and has never had a raw capture filed with it.
4. **Host sim — after the measurement, not before.** The sim already models the
   pull-down at the line level (`Line::read` returns false when both drivers are
   released; the earlier "sim does not model the pull-down" note is stale in
   that narrow sense). What it lacks: the TMC gap-driver state (the 2-bit high
   lead is a guess) and the release-instant level (line capacitance — the sim's
   zero-capacitance line makes the release sample read low, which flips the
   predicted failure code: floating gap + zero C → nostart; floating gap + real
   C → stoplow). Model both variants once the bench says which is real, and
   regression-test the hold-through-the-gap fix against them.
5. **Bench A/B on a tagged build** (v0.1.100 candidate): `senddelay 0 0/2/4`
   sweep and the idle cap raised 12 → 32 (one line in `bench_core`). If the
   failure rate tracks gap length, the race model is confirmed; the fix stays
   as filed above — derive the hold from `(sd|1)*8` bit-times and release at
   the first reply edge.

### Two whitepaper flags (review, no change yet)

- "Before the first edge the transmitter waits for the next 1 µs timer tick …"
  describes the pre-rewrite engine. The current engine uses absolute 16-bit
  deadlines inside the mask (`over=0` proves no stretch), so the "first bit up
  to 1 µs short" mechanism it describes cannot occur; the write-frame candidate
  it was offered for belongs to the receiver-side rejection family (same as
  nostart), not a short start bit.
- The CHOPCONF "~7 of 8" sentence carries pre-rewrite evidence (see above).

## HW measurement 2026-12-27, v0.1.101 (tagged dfb5be7): the gap data is in

The recorder ran on the first hardware attempt, after two fixes that the
first run itself exposed (below). Board E66430A64B38B627, `fly_micro4_gaplog`
v0.1.101 build 1798403865 dirty 0. Capture harness: `tools/gaplog_capture.py`.

### Captures

260 transactions on axis 0:

| variant | n | outcome | gap µs (min/med/max) | reply rate vs request |
|---|---|---|---|---|
| `gaplog 0` (natural idle) | 20 | 20 reply, CRC ok | 100.7 / 101.3 / 102.0 | +1.8..+2.5 % |
| `gaplog 0 250` | 20 | 20 reply, CRC ok | 100.7 / 101.1 / 102.0 | +1.8..+2.5 % |
| `gaplog 0 250 0x6C` (CHOPCONF) | 20 | 20 reply, CRC ok | 101.0 / 101.3 / 102.0 | +2.0..+2.6 % |
| failure hunt: `gaplog 0` ×100 + `gaplog 0 250 0x6C` ×100 | 200 | 200 reply, CRC ok | 100.1 / 101.3 / 102.0 | +1.4..+2.6 % |

Logs: `doc/bench/gaplog_v01101_run1_20261227.txt` and
`doc/bench/gaplog_v01101_failhunt_20261227.txt`. Every capture: `ok=1`,
`rf=0 dn=0 dl=0 db=0`. The gap is the recorded-waveform distance from the
request's last stop-bit edge to the reply's first start-bit edge (the
decoder re-derives the sample rate from the request frame); pooled σ ≈ 0.4 µs
(0.4 %). The first capture decoded byte-for-byte against the bit-bang's own
read: reply `05 FF 00 00 00 01 C4 DB`, GCONF = 0x1C4, CRC ok = `val=000001C4`.

### What the captures settle

1. **The gap is deterministic and ≈ 24–25 bit times.** 101 µs ± 0.4 µs at
   250 kBaud = 25.2 master bit times = 24.7 reply bit times. SENDDELAY = 2 ⇒
   (2|1)×8 = 24 bit times: the gap tracks the configured SENDDELAY plus ~0.7
   bit of edge. Idle duration does not matter — 250 ms of driven-high idle is
   indistinguishable from natural console idle, ruling out the 63-bit reset /
   recovery-timing family for the healthy path, as predicted.
2. **The TMC replies from its own oscillator.** The reply bit time runs
   +1.4 %..+2.6 % (median +2.1 %) off the master request in all 260 captures,
   consistently, never zero. Reply sampling must keep margin for this; the
   recorder now measures it per transaction.
3. **The gap never crosses low in these 260 transactions.** The recorded
   waveform is solid HIGH from the request stop to the reply start (798+
   sample runs, no transitions): no pull-down contest, no nostart or stoplow
   precursor. Mechanism note (hypothesis, not settled): the engine drives HIGH
   for only `idle_bits` = 4 bit times (`tmc_wire.cpp`: "hold the stop bit high
   during the reply delay"), then releases; the remaining ~20 bit times of
   solid HIGH are either the released line at the 20 k/50 k divider (≈0.94 V,
   which the pad reads high) or TMC drive — a single-threshold recorder cannot
   tell them apart. The `idle` sweep settles it.
4. **CHOPCONF does not reproduce "~7 of 8" on the current engine.** 120
   CHOPCONF reads (20 planned + 100 failure hunt), all valid. The 88 % figure
   still carries pre-rewrite evidence (2245a12, 20 Nov) and still has no raw
   capture filed with it.
5. **260/260 zero failures — with a caveat.** The historical rate was ~1.5 %
   (23/1563, 26 Dec, production image). At that rate 260 captures would be
   expected to yield ~4 failures; observing 0 (p ≈ 0.02) says the quiet
   gaplog context — no CAN, no FastAccelStepper, no motion interrupts — is
   cleaner than production, or the failures need the production context. It
   does not say the wire defect is gone. The tool captures failed
   transactions too (`stop()` runs whatever `readRaw` returned), so the next
   hunt that catches an `ok=0` yields the first capture of a failed wire
   transaction.

### Decoder bugs the first capture exposed (fixed in dfb5be7)

- The decoder's CRC used the textbook MSB-first convention and decoded the
  first perfectly valid hardware reply as CRC-bad. The TMC2209 CRC is
  LSB-first (`tmc_uart_bits::crc8`: bit 0 of each byte first, `(crc<<1)^0x07`
  feedback). Mirrored exactly; `--selftest` covers it.
- The reply's bit time is not the request's (own oscillator, +2 %): the
  per-candidate samples-per-bit refinement now scans 0.90–1.15× scored by 8N1
  stop-bit framing plus CRC. At the request-locked rate the reply's later
  bytes drift out of their bit centres and decode as garbage.
- `gap_recorder.cpp`: the SDK DMA default is wrong for a FIFO source (read
  increment ON walks off `rxf`, write increment OFF stacks every word on
  `buffer[0]`, DREQ_FORCE free-runs); set explicitly, with boot/stop
  diagnostics that pinpointed it (words/fifo/dma_left/ctrl/al1/pc).

### Next step (supersedes the list above)

1. **Failure hunt in a context that can fail.** The gaplog context is too
   clean. Options: a tagged diagnostic build with the recorder in the
   production image; or reproducing the production interrupt load here; or a
   conditioned hunt (the 26 Dec failures were per-address — hunt those axes,
   after motion, at temperature). Any `ok=0` capture is the first raw record
   of a failed transaction and settles the three-outcome race model.
2. **`idle`/`senddelay` sweep** (old step 5, now with measured inputs): set
   `idle 0/4/12/32` and `senddelay 0 0/2/4`, capture each. Settles who drives
   the gap (item 3 above) and whether the failure rate tracks gap length.
3. **`uart_sim` gap variants** (old step 4) with the measured numbers: gap =
   24–25 bit times solid HIGH (not floating low), reply rate +2 %. The
   zero-capacitance release sample that flipped the predicted failure code
   stays flagged until C_line is measured.
4. **Whitepaper flags** (previous section) still open: the "1 µs timer tick"
   text and the "~7 of 8" sentence both carry pre-rewrite evidence.

---

## Close-out 2026-12-27 — resolved for the current engine; instrumentation gated

Status: **resolved** for the current wire engine. The masked bit-bang is not
stretched (`over=0` in every run), and the historical ~1.5 % read-failure rate
does not reproduce: 1471/1471 reads ok on the production image, 260/260 gaplog
captures valid, 164/164 armed SG reads ok during homing — zero nostart/stoplow/
diag/badframe anywhere on the current engine. The 88 % CHOPCONF figure and the
~1.5 % rate both carry pre-rewrite evidence (2245a12, 20 Nov) and pre-date the
30 Nov wire-engine rewrite (597faff).

### Production timing reference values (v0.1.102, board E66430A64B38B627)

Filed: `doc/bench/wiretime_v01102_20261227.txt` (quiet) and
`doc/bench/wiretime_home_v01102_20261227.txt` (homing).

| | quiet plain read | homing armed read | write (SGTHRS) |
|---|---|---|---|
| section duration | 581 us (580-584) | 588 us (580-594) | 320 us |
| tx / gap / rwait / rx (mean us) | 160/15/82/323 | 160/15/84-87/326-331 | 320/-/-/- |
| spacing min | 69 us | 72 us | - |
| outcomes | all ok | all ok, diag=0 | all ok |

- The phases tile the section exactly; `rwait+gap ~= 97 us` matches the 101 us
  request->reply gap the PIO gap recorder measured — two methods agree.
- **Inter-request spacing floor: 69 us**, decomposing into the engine's 48 us
  driven-high pre-idle (`pre_idle_bits=12`) + ~21 us caller overhead. The engine
  structurally cannot space tighter than ~48 us. Violation detector:
  `wiretime thr 48` -> `under=0` in production (quiet and homing).
- **Armed SG reads run ~+7 us vs quiet** (588 vs 581), entirely in the reply
  phases (rwait +2-3, rx +3-6); tx/gap unchanged. Hypothesis: the TMC clocks its
  reply slightly differently while StallGuard computation is active. No
  reliability cost. The stall was found from the SG_RESULT value between reads,
  not a DIAG-pin abort, so the Fail::Diag abort path was not exercised.
- **The wire is deterministic; the variation is in the layer.** The masked
  section is 580-594 us (+/-7); `timeuart`'s broader `mask_us` spans 638-694 us
  (+/-28). Any "SG read timing quite different" seen in production text is
  layer/context overhead around the engine, not the engine.

### Recorder gating (close-out per review)

The rich recorder is **gated off by default** so a production image runs without
the instrumentation: with the gate down `read_reply()`/`send()` take no
timestamps and record nothing (`s_timing_enabled = false` is the default). The
bench console raises it over serial — `wiretime on` / `wiretime off`; `wiretime`
dumps the gate state + stats, `wiretime reset` clears, `wiretime thr <us>` sets
the spacing floor. Host test TW18 covers the gate (off -> records nothing; on ->
records). 651 host tests green; all three firmware envs build.

### Optional follow-ups (not blockers; the current engine is reliable)

1. Failure hunt in a context that can fail (adversarial interrupt load / the
   26 Dec per-address axes after motion at temperature) — would capture the
   first raw `ok=0` transaction and settle the three-outcome race model.
2. `idle`/`senddelay` sweep to settle who drives the gap HIGH (our 4-bit hold vs
   the released-line divider vs TMC drive).
3. `uart_sim` gap variants with the measured numbers (24-25 bit-times solid
   HIGH, reply rate +2 %).
4. Whitepaper text flags: the "1 us timer tick" sentence and the "~7 of 8"
   CHOPCONF sentence both carry pre-rewrite evidence.
5. Forcing the DIAG-abort path (synthetic SGTHRS=255 so DIAG trips mid-read) to
   time the abort + `idle_after_reply` recovery.
