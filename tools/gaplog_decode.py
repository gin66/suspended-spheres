#!/usr/bin/env python3
"""gaplog_decode.py - decode a `gaplog` capture from the TMC wire (todo/24).

Input is the console text of one `gaplog [axis] [gap_ms] [reg]` run: the
`gaplog: hz=...` header line, the hex word dump, and the `gaplog end` line.

The recorder (rp2040/src/hw_untested/gap_recorder.cpp) samples GPIO9 at a
fixed rate and DMA's 32-sample words to a RAM buffer; this script turns the
words back into the wire waveform and answers the questions todo/24 needs:

  * where the request datagram starts and whether it was recorded intact,
  * what the line does between the request's last stop bit and the TMC's
    reply start bit - who drives it (the board's 20 k pull-down pulls the
    released line low; the TMC only drives its reply),
  * how long that gap is, in samples and nominal bit times,
  * whether a reply follows at all, and whether its CRC is valid.

The sample rate is re-derived from the recorded frame: the request datagram
is known (it is in the header), so the decoder locks onto it, then refines
samples-per-bit against the reply's CRC. Nothing about the PIO clock divider
has to be exact.

Usage:
    python3 tools/gaplog_decode.py capture.txt [--plot]
    python3 tools/gaplog_decode.py --selftest
"""

import argparse
import re
import sys

KSYNC = 0x05
BIT_BAUD = 250000  # TMC2209 wire baud (doc/motion_streaming_whitepaper.md 5.6)


def crc8(data):
    """TMC2209 datagram CRC: poly 0x07, init 0, LSB-first byte order.

    Mirrors tmc_uart_bits::crc8 exactly: bit 0 of each byte enters first and
    the crc shifts left with 0x07 feedback.  The textbook MSB-first variant
    decodes valid frames as CRC-bad (it disagreed with the wire on the first
    hardware capture, v0.1.100).
    """
    crc = 0
    for byte in data:
        for _ in range(8):
            if ((crc >> 7) ^ (byte & 1)) != 0:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
            byte >>= 1
    return crc


def byte_bits(b):
    """One 8N1 byte on the wire: start(0), data LSB-first, stop(1)."""
    return [0] + [(b >> k) & 1 for k in range(8)] + [1]


def request_bits(req_bytes):
    out = []
    for b in req_bytes:
        out.extend(byte_bits(b))
    return out


def words_to_bits(words, lsb_first):
    bits = []
    for w in words:
        for k in range(32):
            bits.append((w >> k) & 1 if lsb_first else (w >> (31 - k)) & 1)
    return bits


def edge_positions(bits):
    """Falling-edge sample positions (high -> low)."""
    return [s for s in range(1, len(bits)) if bits[s] == 0 and bits[s - 1] == 1]


def find_request(bits, pattern, spb):
    """Lock onto the request at one samples-per-bit: falling edge then a
    bit-centre pattern match. Returns the start sample index, or None."""
    n = len(pattern)
    for s in edge_positions(bits):
        if s + n > len(bits):
            continue
        ok = True
        for i in range(n):
            centre = s + int((i + 0.5) * spb)
            if centre >= len(bits) or bits[centre] != pattern[i]:
                ok = False
                break
        if ok:
            return s
    return None


def lock_request(bits, pattern, spb_nominal):
    """Find the request datagram and the true samples-per-bit.

    The header hz= is the recorder's nominal rate; if the PIO clock divider
    semantics differ from the assumption, the true rate is off by a few
    percent and a single-spb lock fails. Search a range around the nominal
    rate instead - the 40-bit centre match only succeeds at the true rate.
    Returns (s0, spb) or (None, None).
    """
    lo = spb_nominal * 0.70
    hi = spb_nominal * 1.40
    steps = 560
    for k in range(steps + 1):
        spb = lo + (hi - lo) * k / steps
        s0 = find_request(bits, pattern, spb)
        if s0 is not None:
            return s0, spb
    return None, None


SYNC_PATTERN = byte_bits(KSYNC)  # 0 1 0 1 0 0 0 0 0 1


def find_reply_candidates(bits, from_s, to_s, spb):
    """All sync-pattern lock positions after `from_s`.

    When the pull-down holds the gap low, the reply's start bit continues the
    low run and its edge is not visible: up to one bit of candidate positions
    all centre-match the sync pattern. The reply CRC picks the true start.
    """
    cands = []
    for s in range(from_s, min(to_s, len(bits) - len(SYNC_PATTERN))):
        if bits[s]:
            continue
        ok = True
        for i in range(len(SYNC_PATTERN)):
            centre = s + int((i + 0.5) * spb)
            if centre >= len(bits) or bits[centre] != SYNC_PATTERN[i]:
                ok = False
                break
        if ok:
            cands.append(s)
    return cands


def decode_reply(bits, s, spb):
    """Decode 8 bytes from a reply start edge. Returns (bytes, stops).

    Each 8N1 byte spans 10 bit times: start, data LSB-first, stop.
    """
    out = []
    stops = []
    for k in range(8):
        base = s + int(k * 10 * spb)
        v = 0
        for i in range(8):
            centre = base + int((i + 1.5) * spb)
            if centre < len(bits):
                v |= bits[centre] << i
        out.append(v)
        stop = base + int(9.5 * spb)
        stops.append(bits[stop] if stop < len(bits) else None)
    return out, stops


def refine_spb(bits, s_reply, spb_nominal):
    """Refine samples-per-bit for one candidate so the reply decodes with a
    valid CRC and clean 8N1 framing.

    The TMC2209 replies from its own internal oscillator, so the reply's bit
    time differs from the master request's by a few percent (measured +2.3%
    on the first hardware capture, v0.1.100); the request lock cannot pin the
    reply rate.  Scan a wide band at 0.01 steps and score by framing: every
    stop bit high is necessary for valid 8N1, and the CRC settles it.
    """
    best = spb_nominal
    best_score = -1
    best_dist = 1 << 30
    lo = int(spb_nominal * 0.90 * 100)
    hi = int(spb_nominal * 1.15 * 100)
    for k in range(lo, hi + 1):
        spb = k / 100.0
        if spb <= 4:
            continue
        reply, stops = decode_reply(bits, s_reply, spb)
        score = 0
        if reply[0] == KSYNC:
            score += 2
        score += 2 * sum(1 for s in stops if s == 1)
        if crc8(reply[:7]) == reply[7]:
            score += 10
        dist = abs(k - spb_nominal * 100)
        if score > best_score or (score == best_score and dist < best_dist):
            best_score = score
            best_dist = dist
            best = spb
    return best


def run_length(bits, lo, hi):
    """Run-length encode bits[lo:hi] as (level, count) pairs."""
    runs = []
    if lo >= hi:
        return runs
    cur = bits[lo]
    n = 0
    for i in range(lo, hi):
        if bits[i] == cur:
            n += 1
        else:
            runs.append((cur, n))
            cur = bits[i]
            n = 1
    runs.append((cur, n))
    return runs


def parse_capture(text):
    """Pull the header and word dump out of console text."""
    # The header line is the one carrying hz=; the recorder's boot line also
    # starts with 'gaplog:' and must not be mistaken for it.
    m = re.search(r"^gaplog:.*hz=.*$", text, re.M)
    if not m:
        raise ValueError("no 'gaplog: hz=...' header line found")
    header = {}
    for tok in m.group(0).split():
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        header[k] = v
    req_m = re.search(r"req=\s*((?:[0-9A-Fa-f]{2} )*?[0-9A-Fa-f]{2})(?:\s+\w+=|$)",
                      m.group(0))
    header["req"] = [int(x, 16) for x in req_m.group(1).split()] if req_m else []
    words = []
    for line in text[m.end():].splitlines():
        line = line.strip()
        if line == "gaplog end":
            break
        if re.fullmatch(r"(?:[0-9A-Fa-f]{8} +){0,8}[0-9A-Fa-f]{8}", line):
            words.extend(int(w, 16) for w in line.split())
    return header, words


def analyze(header, words):
    """Decode a capture. Returns a result dict, or None when the request
    datagram is not in the capture (calibration failed).

    result: {s0, lsb_first, spb, req_end, s_reply, gap_samples, reply,
             stops, crc_ok, outcome} with outcome in
             {'reply', 'pattern_nocrc', 'nostart'}.
    """
    hz = int(header.get("hz", "0"))
    req = header.get("req", [])
    if hz <= 0 or len(req) != 4:
        raise ValueError("header lacks hz or a 4-byte req")
    if not words:
        raise ValueError("buffer empty (words=0) - the DMA never ran")
    spb_nominal = hz / BIT_BAUD

    pattern = request_bits(req)
    found = None
    for lsb_first in (True, False):
        bits = words_to_bits(words, lsb_first)
        s0, spb_lock = lock_request(bits, pattern, spb_nominal)
        if s0 is not None:
            found = (bits, s0, lsb_first, spb_lock)
            break
    if found is None:
        return None
    bits, s0, lsb_first, spb_nominal = found
    req_end = s0 + int(40 * spb_nominal)
    # Search for the reply within the largest legal SENDDELAY gap plus margin:
    # sd <= 15 => 15*8 = 120 bit times, plus 50 bits of reply-clock drift.
    cands = find_reply_candidates(bits, req_end, req_end + int(170 * spb_nominal),
                                  spb_nominal)
    spb = spb_nominal
    reply = stops = None
    crc_ok = False
    outcome = "nostart"
    s_reply = None
    # A low gap hides the reply's start edge: every candidate within one bit
    # of the true start centre-matches the sync pattern AND decodes the reply
    # identically (their bit centres land inside the true bit intervals), so
    # the line itself carries no sub-bit information about the start. Try all
    # candidates and take the middle of the CRC-valid ones - an unbiased
    # estimate within +/- one bit. A wrong candidate outside that window is
    # offset by more than a bit, which no samples-per-bit refinement can
    # repair, so its CRC stays invalid.
    valid = []
    for s in cands[:256]:
        spb_c = spb_nominal
        reply_c, stops_c = decode_reply(bits, s, spb_c)
        if not (reply_c[0] == KSYNC and crc8(reply_c[:7]) == reply_c[7]):
            spb_c = refine_spb(bits, s, spb_nominal)
            reply_c, stops_c = decode_reply(bits, s, spb_c)
        if reply_c[0] == KSYNC and crc8(reply_c[:7]) == reply_c[7]:
            valid.append((s, spb_c, reply_c, stops_c))
    if valid:
        s_reply, spb, reply, stops = valid[len(valid) // 2]
        crc_ok = True
        outcome = "reply"
    elif cands:
        # A sync-shaped pattern was seen but never decoded: report the
        # first candidate so the waveform still gets analysed.
        outcome = "pattern_nocrc"
        s_reply = cands[0]
        reply, stops = decode_reply(bits, s_reply, spb_nominal)
    else:
        outcome = "nostart"
    return {
        "hz": hz,
        "bits": bits,
        "s0": s0,
        "lsb_first": lsb_first,
        "spb_nominal": spb_nominal,
        "spb": spb,
        "req_end": req_end,
        "s_reply": s_reply,
        "gap_samples": (s_reply - req_end) if s_reply is not None else None,
        "reply": reply,
        "stops": stops,
        "crc_ok": crc_ok,
        "outcome": outcome,
    }


def implied_hz(spb):
    """The sample rate the locked frame implies (250 kBaud wire)."""
    return 250000.0 * spb


def report(r, plot=False):
    hz_req = implied_hz(r["spb_nominal"])
    spb = r["spb"]
    hz_rep = implied_hz(spb)
    print(f"  sample rate implied by the request frame: {hz_req / 1e6:.3f} MS/s "
          f"(header nominal {r['hz'] / 1e6:.3f})")
    if r["s_reply"] is not None:
        print(f"  reply frame rate: {hz_rep / 1e6:.3f} MS/s "
              f"({(hz_rep / hz_req - 1) * 100:+.1f}% vs request - the TMC "
              f"replies from its own oscillator)")
    print(f"  request locked at sample {r['s0']} "
          f"(t={r['s0'] / hz_req * 1e6:.1f} us, bit order "
          f"{'LSB' if r['lsb_first'] else 'MSB'}-first)")
    if r["s_reply"] is not None:
        g = r["gap_samples"]
        print(f"  gap: {g} samples = {g / hz_req * 1e6:.1f} us = "
              f"{g / r['spb_nominal']:.2f} master bit times = "
              f"{g / spb:.2f} reply bit times, reply starts at sample "
              f"{r['s_reply']}")
    else:
        print("  gap: NO reply start edge within 170 bit times after the "
              "request")

    # The gap waveform: who drove the line. Low = the board's 20 k pull-down
    # (the TMC never drives low before its start bit); high = somebody holds
    # the line up (our stop-bit drive, or the TMC early).
    hi = r["s_reply"] if r["s_reply"] is not None else \
        min(len(r["bits"]), r["req_end"] + int(170 * r["spb_nominal"]))
    runs = run_length(r["bits"], r["req_end"], hi)
    print("  gap waveform (run-length, level x count):")
    for level, count in runs[:40]:
        print(f"    {'HIGH' if level else 'LOW '} x{count} "
              f"({count / r['spb_nominal']:.2f} master bit)")
    if len(runs) > 40:
        print(f"    ... {len(runs) - 40} more runs")

    if r["s_reply"] is None:
        print("gaplog decode: outcome = nostart (no reply start edge within "
              "170 bit times after the request)")
        return
    print(f"  reply (spb={spb:.3f}): " +
          " ".join(f"{b:02X}" for b in r["reply"]) +
          f"  crc {'ok' if r['crc_ok'] else 'BAD'}")
    print("  reply stop bits: " +
          " ".join("1" if s else ("0" if s is False else "?") for s in r["stops"]))
    end = r["s_reply"] + int(80 * spb)
    print(f"  reply ends at sample {end} (t={end / hz_rep * 1e6:.1f} us)")
    if r["outcome"] == "pattern_nocrc":
        print("gaplog decode: outcome = a sync-shaped pattern was seen but no "
              "candidate decoded with a valid CRC - suspect the line during "
              "the reply or the lock")
    else:
        print("gaplog decode: outcome = reply, CRC ok")

    if plot:
        lo = max(0, r["req_end"] - int(5 * r["spb_nominal"]))
        hi = min(len(r["bits"]),
                 (r["s_reply"] + int(90 * spb)) if r["s_reply"] is not None
                 else r["req_end"] + int(170 * r["spb_nominal"]))
        print("  plot ('-' high, '_' low, 1 char per sample):")
        for start in range(lo, hi, 256):
            row = "".join("_" if b == 0 else "-"
                          for b in r["bits"][start:start + 256])
            print(f"    {start:7d} |{row}|")


def decode(header, words, plot=False):
    r = analyze(header, words)
    if r is None:
        print("gaplog decode: request datagram not found in the capture - "
              "the recorder missed the frame or the line never toggled")
        return 1
    report(r, plot=plot)
    return 0


def selftest():
    """Synthesise captures and check the decoder end to end."""
    hz = 8_000_000  # spb = 32 exactly
    spb = hz // BIT_BAUD
    req = [0x05, 0x01, 0x6C, 0x00]
    req[3] = crc8(req[:3])
    # Reply: sync, reg, 4 data bytes, unknown byte, crc.
    reply = [KSYNC, 0x6C, 0x11, 0x22, 0x33, 0x44, 0x55, 0]
    reply[7] = crc8(reply[:7])

    def build(gap_low, gap_high_after=0, with_reply=True, hz_real=hz):
        # Every wire bit becomes spb samples: the recorder samples at a fixed
        # rate, not once per bit.
        spb_real = hz_real // BIT_BAUD
        bits = [1] * (64 * spb_real)  # idle high before the frame
        for b in req:
            for bit in byte_bits(b):
                bits.extend([bit] * spb_real)
        req_end = len(bits)
        bits.extend([0] * (gap_low * spb_real))   # the gap: pull-down low
        bits.extend([1] * (gap_high_after * spb_real))
        s_reply = None
        if with_reply:
            s_reply = len(bits)
            for b in reply:
                for bit in byte_bits(b):
                    bits.extend([bit] * spb_real)
        bits.extend([1] * (200 * spb_real))  # idle after
        words = []
        for i in range(0, len(bits) - len(bits) % 32, 32):
            w = 0
            for k in range(32):
                if bits[i + k]:
                    w |= 1 << k
            words.append(w)
        return words, s_reply, spb_real

    def capture_text(words, req_bytes, hz_header=hz):
        return (f"boot lines\n"
                f"gaplog: hz={hz_header} idle=4 sd=2 axis=0 addr=1 reg=6C "
                f"gap_ms=0 "
                f"req={' '.join(f'{b:02X}' for b in req_bytes)} "
                f"ok=1 val=00443322 rf=0 dn=0 dl=0 db=0 words={len(words)}\n" +
                "\n".join(" ".join(f"{w:08X}" for w in words[i:i + 8])
                          for i in range(0, len(words), 8)) +
                "\ngaplog end\n")

    cases = [
        ("reply present", dict(gap_low=96), "reply", hz, hz),
        ("max SENDDELAY gap", dict(gap_low=120), "reply", hz, hz),
        ("gap high then reply", dict(gap_low=40, gap_high_after=60), "reply",
         hz, hz),
        ("nostart", dict(gap_low=300, with_reply=False), "nostart", hz, hz),
        # The header rate is the recorder's nominal estimate; if the PIO clock
        # divider differs from the assumption the true rate is off. The lock
        # searches a range around the nominal rate and must still find the
        # frame (7.5 MS/s true vs 8.0 MS/s claimed: ratio 0.94).
        ("header rate wrong", dict(gap_low=96, hz_real=7_500_000), "reply",
         hz, 7_500_000),
    ]
    for name, kwargs, want, hz_header, hz_real in cases:
        words, s_reply, spb_real = build(**kwargs)
        header, got_words = parse_capture(capture_text(words, req, hz_header))
        assert got_words == words, f"{name}: word parse mismatch"
        assert header["hz"] == str(hz_header), f"{name}: hz parse mismatch"
        assert header["req"] == req, f"{name}: req parse mismatch"
        r = analyze(header, got_words)
        assert r is not None, f"{name}: request not locked"
        assert r["outcome"] == want, f"{name}: outcome {r['outcome']} != {want}"
        if want == "reply":
            assert r["reply"] == reply, f"{name}: reply bytes {r['reply']}"
            assert r["crc_ok"], f"{name}: crc"
            # A low gap hides the start edge: the lock sits within one bit of
            # the true start (the median of the CRC-valid candidates), so the
            # gap carries +/- one bit of irreducible uncertainty.
            gap_true = s_reply - (64 + 40) * spb_real
            assert abs(r["gap_samples"] - gap_true) <= int(r["spb"]), \
                f"{name}: gap {r['gap_samples']} vs true {gap_true}"
        print(f"--- selftest: {name}: ok "
              f"(gap={r['gap_samples']} samples = "
              f"{r['gap_samples'] / r['spb'] if r['gap_samples'] is not None else -1:.1f} bit, "
              f"outcome={r['outcome']})")
    print("selftest: ok")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("capture", nargs="?", help="console text of one gaplog run")
    ap.add_argument("--plot", action="store_true",
                    help="also print an ASCII waveform around the frame")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.capture:
        ap.error("a capture file (or --selftest) is required")
    with open(args.capture, "r", errors="replace") as f:
        text = f.read()
    try:
        header, words = parse_capture(text)
    except ValueError as e:
        print(f"gaplog decode: {e}")
        return 1
    return decode(header, words, plot=args.plot)


if __name__ == "__main__":
    sys.exit(main())