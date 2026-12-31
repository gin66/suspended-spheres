#include "tmc_wire.h"

namespace tmc_wire {

namespace {

bool BSP_RAM(sample_at)(void*, uint16_t deadline) {
    const bsp::Ops& o = bsp::ops();
    o.wait_until16(o.ctx, deadline);
    return o.gpio_read(o.ctx, o.tmc_uart_pin);
}

uint8_t s_fail = 0;
uint8_t s_fail_byte = 0;

// --- todo/24: masked bit-bang section timing --------------------------------
// The timestamps are taken inside the interrupt-masked region:
//   irq_save -> start = us_now32 -> bit-bang -> finish = us_now32 -> irq_restore
// A timestamp after the re-enable would include the ISRs that were waiting;
// one before the disable would include the pre-idle drive. The delta is the
// masked bit-bang and nothing else.

// Slack for the per-bit DIAG poll, the gpio calls and function overhead, on
// top of the protocol bounds.
constexpr uint32_t kSectionSlackBits = 16;
// Bits sampled per reply byte once its start edge is found (8 data + stop).
constexpr uint32_t kReplySampleBits = 10;
// After releasing the pad, wait this many bit-times before sampling who owns
// the line. The TMC drives the line high within ~0.5 bit of a read request
// (bus sweep), and holds it high through SENDDELAY (24 bit-times at value 2)
// before the reply start bit. With the internal pull-up off, a high sample
// means the TMC has taken the bus; a low sample means the timing was wrong
// (released before takeover) or the TMC is not answering (e.g. it rejected
// the request on CRC) and must not be mistaken for a reply start edge.
constexpr uint32_t kReleaseSettleBits = 2;

uint32_t s_sec_last_us = 0;
uint32_t s_sec_max_us = 0;
uint32_t s_sec_count = 0;
uint32_t s_sec_over = 0;
uint32_t s_sec_window_us = 0;

// Window in us: `bit_times` bit periods at clock_hz. Computed outside the
// masked region (a 64-bit divide must not sit inside the measured span).
// 0 when the clock is unknown; a 0 window never counts as an overrun.
uint32_t window_us_for(uint32_t bit_times, uint16_t bit_cycles) {
    const bsp::Ops& o = bsp::ops();
    const uint32_t hz = o.clock_hz(o.ctx);
    if (hz == 0) return 0;
    return (uint32_t)(((uint64_t)bit_times * bit_cycles * 1000000ull) / hz);
}

// --- todo/24: rich per-section recorder ------------------------------------
// One masked section, filled at its exit and recorded after irq_restore. The
// phase boundaries are 0 when the section never reached them; record_section
// turns the boundaries into durations and folds them into the per-kind
// aggregates, the outcome/armed counters, the duration histogram and the
// inter-request spacing.
struct SectionInfo {
    uint32_t start_us;
    uint32_t tx_end_us;      // request bits done; 0 if TX did not complete
    uint32_t release_us;     // hold ended, pad released; 0 if not reached
    uint32_t reply_start_us; // reply byte-0 start edge; 0 if never found
    uint32_t finish_us;
    uint32_t window_us;
    SectionKind kind;
    bool armed;
    Fail outcome;
};

struct PhaseAcc {
    uint32_t max_us = 0;
    uint32_t sum_us = 0;
};
struct KindAcc {
    uint32_t count = 0;
    uint32_t dur_min_us = 0;  // section duration; 0 until the first section
    uint32_t dur_max_us = 0;
    uint32_t dur_sum_us = 0;
    PhaseAcc tx, gap, replywait, rx;
};

KindAcc s_kind[2];
uint32_t s_armed_count = 0;
uint32_t s_outcome_count[4] = {0, 0, 0, 0};
uint32_t s_spacing_count = 0;
uint32_t s_spacing_min_us = 0;
uint32_t s_spacing_last_us = 0;
uint32_t s_spacing_threshold_us = 0;
uint32_t s_spacing_under_us = 0;
uint32_t s_hist[24] = {0};
uint32_t s_prev_finish_us = 0;
bool s_have_prev = false;
// The recorder gate. Off by default so a production image runs clean; the bench
// console raises it over serial (`wiretime on`). Read once per section at entry
// so a section is consistently measured or not.
bool s_timing_enabled = false;

void acc_phase(PhaseAcc& a, uint32_t val) {
    a.sum_us += val;
    if (val > a.max_us) a.max_us = val;
}

// Highest set bit index, saturating at 23 (buckets cover up to ~8.4 M us).
uint32_t log2_bucket(uint32_t v) {
    uint32_t b = 0;
    while (v >>= 1) ++b;
    return b > 23 ? 23 : b;
}

// Bookkeeping only, called after irq_restore; the stamps were taken inside the
// mask. A duration past the window is not protocol: something outside the wire
// engine stretched the section.
void record_section(const SectionInfo& s) {
    const uint32_t dur_us = s.finish_us - s.start_us;
    // Legacy Timing fields (the wiretime command).
    ++s_sec_count;
    s_sec_last_us = dur_us;
    s_sec_window_us = s.window_us;
    if (s_sec_count == 1 || dur_us > s_sec_max_us) s_sec_max_us = dur_us;
    if (s.window_us != 0 && dur_us > s.window_us) ++s_sec_over;

    // Per-kind section duration.
    KindAcc& k = s_kind[(uint8_t)s.kind];
    ++k.count;
    if (k.count == 1 || dur_us < k.dur_min_us) k.dur_min_us = dur_us;
    if (dur_us > k.dur_max_us) k.dur_max_us = dur_us;
    k.dur_sum_us += dur_us;

    // Phase durations; a boundary of 0 means the section never reached it.
    const uint32_t tx_us = s.tx_end_us ? s.tx_end_us - s.start_us : 0;
    const uint32_t gap_us =
        (s.release_us && s.tx_end_us) ? s.release_us - s.tx_end_us : 0;
    uint32_t rw_us = 0;
    if (s.reply_start_us && s.release_us) {
        rw_us = s.reply_start_us - s.release_us;
    } else if (s.outcome == Fail::NoStart && s.release_us) {
        rw_us = s.finish_us - s.release_us;  // waited out the whole window
    }
    const uint32_t rx_us =
        (s.reply_start_us) ? s.finish_us - s.reply_start_us : 0;
    acc_phase(k.tx, tx_us);
    acc_phase(k.gap, gap_us);
    acc_phase(k.replywait, rw_us);
    acc_phase(k.rx, rx_us);

    if (s.armed) ++s_armed_count;
    ++s_outcome_count[(uint8_t)s.outcome];
    ++s_hist[log2_bucket(dur_us)];

    // Inter-request spacing: previous section finish -> this section start.
    if (s_have_prev) {
        const uint32_t spacing_us = s.start_us - s_prev_finish_us;
        ++s_spacing_count;
        s_spacing_last_us = spacing_us;
        if (s_spacing_count == 1 || spacing_us < s_spacing_min_us)
            s_spacing_min_us = spacing_us;
        if (s_spacing_threshold_us != 0 && spacing_us < s_spacing_threshold_us)
            ++s_spacing_under_us;
    }
    s_prev_finish_us = s.finish_us;
    s_have_prev = true;
}

}  // namespace

// Find the reply start bit: the first low after an observed high. A start is
// only determinate from a high->low edge; a low with no preceding high could be
// the pulled-down idle or a mid-frame bit, so it is never taken as a start.
//
// For byte 0 the caller has driven the line high up to this release instant,
// so the level at entry is that high; a start that begins immediately at
// release is then a real high->low at the first quarter-bit sample. For later
// bytes the previous stop bit provides the high (the reply is contiguous), so
// the first low in the window is the start.
//
// `max_steps` bounds the wait to the window (64 bit-times for both bytes), never
// beyond it, so a distant edge cannot be locked onto.
bool BSP_RAM(wait_start)(uint16_t bit_cycles, uint16_t max_steps,
                         bool require_high, uint16_t* start) {
    const bsp::Ops& o = bsp::ops();
    const uint16_t step = (uint16_t)(bit_cycles >> 2);
    uint16_t t = o.cycles_now16(o.ctx);
    bool seen_high = !require_high;
    if (require_high) {
        // Sample at the release instant. The line was just driven high, so a
        // low at the first loop sample is a genuine high->low start edge and
        // not a guess; if this is already low, no edge is observable here.
        seen_high = o.gpio_read(o.ctx, o.tmc_uart_pin);
    }
    for (uint32_t i = 0; i < max_steps; ++i) {
        t += step;
        o.wait_until16(o.ctx, t);
        if (o.gpio_read(o.ctx, o.tmc_uart_pin)) {
            seen_high = true;
        } else if (seen_high) {
            *start = t;
            return true;
        }
    }
    return false;
}

size_t build_bits(const uint8_t* data, size_t len, uint8_t* out) {
    size_t nbits = 0;
    for (size_t n = 0; n < len; ++n) {
        out[nbits++] = 0;                              // start
        for (uint32_t bit = 0; bit < 8; ++bit) {
            out[nbits++] = (uint8_t)((data[n] >> bit) & 1u);
        }
        out[nbits++] = 1;                              // stop
    }
    return nbits;
}

void BSP_RAM(send)(const uint8_t* data, size_t len, const Config& cfg) {
    const bsp::Ops& o = bsp::ops();
    uint8_t bits[8 * 10];
    const size_t nbits = build_bits(data, len, bits);

    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    o.wait_until16(o.ctx,
                   (uint16_t)(o.cycles_now16(o.ctx) +
                              (uint16_t)(cfg.pre_idle_bits * cfg.bit_cycles)));
    const bool timing = s_timing_enabled;
    const uint32_t window_us = timing
        ? window_us_for((uint32_t)nbits + cfg.idle_bits + kSectionSlackBits,
                        cfg.bit_cycles)
        : 0;
    const uint32_t irq = o.irq_save(o.ctx);
    const uint32_t start_us = timing ? o.us_now32(o.ctx) : 0;
    uint16_t t = o.cycles_now16(o.ctx);
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
    }
    const uint32_t tx_end_us = timing ? o.us_now32(o.ctx) : 0;
    const uint32_t finish_us = timing ? o.us_now32(o.ctx) : 0;
    o.irq_restore(o.ctx, irq);
    // A write has no reply phase inside the mask; the driven-high hold below
    // runs after irq_restore and is not part of the section.
    if (timing) {
        const SectionInfo sinfo = {start_us, tx_end_us, 0, 0, finish_us,
                                   window_us, SectionKind::Write, false,
                                   Fail::None};
        record_section(sinfo);
    }

    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    t += (uint16_t)(cfg.idle_bits * cfg.bit_cycles);
    o.wait_until16(o.ctx, t);
}

// SLAVECONF SENDDELAY register value (0..15) to reply-delay bit times:
// datasheet table (sd|1)*8; measured 24 bits at value 2 (bus sweep).
uint32_t send_delay_bits(uint8_t send_delay) {
    return (uint32_t)((send_delay | 1u) * 8u);
}

// The TMC keeps clocking the rest of its reply after an abort. A read reply
// is always kReplyBytes long (a write has no reply), and the caller knows how
// many bytes it already consumed, so stay input for the remaining ten-bit
// bytes plus a little postamble, then restore the idle-high line. Our bit is
// the slower one, so the wait cannot end early. When the request was complete
// but the reply has not started yet (DIAG abort on the last request bit), the
// TMC will still answer after its SENDDELAY gap: wait that out too.
void idle_after_reply(const bsp::Ops& o, const Config& cfg,
                     uint8_t remaining_bytes, bool wait_reply_delay) {
    // Never hold the line while the TMC may be clocking: release first.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, false, true);
    uint32_t bits = (uint32_t)remaining_bytes * 10u + 12u;
    if (wait_reply_delay) bits += send_delay_bits(cfg.send_delay);
    uint16_t t = o.cycles_now16(o.ctx);
    for (uint32_t i = 0; i < bits; ++i) {
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
    }
    o.gpio_pull_up(o.ctx, o.tmc_uart_pin);
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
}

bool BSP_RAM(read_reply)(const uint8_t* request, size_t len, const Config& cfg,
                    uint8_t reply[tmc_uart_bits::kReplyBytes]) {
    s_fail = (uint8_t)Fail::None;
    const bsp::Ops& o = bsp::ops();
    uint8_t bits[8 * 10];
    const size_t nbits = build_bits(request, len, bits);

    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    o.wait_until16(o.ctx,
                   (uint16_t)(o.cycles_now16(o.ctx) +
                              (uint16_t)(cfg.pre_idle_bits * cfg.bit_cycles)));
    // Window: TX bits + idle + takeover settle + one start window plus sample
    // bits per reply byte + slack — the engine's own bounds. Beyond it is not
    // protocol.
    uint32_t window_bits = (uint32_t)nbits + cfg.idle_bits +
                           kReleaseSettleBits + kSectionSlackBits;
    for (uint8_t n = 0; n < tmc_uart_bits::kReplyBytes; ++n) {
        window_bits += (n == 0 ? kByte0StartWindowBits
                               : kLaterByteStartWindowBits) +
                       kReplySampleBits;
    }
    const bool timing = s_timing_enabled;
    const uint32_t window_us =
        timing ? window_us_for(window_bits, cfg.bit_cycles) : 0;
    const uint32_t irq = o.irq_save(o.ctx);
    const uint32_t start_us = timing ? o.us_now32(o.ctx) : 0;
    // Armed-ness is read at entry: bb_tx_read always passes the latch, so the
    // engine cannot tell an armed (StallGuard) read from a plain one later.
    const bool armed = timing && cfg.diag != nullptr && cfg.diag->watch >= 0;

    uint16_t t = o.cycles_now16(o.ctx);
    uint32_t tx_end_us = 0;
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
        if (cfg.diag != nullptr && diag_latch::poll(*cfg.diag, o)) {
            const uint32_t finish_us = timing ? o.us_now32(o.ctx) : 0;
            o.irq_restore(o.ctx, irq);
            // The partial request is the whole section: no hold, no reply.
            if (timing) {
                const SectionInfo sinfo = {start_us, finish_us, 0, 0, finish_us,
                                           window_us, SectionKind::Read, armed,
                                           Fail::Diag};
                record_section(sinfo);
            }
            if (k + 1u < nbits) {
                // Request incomplete: the TMC will not answer, so taking the
                // line here cannot collide.
                o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
            } else {
                // The last stop bit was sent; the request is complete and the
                // TMC will answer. Do not take the line: wait out the reply,
                // then restore idle high.
                idle_after_reply(o, cfg, tmc_uart_bits::kReplyBytes, true);
            }
            s_fail = (uint8_t)Fail::Diag;
            return false;
        }
    }

    tx_end_us = timing ? o.us_now32(o.ctx) : 0;
    // Hold the stop bit high through the TMC's takeover window, then release
    // the pad. Drop the internal pull-up first so a released line that the
    // TMC does not drive is pulled decisively low by the board's 20 k, not
    // left in the ~0.94 V grey zone.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    t += (uint16_t)(cfg.idle_bits * cfg.bit_cycles);
    o.wait_until16(o.ctx, t);
    o.gpio_pull_none(o.ctx, o.tmc_uart_pin);
    o.gpio_drive(o.ctx, o.tmc_uart_pin, false, true);
    const uint32_t release_us = timing ? o.us_now32(o.ctx) : 0;

    // Handover verification: short settle, then sample who drives the line.
    // A low line means the TMC did not answer (or we released before its
    // takeover): fail as NoStart instead of false-locking the pull-down as a
    // reply start and misreporting a StopLow framing error.
    t = (uint16_t)(t + kReleaseSettleBits * cfg.bit_cycles);
    o.wait_until16(o.ctx, t);
    if (!o.gpio_read(o.ctx, o.tmc_uart_pin)) {
        s_fail = (uint8_t)Fail::NoStart;
        s_fail_byte = 0;
        const uint32_t finish_us = timing ? o.us_now32(o.ctx) : 0;
        o.gpio_pull_up(o.ctx, o.tmc_uart_pin);
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
        o.irq_restore(o.ctx, irq);
        if (timing) {
            const SectionInfo sinfo = {start_us, tx_end_us, release_us, 0,
                                       finish_us, window_us, SectionKind::Read,
                                       armed, Fail::NoStart};
            record_section(sinfo);
        }
        return false;
    }

    const tmc_uart_bits::SampleIo io = {nullptr, sample_at};

    bool ok = true;
    uint32_t reply_start_us = 0;
    for (uint8_t n = 0; n < tmc_uart_bits::kReplyBytes; ++n) {
        uint16_t start = 0;
        // First byte: the reply arrives within the SENDDELAY gap after the
        // request, and the line may still be pulled low before the TMC
        // takeover. Both bytes are searched over 64 bit-times: the bench
        // rejected a two-bit later-byte search (0c2c65c), and a later byte is
        // still contiguous, so a distant edge inside 64 bit-times is accepted
        // on purpose.
        const uint16_t max_steps = (n == 0)
            ? (uint16_t)(kByte0StartWindowBits * 4u)
            : (uint16_t)(kLaterByteStartWindowBits * 4u);
        if (!wait_start(cfg.bit_cycles, max_steps, n == 0, &start)) {
            s_fail = (uint8_t)Fail::NoStart;
            s_fail_byte = n;
            ok = false;
            break;
        }
        if (n == 0) reply_start_us = timing ? o.us_now32(o.ctx) : 0;
        uint8_t value = 0;
        const bool stop_high =
            tmc_uart_bits::read_byte_8n1(io, start, cfg.bit_cycles, &value);
        reply[n] = value;
        // DIAG is polled once after the stop sample, not on every bit.
        // On an abort the TMC may still be clocking data: leave the pad input
        // and let it release. Driving high here would short the shared line.
        const bool diag_hit =
            cfg.diag != nullptr && diag_latch::poll(*cfg.diag, o);
        if (diag_hit || !stop_high) {
            const uint32_t finish_us = timing ? o.us_now32(o.ctx) : 0;
            o.irq_restore(o.ctx, irq);
            if (timing) {
                const SectionInfo sinfo = {start_us, tx_end_us, release_us,
                                           reply_start_us, finish_us, window_us,
                                           SectionKind::Read, armed,
                                           (Fail)(diag_hit ? Fail::Diag
                                                           : Fail::StopLow)};
                record_section(sinfo);
            }
            idle_after_reply(
                o, cfg,
                (uint8_t)(tmc_uart_bits::kReplyBytes - 1u - n), false);
            s_fail = (uint8_t)(diag_hit ? Fail::Diag : Fail::StopLow);
            s_fail_byte = n;
            return false;
        }
    }

    // All eight stops were high; the TMC is still driving its (high) postamble,
    // so taking the line now is protected.
    o.gpio_pull_up(o.ctx, o.tmc_uart_pin);
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    const uint32_t finish_us = timing ? o.us_now32(o.ctx) : 0;
    o.irq_restore(o.ctx, irq);
    // Reached both on success (s_fail == None) and after a NoStart break.
    if (timing) {
        const SectionInfo sinfo = {start_us, tx_end_us, release_us,
                                   reply_start_us, finish_us, window_us,
                                   SectionKind::Read, armed, (Fail)s_fail};
        record_section(sinfo);
    }
    return ok;
}

Fail fail_reason() { return (Fail)s_fail; }
uint8_t fail_byte() { return s_fail_byte; }

Timing timing() {
    return Timing{s_sec_count, s_sec_last_us, s_sec_max_us, s_sec_window_us,
                  s_sec_over};
}

void timing_reset() {
    s_sec_last_us = 0;
    s_sec_max_us = 0;
    s_sec_count = 0;
    s_sec_over = 0;
    s_sec_window_us = 0;
}

WireTiming wire_timing() {
    WireTiming t{};
    for (uint8_t i = 0; i < (uint8_t)SectionKind::Count; ++i) {
        const KindAcc& k = s_kind[i];
        t.kind[i].count = k.count;
        t.kind[i].min_us = k.dur_min_us;
        t.kind[i].max_us = k.dur_max_us;
        t.kind[i].sum_us = k.dur_sum_us;
        t.kind[i].tx_max_us = k.tx.max_us;
        t.kind[i].tx_sum_us = k.tx.sum_us;
        t.kind[i].gap_max_us = k.gap.max_us;
        t.kind[i].gap_sum_us = k.gap.sum_us;
        t.kind[i].replywait_max_us = k.replywait.max_us;
        t.kind[i].replywait_sum_us = k.replywait.sum_us;
        t.kind[i].rx_max_us = k.rx.max_us;
        t.kind[i].rx_sum_us = k.rx.sum_us;
    }
    t.armed_count = s_armed_count;
    for (uint8_t i = 0; i < 4; ++i) t.outcome_count[i] = s_outcome_count[i];
    t.spacing_count = s_spacing_count;
    t.spacing_min_us = s_spacing_min_us;
    t.spacing_last_us = s_spacing_last_us;
    t.spacing_threshold_us = s_spacing_threshold_us;
    t.spacing_under_us = s_spacing_under_us;
    for (uint8_t i = 0; i < 24; ++i) t.hist[i] = s_hist[i];
    return t;
}

void wire_timing_reset() {
    for (uint8_t i = 0; i < (uint8_t)SectionKind::Count; ++i)
        s_kind[i] = KindAcc{};
    s_armed_count = 0;
    for (uint8_t i = 0; i < 4; ++i) s_outcome_count[i] = 0;
    s_spacing_count = 0;
    s_spacing_min_us = 0;
    s_spacing_last_us = 0;
    s_spacing_under_us = 0;
    for (uint8_t i = 0; i < 24; ++i) s_hist[i] = 0;
    s_prev_finish_us = 0;
    s_have_prev = false;
    // The spacing threshold is a setting and survives the reset.
}

void wire_timing_set_spacing_threshold(uint32_t us) {
    s_spacing_threshold_us = us;
}

void wire_timing_enable(bool on) { s_timing_enabled = on; }
bool wire_timing_enabled() { return s_timing_enabled; }

}  // namespace tmc_wire
