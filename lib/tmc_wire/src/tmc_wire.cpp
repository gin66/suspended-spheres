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

// Bookkeeping only, called after irq_restore; start/finish were taken inside
// the mask. A duration past the window is not protocol: something outside the
// wire engine stretched the section.
void record_section(uint32_t start_us, uint32_t finish_us,
                    uint32_t window_us) {
    const uint32_t dur_us = finish_us - start_us;
    ++s_sec_count;
    s_sec_last_us = dur_us;
    s_sec_window_us = window_us;
    if (s_sec_count == 1 || dur_us > s_sec_max_us) s_sec_max_us = dur_us;
    if (window_us != 0 && dur_us > window_us) ++s_sec_over;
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
    const uint32_t window_us =
        window_us_for((uint32_t)nbits + cfg.idle_bits + kSectionSlackBits,
                      cfg.bit_cycles);
    const uint32_t irq = o.irq_save(o.ctx);
    const uint32_t start_us = o.us_now32(o.ctx);
    uint16_t t = o.cycles_now16(o.ctx);
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
    }
    const uint32_t finish_us = o.us_now32(o.ctx);
    o.irq_restore(o.ctx, irq);
    record_section(start_us, finish_us, window_us);

    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    t += (uint16_t)(cfg.idle_bits * cfg.bit_cycles);
    o.wait_until16(o.ctx, t);
}

// The TMC keeps clocking the rest of its reply after an abort. A read reply
// is always kReplyBytes long (a write has no reply), and the caller knows how
// many bytes it already consumed, so stay input for the remaining ten-bit
// bytes plus a little postamble, then restore the idle-high line. Our bit is
// the slower one, so the wait cannot end early.
void idle_after_reply(const bsp::Ops& o, const Config& cfg,
                     uint8_t remaining_bytes) {
    // Never hold the line while the TMC may be clocking: release first.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, false, true);
    const uint32_t bits = (uint32_t)remaining_bytes * 10u + 4u;
    uint16_t t = o.cycles_now16(o.ctx);
    for (uint32_t i = 0; i < bits; ++i) {
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
    }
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
    // Window: TX bits + idle + one start window plus sample bits per reply
    // byte + slack — the engine's own bounds. Beyond it is not protocol.
    uint32_t window_bits = (uint32_t)nbits + cfg.idle_bits + kSectionSlackBits;
    for (uint8_t n = 0; n < tmc_uart_bits::kReplyBytes; ++n) {
        window_bits += (n == 0 ? kByte0StartWindowBits
                               : kLaterByteStartWindowBits) +
                       kReplySampleBits;
    }
    const uint32_t window_us = window_us_for(window_bits, cfg.bit_cycles);
    const uint32_t irq = o.irq_save(o.ctx);
    const uint32_t start_us = o.us_now32(o.ctx);

    uint16_t t = o.cycles_now16(o.ctx);
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
        if (cfg.diag != nullptr && diag_latch::poll(*cfg.diag, o)) {
            const uint32_t finish_us = o.us_now32(o.ctx);
            o.irq_restore(o.ctx, irq);
            record_section(start_us, finish_us, window_us);
            if (k + 1u < nbits) {
                // Request incomplete: the TMC will not answer, so taking the
                // line here cannot collide.
                o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
            } else {
                // The last stop bit was sent; the request is complete and the
                // TMC will answer. Do not take the line: wait out the reply,
                // then restore idle high.
                idle_after_reply(o, cfg, tmc_uart_bits::kReplyBytes);
            }
            s_fail = (uint8_t)Fail::Diag;
            return false;
        }
    }

    // Hold the stop bit high during the reply delay, then release the pad.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    t += (uint16_t)(cfg.idle_bits * cfg.bit_cycles);
    o.wait_until16(o.ctx, t);
    o.gpio_drive(o.ctx, o.tmc_uart_pin, false, true);

    const tmc_uart_bits::SampleIo io = {nullptr, sample_at};

    bool ok = true;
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
            const uint32_t finish_us = o.us_now32(o.ctx);
            o.irq_restore(o.ctx, irq);
            record_section(start_us, finish_us, window_us);
            idle_after_reply(
                o, cfg,
                (uint8_t)(tmc_uart_bits::kReplyBytes - 1u - n));
            s_fail = (uint8_t)(diag_hit ? Fail::Diag : Fail::StopLow);
            s_fail_byte = n;
            return false;
        }
    }

    // All eight stops were high; the TMC is still driving its (high) postamble,
    // so taking the line now is safe.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    const uint32_t finish_us = o.us_now32(o.ctx);
    o.irq_restore(o.ctx, irq);
    record_section(start_us, finish_us, window_us);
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

}  // namespace tmc_wire
