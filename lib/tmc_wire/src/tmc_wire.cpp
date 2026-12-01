#include "tmc_wire.h"

namespace tmc_wire {

namespace {

bool BSP_RAM(sample_at)(void*, uint16_t deadline) {
    const bsp::Ops& o = bsp::ops();
    o.wait_until16(o.ctx, deadline);
    return o.gpio_read(o.ctx, o.tmc_uart_pin);
}

// Poll for a falling start edge one quarter bit at a time. Covers a 64-bit
// gap. The returned cycle is the poll where the line was first low.
bool BSP_RAM(wait_start)(uint16_t bit_cycles, uint16_t* start) {
    const bsp::Ops& o = bsp::ops();
    const uint16_t step = (uint16_t)(bit_cycles >> 2);
    uint16_t t = o.cycles_now16(o.ctx);
    bool prev = o.gpio_read(o.ctx, o.tmc_uart_pin);
    for (uint32_t i = 0; i < 64u * 4u; ++i) {
        t += step;
        o.wait_until16(o.ctx, t);
        const bool level = o.gpio_read(o.ctx, o.tmc_uart_pin);
        if (prev && !level) {
            *start = t;
            return true;
        }
        prev = level;
    }
    return false;
}

}  // namespace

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
    const uint32_t irq = o.irq_save(o.ctx);
    uint16_t t = o.cycles_now16(o.ctx);
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
    }
    o.irq_restore(o.ctx, irq);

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
    const bsp::Ops& o = bsp::ops();
    uint8_t bits[8 * 10];
    const size_t nbits = build_bits(request, len, bits);

    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    o.wait_until16(o.ctx,
                   (uint16_t)(o.cycles_now16(o.ctx) +
                              (uint16_t)(cfg.pre_idle_bits * cfg.bit_cycles)));
    const uint32_t irq = o.irq_save(o.ctx);

    uint16_t t = o.cycles_now16(o.ctx);
    for (size_t k = 0; k < nbits; ++k) {
        o.gpio_drive(o.ctx, o.tmc_uart_pin, true, bits[k] != 0);
        t += cfg.bit_cycles;
        o.wait_until16(o.ctx, t);
        if (cfg.diag != nullptr && diag_latch::poll(*cfg.diag, o)) {
            o.irq_restore(o.ctx, irq);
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
        if (!wait_start(cfg.bit_cycles, &start)) {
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
        if ((cfg.diag != nullptr && diag_latch::poll(*cfg.diag, o)) ||
            !stop_high) {
            o.irq_restore(o.ctx, irq);
            idle_after_reply(
                o, cfg,
                (uint8_t)(tmc_uart_bits::kReplyBytes - 1u - n));
            return false;
        }
    }

    // All eight stops were high; the TMC is still driving its (high) postamble,
    // so taking the line now is safe.
    o.gpio_drive(o.ctx, o.tmc_uart_pin, true, true);
    o.irq_restore(o.ctx, irq);
    return ok;
}

}  // namespace tmc_wire
