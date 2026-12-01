#pragma once

#include <stdint.h>

// Pure bit-level helpers for the TMC2209 single-wire UART. Nothing here
// touches hardware, so the same code is compiled for the RP2040 and for the
// host tests. Timing and framing follow doc/motion_streaming_whitepaper.md
// §5.6: 0x05 sync, 8N1, CRC8 polynomial 0x07, 8-byte reply.

namespace tmc_uart_bits {

constexpr uint32_t kReplyBytes = 8;
constexpr uint8_t kSync = 0x05;
constexpr uint8_t kMasterAddress = 0xFF;

// CRC8 over `len` bytes, TMC polynomial 0x07, initial value 0.
uint8_t crc8(const uint8_t* data, uint32_t len);

// Build a datagram in `out`, which must hold kReplyBytes bytes. A read
// request is four bytes (sync, address, register, CRC); a write request is
// eight bytes (sync, address, register|0x80, four data bytes, CRC). Returns
// the number of bytes to transmit.
uint32_t encode(uint8_t address, uint8_t reg, uint32_t value, bool write,
                uint8_t out[kReplyBytes]);

// Packed capture access: sample `index` is bit (index & 7) of
// samples[index >> 3]. Used by the bench `line` dump only.
bool level(const uint8_t* samples, uint32_t index);

// One timing sample: wait until the 16-bit cycle deadline, then return the
// line level. The firmware implements it with wait_until_cycles16 + GPIO; the
// host harness implements it with the timing/TMC/line simulation.
struct SampleIo {
    void* ctx;
    bool (*at)(void* ctx, uint16_t deadline);
};

// Read one 8N1 byte from a captured start edge. One sample per bit:
//   - data bit k (0..7) at (k + 1.5) bit periods after the falling edge,
//   - stop bit at 9 bits + 10 % (so ~90 % of the stop bit stays free).
// The eight levels are shifted LSB-first straight into the byte. Returns the
// stop-bit level; the byte is still written when the stop is low.
//
// Inline on purpose: bb_tx_read runs with interrupts masked and must stay in
// RAM, so the per-byte schedule must inline there rather than be fetched from
// flash.
inline bool read_byte_8n1(const SampleIo& io, uint16_t start,
                          uint32_t bit_cycles, uint8_t* value) {
    uint8_t v = 0;
    // First data centre at start + 1.5 bits; every next one is one bit later.
    // Shifts and adds only: no multiplies, no divide.
    uint16_t deadline =
        (uint16_t)(start + bit_cycles + (bit_cycles >> 1));
    for (uint32_t k = 0; k < 8; ++k) {
        if (io.at(io.ctx, deadline)) {
            v |= (uint8_t)(1u << k);
        }
        deadline = (uint16_t)(deadline + bit_cycles);
    }
    // Stop bit at 9 bits + 1/8 bit. The reply clock is the TMC's own
    // oscillator; with a slower reply the stop bit starts later, so a low
    // first sample can still be the tail of the last data bit. Resample
    // further into the stop (up to ~9.45 bit) and accept any high. A real
    // framing error is still caught by the CRC over the eight bytes.
    uint16_t stop =
        (uint16_t)(start + (uint16_t)((bit_cycles << 3) + bit_cycles +
                                      (bit_cycles >> 3)));
    bool stop_high = io.at(io.ctx, stop);
    for (uint8_t k = 0; k < 3 && !stop_high; ++k) {
        stop = (uint16_t)(stop + (bit_cycles / 9));
        stop_high = io.at(io.ctx, stop);
    }
    if (value != nullptr) {
        *value = v;
    }
    return stop_high;

}

}  // namespace tmc_uart_bits
