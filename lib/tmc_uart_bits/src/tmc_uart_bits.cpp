#include "tmc_uart_bits.h"

namespace tmc_uart_bits {

uint8_t crc8(const uint8_t* data, uint32_t len) {
    uint8_t crc = 0;
    for (uint32_t n = 0; n < len; ++n) {
        uint8_t byte = data[n];
        for (uint32_t bit = 0; bit < 8; ++bit) {
            if (((crc >> 7) ^ (byte & 0x01u)) != 0) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            byte >>= 1;
        }
    }
    return crc;
}

uint32_t encode(uint8_t address, uint8_t reg, uint32_t value, bool write,
                uint8_t out[kReplyBytes]) {
    out[0] = kSync;
    out[1] = address;
    out[2] = write ? (uint8_t)(reg | 0x80u) : reg;
    if (!write) {
        out[3] = crc8(out, 3);
        return 4;
    }
    out[3] = (uint8_t)(value >> 24);
    out[4] = (uint8_t)(value >> 16);
    out[5] = (uint8_t)(value >> 8);
    out[6] = (uint8_t)value;
    out[7] = crc8(out, 7);
    return kReplyBytes;
}

bool level(const uint8_t* samples, uint32_t index) {
    return ((samples[index >> 3] >> (index & 7u)) & 1u) != 0;
}

}  // namespace tmc_uart_bits
