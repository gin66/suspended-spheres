/* test_tmc_uart_bits.cpp — CRC/encode and the production per-bit 8N1 reader.
 * read_byte_8n1 samples one level per bit at the bit centre and shifts it
 * straight into the byte; the stop is sampled at 10 %. */

#include "assert.h"
#include "test_list.h"
#include "tmc_uart_bits.h"

namespace {

struct Painted {
    uint8_t byte;
    uint16_t start;
    uint32_t bit;
    bool stop;
};

bool painted_at(void* ctx, uint16_t deadline) {
    const Painted* p = static_cast<const Painted*>(ctx);
    const uint32_t t = (uint16_t)(deadline - p->start);
    if (t < p->bit) {
        return false;                      // start bit
    }
    if (t < 9u * p->bit) {
        const uint32_t k = (t - p->bit) / p->bit;
        return ((p->byte >> k) & 1u) != 0;
    }
    return p->stop;
}

}  // namespace

static int test_crc_and_encode(void) {
    uint8_t request[8];

    ASSERT(tmc_uart_bits::encode(0, 0x00, 0, false, request) == 4);
    ASSERT(request[0] == 0x05 && request[1] == 0x00 && request[2] == 0x00);
    ASSERT(request[3] == 0x48);   /* crc8(05 00 00) */

    ASSERT(tmc_uart_bits::encode(1, 0x00, 0, false, request) == 4);
    ASSERT(request[3] == 0xFE);   /* crc8(05 01 00) */

    ASSERT(tmc_uart_bits::encode(0, 0x03, 0x0200, true, request) == 8);
    ASSERT(request[0] == 0x05 && request[1] == 0x00);
    ASSERT(request[2] == 0x83);   /* SLAVECONF | write */
    ASSERT(request[3] == 0x00 && request[4] == 0x00);
    ASSERT(request[5] == 0x02 && request[6] == 0x00);
    ASSERT(request[7] == tmc_uart_bits::crc8(request, 7));
    return 0;
}

static int test_level_packing(void) {
    const uint8_t samples[2] = {0x01, 0x80};
    ASSERT(tmc_uart_bits::level(samples, 0));
    ASSERT(!tmc_uart_bits::level(samples, 1));
    ASSERT(tmc_uart_bits::level(samples, 15));
    return 0;
}

static int test_read_byte_centres(void) {
    const uint32_t bit = 532;              // 4 us at 133 MHz
    Painted p = {0xA5, 1000, bit, true};
    const tmc_uart_bits::SampleIo io = {&p, painted_at};
    for (uint8_t value = 0; value < 255; value += 17) {
        p.byte = value;
        uint8_t out = 0;
        ASSERT(tmc_uart_bits::read_byte_8n1(io, p.start, bit, &out));
        ASSERT(out == value);
    }
    return 0;
}

static int test_read_byte_low_stop(void) {
    const uint32_t bit = 532;
    Painted p = {0x5A, 1000, bit, false};
    const tmc_uart_bits::SampleIo io = {&p, painted_at};
    uint8_t out = 0;
    ASSERT(!tmc_uart_bits::read_byte_8n1(io, p.start, bit, &out));
    ASSERT(out == 0x5A);
    return 0;
}

static int test_read_byte_null_out(void) {
    const uint32_t bit = 400;
    Painted p = {0x00, 100, bit, true};
    const tmc_uart_bits::SampleIo io = {&p, painted_at};
    ASSERT(tmc_uart_bits::read_byte_8n1(io, p.start, bit, nullptr));
    return 0;
}

static int reg_tb1 = add_test("TB1", test_crc_and_encode);
static int reg_tb2 = add_test("TB2", test_level_packing);
static int reg_tb3 = add_test("TB3", test_read_byte_centres);
static int reg_tb4 = add_test("TB4", test_read_byte_low_stop);
static int reg_tb5 = add_test("TB5", test_read_byte_null_out);
