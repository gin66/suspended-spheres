#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bsp.h"
#include "diag_latch.h"
#include "tmc_uart_bits.h"

// The TMC2209 single-wire wire engine: build the request, drive the line,
// wait for the start edge, sample one level per bit, poll DIAG and collect
// the eight reply bytes.
//
// It reaches the hardware only through bsp::ops(), so this file compiles and
// runs unchanged on the RP2040 and on the PC virtual-time BSP. On the RP2040
// every function is placed in RAM (BSP_RAM): wait_until16 can hold the CPU for
// a whole bit, so a flash fetch would slip the sample grid.

namespace tmc_wire {

// Start-edge search windows, in bit-times. Both bytes are searched over
// 64 bit-times: the bench rejected a two-bit later-byte search (0c2c65c),
// and a later byte is still contiguous, so a distant edge inside 64 bit-times
// is accepted on purpose.
constexpr uint16_t kByte0StartWindowBits = 64;
constexpr uint16_t kLaterByteStartWindowBits = 64;

// Start the wait for a low start edge: byte 0 sees require_high=true, later
// bytes false (the previous stop bit provides the high). Returns true and
// sets *start to the 16-bit cycle of the falling edge.
bool wait_start(uint16_t bit_cycles, uint16_t max_steps, bool require_high,
                uint16_t* start);

struct Config {
    uint16_t bit_cycles;      // one bit, in clk_sys cycles
    uint8_t idle_bits = 4;    // driven high after the request stop bit
    uint8_t pre_idle_bits = 12;
    // Caller-owned DIAG latch, polled once per bit; nullptr does not poll.
    diag_latch::State* diag = nullptr;
    // SLAVECONF SENDDELAY register value (0..15). The TMC2209 datasheet maps
    // it to a reply delay of (sd|1)*8 bit times, so the byte-0 start window is
    // derived from it rather than guessed.
    uint8_t send_delay = 2;
};

// Start/data/stop bits for `len` bytes, no trailing idle.
size_t build_bits(const uint8_t* data, size_t len, uint8_t* out);

// Send a request and read the 8-byte reply. Returns true when eight bytes were
// read with high stops and no DIAG edge. `reply` is written on success only.
bool read_reply(const uint8_t* request, size_t len, const Config& cfg,
                uint8_t reply[tmc_uart_bits::kReplyBytes]);

// Send a write-only datagram.
void send(const uint8_t* data, size_t len, const Config& cfg);

// todo/24: duration of the interrupt-masked bit-bang sections, in us. Every
// read_reply()/send() stamps `start` right after irq_save and `finish` right
// before irq_restore — the delta is the masked bit-bang alone, never the ISRs
// that run after the re-enable. `window_us` is the protocol worst case of the
// most recent section (the engine's own bounds: TX bits + idle + one start
// window + sample bits per reply byte + slack); `over` counts sections that
// exceeded it. A section longer than its window is not protocol: something
// outside the wire engine stretched it (a flash fetch stall, a non-maskable
// exception, clock modulation) — the signal todo/24 hunts for.
struct Timing {
    uint32_t count;
    uint32_t last_us;
    uint32_t max_us;
    uint32_t window_us;  // window of the most recent section
    uint32_t over;       // sections whose duration exceeded their window
};
Timing timing();
void timing_reset();

// --- todo/24: per-section phase timing, kind/outcome tagging and the
// inter-request spacing ----------------------------------------------
// The masked-section duration above says *that* a section ran long; these say
// *where* the time went and *how close* consecutive transactions sit. Two
// questions the production workload raises (SG reads and occasional SG writes
// time differently from plain reads) need the phase split and the per-kind
// split; the spacing question ("is the next request starting too soon after
// the previous one?") needs the gap between the previous section's finish and
// this section's start, with a floor below which a spacing is flagged.
//
// Kind is structural: a read_reply() section is Read, a send() section is
// Write. Armed-ness is read from the DIAG latch at section entry (watch >= 0)
// and recorded separately, because bb_tx_read always passes the latch and the
// engine cannot otherwise tell an armed (StallGuard) read from a plain one.
//
// All bookkeeping runs after irq_restore; the stamps inside the mask are
// plain us_now32 reads. Spacings are u32 µs deltas, so they survive the
// counter wrap as long as the true spacing is under ~4295 s.
enum class SectionKind : uint8_t { Read = 0, Write = 1, Count = 2 };

struct WireTiming {
    struct KindStats {
        uint32_t count;
        uint32_t min_us;   // masked section duration
        uint32_t max_us;
        uint32_t sum_us;   // mean = sum/count; wraps only after 4295 s of bus
        // Phase extremes and means of the masked section, µs. tx = request
        // bits; gap = the driven-high hold after the stop bit; replywait =
        // release until the reply's first start edge; rx = reply sampling.
        // A phase that did not run in a section contributes 0 to sum and max.
        uint32_t tx_max_us, tx_sum_us;
        uint32_t gap_max_us, gap_sum_us;
        uint32_t replywait_max_us, replywait_sum_us;
        uint32_t rx_max_us, rx_sum_us;
    };
    KindStats kind[(uint8_t)SectionKind::Count];

    uint32_t armed_count;        // sections entered with the DIAG latch armed
    uint32_t outcome_count[4];   // [None, NoStart, StopLow, Diag]

    // Inter-request spacing: previous section finish -> this section start.
    uint32_t spacing_count;
    uint32_t spacing_min_us;
    uint32_t spacing_last_us;
    uint32_t spacing_threshold_us;  // 0 disables the flag
    uint32_t spacing_under_us;      // spacings below the threshold

    // Histogram of masked section durations, log2 buckets: hist[i] counts
    // sections in [2^i, 2^(i+1)) µs; i == 23 saturates.
    uint32_t hist[24];
};

WireTiming wire_timing();
void wire_timing_reset();
// Set (or clear, us == 0) the spacing floor below which a spacing is counted
// as a violation. Kept across wire_timing_reset().
void wire_timing_set_spacing_threshold(uint32_t us);

// The recorder gate (todo/24 close-out). Off by default so a production image
// runs without the instrumentation: with the gate down read_reply()/send() take
// no timestamps and record nothing. The bench console raises it over serial
// (`wiretime on`); the state is a setting and survives wire_timing_reset().
void wire_timing_enable(bool on);
bool wire_timing_enabled();

// Why the last read_reply() failed (None on success). fail_byte() is the
// reply byte index at which a NoStart or StopLow was seen.
enum class Fail : uint8_t {
    None = 0,
    NoStart = 1,
    StopLow = 2,
    Diag = 3,
};
Fail fail_reason();
uint8_t fail_byte();

}  // namespace tmc_wire
