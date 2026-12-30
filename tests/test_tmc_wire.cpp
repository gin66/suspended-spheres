/* test_tmc_wire.cpp — the production wire engine (lib/tmc_wire) running on the
#include <stdio.h>
 * PC BSP. Virtual time: wait_until16 advances the simulation and the TMC line
 * events run in between; the code under test is frozen between deadlines. */

#include "assert.h"
#include "bsp_pc.h"
#include "diag_latch.h"
#include "test_list.h"
#include "tmc_uart_bits.h"
#include "tmc_wire.h"
#include "uart_sim.h"

#include <string.h>

namespace {

constexpr uint32_t kBit = uart_sim::kBit250k;
constexpr uint8_t kPreIdle = 12;
constexpr uint8_t kIdle = 3;      // release after the TMC takeover, before start

void make_reply(uint8_t reply[8]) {
    const uint8_t head[7] = {0x05, 0xFF, 0x6C, 0x53, 0x00, 0x00, 0x10};
    memcpy(reply, head, 7);
    reply[7] = tmc_uart_bits::crc8(reply, 7);
}

// The engine drives high for pre_idle, then sends the 4-byte request
// (40 bit times).
uint32_t request_end() {
    return (kPreIdle + 4u * 10u) * kBit;
}

uint32_t read_request(uint8_t req[4]) {
    return tmc_uart_bits::encode(0, 0x6C, 0, false, req);
}

}  // namespace

static int test_wire_read_reply(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    sim.advance_to_tmc_idle();
    ASSERT(memcmp(out, reply, 8) == 0);
    ASSERT(sim.line().collision_events() == 0);
    ASSERT(sim.read());              // RP holds high after the TMC releases
    ASSERT(sim.line().rp_level());
    bsp_pc::clear();
    return 0;
}

static int test_wire_diag_during_request(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    bsp_pc::bind(&sim);
    diag_latch::State diag;
    diag_latch::arm(diag, 0);
    bsp_pc::arm_diag((uint32_t)(kPreIdle + 20u) * kBit);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle, &diag};
    (void)tmc_wire::read_reply(req, len, cfg, out);
    sim.advance_to_tmc_idle();
    ASSERT(sim.line().collision_cycles() == 0);
    ASSERT(sim.read());
    bsp_pc::clear();
    return 0;
}

static int test_wire_diag_during_reply(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    const uint32_t end = request_end();
    sim.schedule_reply(end, reply, 8);

    bsp_pc::bind(&sim);
    diag_latch::State diag;
    diag_latch::arm(diag, 0);
    bsp_pc::arm_diag(end + 6u * kBit);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle, &diag};
    (void)tmc_wire::read_reply(req, len, cfg, out);
    sim.advance_to_tmc_idle();
    // DIAG is asynchronous; whether the read aborts is not the oracle. The
    // only failure is both drivers active with different levels, which the
    // line detects fatally, and the line must end idle high.
    ASSERT(sim.line().collision_cycles() == 0);
    ASSERT(sim.line().collision_events() == 0);
    ASSERT(sim.read());
    bsp_pc::clear();
    return 0;
}

static int test_wire_no_reply(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(!tmc_wire::read_reply(req, len, cfg, out));
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int test_wire_send(void) {
    uart_sim::Sim sim;
    sim.reset();
    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    tmc_wire::send(req, len, cfg);
    sim.advance_to_tmc_idle();
    ASSERT(sim.read());             // left driving high
    bsp_pc::clear();
    return 0;
}

static int test_wire_diag_sweep(void) {
    // Issue DIAG at every bit offset of the whole transaction: pre-idle,
    // request, reply delay and all eight reply bytes. The bus invariant must
    // hold wherever the asynchronous edge lands: no collision, and the line is
    // restored to idle high. This is the randomised-phase case the fixed
    // TW2/TW3 offsets do not cover.
    uint8_t reply[8];
    make_reply(reply);
    const uint32_t end = request_end();

    for (uint32_t bits = 0; bits < 160u; ++bits) {
        uart_sim::Sim sim;
        sim.reset();
        sim.configure_tmc(true, 24);
        // A request aborted before its last bit gets no reply. From the last
        // bit onward the request is complete and the TMC will answer.
        if (bits * kBit >= end) {
            sim.schedule_reply(end, reply, 8);
        }

        bsp_pc::bind(&sim);
        diag_latch::State diag;
        diag_latch::arm(diag, 0);
        bsp_pc::arm_diag(bits * kBit);
        uint8_t req[8];
        const uint32_t len = read_request(req);
        uint8_t out[8] = {};
        const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle, &diag};
        (void)tmc_wire::read_reply(req, len, cfg, out);
        sim.advance_to_tmc_idle();
        ASSERT(sim.line().collision_cycles() == 0);
        ASSERT(sim.line().collision_events() == 0);
        ASSERT(sim.read());
        bsp_pc::clear();
    }
    return 0;
}

static int test_wire_reply_stop_low(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.corrupt_reply_stop(2);  // framing error on the third reply byte
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(!tmc_wire::read_reply(req, len, cfg, out));
    sim.advance_to_tmc_idle();
    ASSERT(sim.line().collision_events() == 0);
    bsp_pc::clear();
    return 0;
}

static int reg_w1 = add_test("TW1", test_wire_read_reply);
static int reg_w2 = add_test("TW2", test_wire_diag_during_request);
static int reg_w3 = add_test("TW3", test_wire_diag_during_reply);
static int reg_w4 = add_test("TW4", test_wire_no_reply);
static int reg_w5 = add_test("TW5", test_wire_send);
static int reg_w6 = add_test("TW6", test_wire_reply_stop_low);
static int reg_w7 = add_test("TW7", test_wire_diag_sweep);

/* The TMC reply is clocked by its own oscillator, so its bit period differs
 * from the request by a few percent. Sweep a slower reply (reply bit =
 * request * num/den, num>den) and require a correct read. The stop sample must
 * tolerate the later stop bit; data bits stay within their window at these
 * offsets. */
static int test_wire_reply_baud_slow(void) {
    for (uint32_t num = 100; num <= 105; ++num) {
        uart_sim::Sim sim;
        uart_sim::TmcConfig tmc;
        tmc.reply_num = num;
        tmc.reply_den = 100;
        sim.reset(tmc);
        sim.configure_tmc(true, 24);
        uint8_t reply[8];
        make_reply(reply);
        sim.schedule_reply(request_end(), reply, 8);

        bsp_pc::bind(&sim);
        uint8_t req[8];
        const uint32_t len = read_request(req);
        uint8_t out[8] = {};
        const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
        const bool ok = tmc_wire::read_reply(req, len, cfg, out);
        sim.advance_to_tmc_idle();
        ASSERT(ok);
        ASSERT(memcmp(out, reply, 8) == 0);
        bsp_pc::clear();
    }
    return 0;
}

static int reg_w8 = add_test("TW8 reply baud slow", test_wire_reply_baud_slow);

/* A reply whose byte-1 start sits outside two bit-times but inside 64:
 * accepted. TW1-TW7 stay on-time, so they cannot pin the window. */
static int test_wire_byte1_late_start_accepted(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8, 16u);

    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    sim.advance_to_tmc_idle();
    ASSERT(memcmp(out, reply, 8) == 0);
    ASSERT(sim.line().collision_events() == 0);
    bsp_pc::clear();
    return 0;
}

/* The same waveform pushed past 64 bit-times: NoStart at byte 1. */
static int test_wire_byte1_too_late(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8, 70u);

    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(!tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(tmc_wire::fail_reason() == tmc_wire::Fail::NoStart);
    ASSERT(tmc_wire::fail_byte() == 1);
    bsp_pc::clear();
    return 0;
}

static int reg_w9 =
    add_test("TW9 reply byte-1 late start accepted",
             test_wire_byte1_late_start_accepted);
static int reg_w10 = add_test("TW10 reply byte-1 beyond window",
                            test_wire_byte1_too_late);

/* todo/24: the section timer stamps start right after irq_save and finish
 * right before irq_restore, so a clean transaction must land well inside the
 * protocol window and never count as an overrun. Window arithmetic: the 4-byte
 * request is 40 bit-times; kBit = 532 cycles at 133 MHz is exactly 4 us per
 * bit, so read_reply's window is (40 + 3 + 2 + 16 + 8*74) * 4 = 2612 us and
 * send's is (40 + 3 + 16) * 4 = 236 us. */
static int test_wire_section_timing_clean(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    tmc_wire::wire_timing_enable(true);  // the gate is off by default
    tmc_wire::timing_reset();
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    tmc_wire::Timing t = tmc_wire::timing();
    ASSERT(t.count == 1);
    ASSERT(t.window_us == 2612);
    ASSERT(t.over == 0);
    ASSERT(t.last_us > 0 && t.last_us <= t.window_us);
    ASSERT(t.max_us >= t.last_us);

    tmc_wire::send(req, len, cfg);
    t = tmc_wire::timing();
    ASSERT(t.count == 2);
    ASSERT(t.window_us == 236);  // the send section's own window
    ASSERT(t.over == 0);
    ASSERT(t.last_us > 0 && t.last_us <= t.window_us);
    ASSERT(t.max_us >= t.last_us);

    sim.advance_to_tmc_idle();
    ASSERT(memcmp(out, reply, 8) == 0);
    bsp_pc::clear();
    return 0;
}

/* A fixed wall stretch from outside the wire engine (modelled by bsp_pc's
 * wait stall: a flash fetch stall or a non-maskable exception) must push the
 * section past its protocol window and trip the overrun counter. The stall
 * only touches the us counters, so the transaction itself still succeeds —
 * exactly the hardware behaviour: a correct reply, measured longer. */
static int test_wire_section_timing_stall(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    tmc_wire::wire_timing_enable(true);  // the gate is off by default
    tmc_wire::timing_reset();
    bsp_pc::set_wait_stall(60);  // wall us added to every wait_until16
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    const tmc_wire::Timing t = tmc_wire::timing();
    ASSERT(t.count == 1);
    ASSERT(t.window_us == 2612);
    ASSERT(t.over >= 1);
    ASSERT(t.last_us > t.window_us);
    ASSERT(memcmp(out, reply, 8) == 0);  // the reply itself survived
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int reg_w11 =
    add_test("TW11 masked section timing: clean read+send",
             test_wire_section_timing_clean);
static int reg_w12 = add_test("TW12 masked section timing: stall over window",
                              test_wire_section_timing_stall);

/* --- todo/24: rich per-section recorder (phases, kind, spacing) -----------
 * The legacy Timing says a section ran long; these check the recorder that
 * says where the time went and how close consecutive transactions sit. The
 * virtual clock is exact (532 cycles/bit at 133 MHz = 4 us/bit), so phase
 * lower bounds are tight and the phases tile the section duration exactly. */

static void reset_recorders(void) {
    tmc_wire::wire_timing_enable(true);  // the gate is off by default; tests measure
    tmc_wire::timing_reset();
    tmc_wire::wire_timing_reset();
    tmc_wire::wire_timing_set_spacing_threshold(0);
}

static int test_wire_rich_read_phases(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    reset_recorders();
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(memcmp(out, reply, 8) == 0);

    const tmc_wire::WireTiming t = tmc_wire::wire_timing();
    const auto& rd = t.kind[(uint8_t)tmc_wire::SectionKind::Read];
    ASSERT(rd.count == 1);
    ASSERT(t.kind[(uint8_t)tmc_wire::SectionKind::Write].count == 0);
    ASSERT(t.outcome_count[(uint8_t)tmc_wire::Fail::None] == 1);
    ASSERT(t.armed_count == 0);
    // One section: min == max == sum.
    ASSERT(rd.min_us == rd.max_us && rd.max_us == rd.sum_us && rd.sum_us > 0);
    // The four phases tile the section exactly (telescoping boundaries).
    ASSERT(rd.tx_sum_us + rd.gap_sum_us + rd.replywait_sum_us + rd.rx_sum_us ==
           rd.sum_us);
    // 40 request bits, a 3-bit hold (kIdle); the reply samples 8 bytes whose
    // stops land at ~9.125 bits, so rx runs ~79 bits — floor it at 75.
    ASSERT(rd.tx_sum_us >= 40 * 4);
    ASSERT(rd.gap_sum_us >= 3 * 4);
    ASSERT(rd.rx_sum_us >= 75 * 4);
    ASSERT(t.spacing_count == 0);
    uint32_t hist_total = 0;
    for (uint32_t v : t.hist) hist_total += v;
    ASSERT(hist_total == 1);
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int test_wire_rich_write_section(void) {
    uart_sim::Sim sim;
    sim.reset();
    bsp_pc::bind(&sim);
    reset_recorders();
    uint8_t req[8];
    // An 8-byte write datagram: 80 request bits, no reply phase in the mask.
    const uint32_t len = tmc_uart_bits::encode(0, 0x6C, 0x12345678u, true, req);
    ASSERT(len == 8);
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    tmc_wire::send(req, len, cfg);

    const tmc_wire::WireTiming t = tmc_wire::wire_timing();
    const auto& wr = t.kind[(uint8_t)tmc_wire::SectionKind::Write];
    ASSERT(wr.count == 1);
    ASSERT(t.kind[(uint8_t)tmc_wire::SectionKind::Read].count == 0);
    ASSERT(t.outcome_count[(uint8_t)tmc_wire::Fail::None] == 1);
    ASSERT(wr.tx_sum_us >= 80 * 4);
    // A write has no gap/replywait/rx inside the mask.
    ASSERT(wr.gap_sum_us == 0 && wr.replywait_sum_us == 0 && wr.rx_sum_us == 0);
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int test_wire_rich_spacing(void) {
    uart_sim::Sim sim;
    sim.reset();
    // The responder decodes each request on the line and replies, so back-to-
    // back reads all succeed without manual (absolute-time) reply scheduling.
    sim.enable_tmc_responder(true);
    bsp_pc::bind(&sim);
    reset_recorders();
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};

    // Two back-to-back reads: the spacing is the previous finish to the next
    // start, dominated by the 12-bit pre-idle the next request drives first.
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));

    const tmc_wire::WireTiming t2 = tmc_wire::wire_timing();
    ASSERT(t2.spacing_count == 1);
    ASSERT(t2.spacing_min_us == t2.spacing_last_us);
    ASSERT(t2.spacing_min_us >= 12 * 4);  // at least the pre-idle
    ASSERT(t2.spacing_under_us == 0);     // no threshold set

    // A high floor flags the next spacing as too short.
    tmc_wire::wire_timing_set_spacing_threshold(100000);
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    const tmc_wire::WireTiming t3 = tmc_wire::wire_timing();
    ASSERT(t3.spacing_count == 2);
    ASSERT(t3.spacing_under_us == 1);
    tmc_wire::wire_timing_set_spacing_threshold(0);
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int test_wire_rich_nostart(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    bsp_pc::bind(&sim);
    reset_recorders();
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    // No reply scheduled: the engine waits out the byte-0 window and fails.
    ASSERT(!tmc_wire::read_reply(req, len, cfg, out));

    const tmc_wire::WireTiming t = tmc_wire::wire_timing();
    ASSERT(t.outcome_count[(uint8_t)tmc_wire::Fail::NoStart] == 1);
    const auto& rd = t.kind[(uint8_t)tmc_wire::SectionKind::Read];
    ASSERT(rd.count == 1);
    ASSERT(rd.tx_sum_us >= 40 * 4);   // the request went out
    ASSERT(rd.replywait_sum_us > 0);  // and the wait was measured
    ASSERT(rd.rx_sum_us == 0);        // no reply start ever found
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int test_wire_rich_armed(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    uint8_t reply[8];
    make_reply(reply);
    sim.schedule_reply(request_end(), reply, 8);

    bsp_pc::bind(&sim);
    reset_recorders();
    diag_latch::State diag;
    diag_latch::arm(diag, 0);  // armed, but no edge scheduled: a clean read
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle, &diag};
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));

    const tmc_wire::WireTiming t = tmc_wire::wire_timing();
    ASSERT(t.armed_count == 1);
    ASSERT(t.outcome_count[(uint8_t)tmc_wire::Fail::None] == 1);
    ASSERT(t.kind[(uint8_t)tmc_wire::SectionKind::Read].count == 1);
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

/* The recorder gate (todo/24 close-out): off by default so a production image
 * runs clean. With the gate down a read still works but records nothing; the
 * bench console (`wiretime on`) raises it. */
static int test_wire_rich_gate(void) {
    uart_sim::Sim sim;
    sim.reset();
    // The responder answers every read, so the gate can be toggled between reads.
    sim.enable_tmc_responder(true);
    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};

    // Gate down (the production default): the read works but records nothing.
    tmc_wire::wire_timing_enable(false);
    tmc_wire::timing_reset();
    tmc_wire::wire_timing_reset();
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(!tmc_wire::wire_timing_enabled());
    ASSERT(tmc_wire::timing().count == 0);
    ASSERT(tmc_wire::wire_timing()
               .kind[(uint8_t)tmc_wire::SectionKind::Read].count == 0);

    // Gate up: the same read is recorded.
    tmc_wire::wire_timing_enable(true);
    tmc_wire::timing_reset();
    tmc_wire::wire_timing_reset();
    ASSERT(tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(tmc_wire::timing().count == 1);
    ASSERT(tmc_wire::wire_timing()
               .kind[(uint8_t)tmc_wire::SectionKind::Read].count == 1);
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

/* Handover verification: the TMC is not answering (e.g. it rejected the
 * request on CRC). After the RP releases the pad, pad capacitance keeps the
 * line high briefly before the pull-down takes it low. The old reader
 * false-locked that falling gap level as a reply start and reported StopLow.
 * The contract: release only into the expected TMC answer; sample the line a
 * short settle later; a low line means timing wrong / TMC not answering and
 * must be NoStart (never a StopLow framing error). */
static int test_wire_release_low_is_nostart(void) {
    uart_sim::Sim sim;
    sim.reset();
    sim.configure_tmc(true, 24);
    sim.set_release_high_cycles(kBit / 2);  // pad capacitance hold after release
    // No reply scheduled: the TMC rejected the request / is not answering.
    bsp_pc::bind(&sim);
    uint8_t req[8];
    const uint32_t len = read_request(req);
    uint8_t out[8] = {};
    const tmc_wire::Config cfg = {kBit, kIdle, kPreIdle};
    ASSERT(!tmc_wire::read_reply(req, len, cfg, out));
    ASSERT(tmc_wire::fail_reason() == tmc_wire::Fail::NoStart);
    ASSERT(tmc_wire::fail_byte() == 0);
    ASSERT(sim.read());              // line restored idle high
    ASSERT(sim.line().rp_level());
    sim.advance_to_tmc_idle();
    bsp_pc::clear();
    return 0;
}

static int reg_w19 =
    add_test("TW19 release low = TMC not answering (NoStart, not StopLow)",
             test_wire_release_low_is_nostart);

static int reg_w13 = add_test(
    "TW13 rich recorder: read phases tile the section",
    test_wire_rich_read_phases);
static int reg_w14 = add_test("TW14 rich recorder: write section",
                              test_wire_rich_write_section);
static int reg_w15 = add_test("TW15 rich recorder: inter-request spacing",
                              test_wire_rich_spacing);
static int reg_w16 = add_test("TW16 rich recorder: nostart outcome",
                              test_wire_rich_nostart);
static int reg_w17 = add_test("TW17 rich recorder: armed tagging",
                              test_wire_rich_armed);
static int reg_w18 = add_test("TW18 rich recorder: gate off by default",
                              test_wire_rich_gate);
