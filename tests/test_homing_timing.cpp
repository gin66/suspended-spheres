/* test_homing_timing.cpp — StopWait/Search policy busy-fraction budget.
 *
 * This is a spreadsheet of the policy's busy fraction: the measured TMC
 * transaction costs against the call cadence of the StopWait and Search
 * policies. It is not a measurement of homing.cpp, which is not exercised
 * here. A policy that hammers the single-wire UART shows up on the host
 * instead of on the bench.
 *
 * Costs (timeuart, v0.1.20):
 *   SG_RESULT read (one attempt)  ~650 us
 *   refresh() (six registers)     ~3700 us
 *   one verified write (3 IFCNT)  ~5850 us
 *   non-UART loop overhead        ~1000 us
 */

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

#include <stdio.h>

namespace {

constexpr uint64_t kSgReadUs = 650;
constexpr uint64_t kRefreshUs = 3700;
constexpr uint64_t kVerifyWriteUs = 5850;
constexpr uint64_t kLoopUs = 1000;
constexpr uint64_t kSecondUs = 1000000;

// Current StopWait policy: refresh() on every poll for the 10 s settle.
double stopwait_busy_every_poll(void) {
    const uint64_t loop_us = kLoopUs + kRefreshUs;
    const uint64_t loops = 10ull * kSecondUs / loop_us;
    const uint64_t busy = loops * kRefreshUs;
    return 100.0 * (double)busy / (10.0 * (double)kSecondUs);
}

double stopwait_loop_hz_every_poll(void) {
    return (double)kSecondUs / (double)(kLoopUs + kRefreshUs);
}

// Fixed StopWait policy: one status read on entry.
double stopwait_busy_once(void) {
    return 100.0 * (double)kSgReadUs / (10.0 * (double)kSecondUs);
}

// Current Search policy when a threshold write keeps failing verification:
// every 10 ms roll retries the write, plus the 20 ms SG sample.
double storm_busy_retry_every_roll(void) {
    const uint64_t rolls = 10ull * kSecondUs / 10000ull;   // one per 10 ms
    const uint64_t samples = 10ull * kSecondUs / 20000ull; // one per 20 ms
    const uint64_t busy = rolls * kVerifyWriteUs + samples * kSgReadUs;
    return 100.0 * (double)busy / (10.0 * (double)kSecondUs);
}

// Fixed Search policy: one write attempt, then a 1 s backoff (homing_core
// gate), plus the 20 ms SG sample.
struct Gate {
    homing_core::SgWriteGate gate;
    uint64_t writes = 0;
    uint64_t busy_us = 0;
};

double storm_busy_gated(Gate* out) {
    Gate g{};
    const uint64_t samples = 10ull * kSecondUs / 20000ull;
    for (uint64_t t_ms = 0; t_ms < 10000; t_ms += 10) {
        if (homing_core::sg_write_allowed(g.gate, (uint32_t)t_ms)) {
            // Attempt fails verification (read-failure noise).
            homing_core::sg_write_record(&g.gate, false, (uint32_t)t_ms);
            ++g.writes;
            g.busy_us += kVerifyWriteUs;
        }
    }
    g.busy_us += samples * kSgReadUs;
    if (out != nullptr) *out = g;
    return 100.0 * (double)g.busy_us / (10.0 * (double)kSecondUs);
}

}  // namespace

static int test_timing_reveal(void) {
    const double cur_stop = stopwait_busy_every_poll();
    const double cur_hz = stopwait_loop_hz_every_poll();
    const double cur_storm = storm_busy_retry_every_roll();
    const double fix_stop = stopwait_busy_once();
    Gate g{};
    const double fix_storm = storm_busy_gated(&g);

    printf("  timing: StopWait refresh-every-poll busy=%.1f%% loop=%.0fHz\n",
           cur_stop, cur_hz);
    printf("  timing: Search write-retry-every-roll busy=%.1f%%\n", cur_storm);
    printf("  timing: fixed StopWait busy=%.2f%%, Search busy=%.2f%% "
           "writes=%llu\n",
           fix_stop, fix_storm, (unsigned long long)g.writes);

    // The bug this test exists to expose.
    ASSERT(cur_stop > 70.0);
    ASSERT(cur_hz < 300.0);
    ASSERT(cur_storm > 50.0);

    // The target the fixed policy must meet.
    ASSERT(fix_stop < 1.0);
    ASSERT(fix_storm < 10.0);
    ASSERT(g.writes <= 10);   // one per backoff second over 10 s
    return 0;
}

static int reg_timing = add_test("POLICY BUSY %", test_timing_reveal);
