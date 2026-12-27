/* main_gaplog.cpp - bench-only gap-recorder firmware (todo/24).
 *
 * Test build WITHOUT FastAccelStepper: the production build hands all four
 * PIO0 state machines to the steppers, so the gap recorder has no PIO left.
 * This entry point never starts the steppers, leaving PIO0 free for the
 * wire sampler on GPIO9. It also skips CAN, fly_loop, homing and the status
 * LED: the minimal boot is console + production TMC bring-up + recorder, so
 * the chips sit in the production electrical state and the bus carries
 * nothing but the measured transaction.
 *
 * The TMC bring-up is tmc2209::begin() - the same production path - so the
 * GCONF/SLAVECONF state the `gaplog` command measures is the field state.
 *
 * Build:  pio run -d rp2040 -e fly_micro4_gaplog
 * Flash only per the version discipline (tag first); this env is bench-only.
 */

#include <Arduino.h>

#include "bench_console.h"
#include "fly_log.h"
#include "fly_node.h"
#include "gap_recorder.h"
#include "homing_ctrl.h"
#include "tmc2209.h"
#include "tmc_log.h"

// The bench console and the span/sine BSP fillers reference the one homing
// policy instance; this build never initialises or drives homing, the
// instance just exists so the shared console links.
homing::Controller homing_ctrl;

namespace {

void tmc_log_line(const char* text) { fly_log("%s", text); }

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(100);
    fly_log("gaplog boot: serial\n");
    bench_console::begin();
    fly_log("gaplog boot: console\n");
    gap_recorder::begin();
    tmc2209::set_log_sink(tmc_log_line);
    // The same boot retry as the node: a lost write-verification frame at
    // power-on must not leave the bring-up half done before a measurement.
    uint8_t tmc_ready = tmc2209::begin();
    for (uint8_t attempt = 1; fly_node::tmc_boot_retry(attempt, tmc_ready);
         ++attempt) {
        fly_log("TMC init incomplete (ready=0x%02X); retry %u\n",
                (unsigned)tmc_ready, (unsigned)attempt);
        delay(fly_node::kTmcBootRetryMs);
        tmc_ready = tmc2209::begin();
    }
    fly_log("gaplog boot: tmc ready=0x%02X\n", (unsigned)tmc_ready);
    fly_log("gaplog: gaplog [axis] [gap_ms] [reg] records one read\n");
}

void loop() {
    bench_console::poll();
    delay(1);
}