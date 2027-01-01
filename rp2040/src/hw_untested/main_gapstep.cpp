/* main_gapstep.cpp - bench-only UART capture while one stepper runs.
 *
 * CAN stays off, so PIO1 is free and can2040 is not on core 1. FastAccelStepper
 * is started first and claims PIO0. The gap recorder then takes the next free
 * state machine, which is on PIO1, and samples GPIO9. fly_loop, homing and the
 * status LED stay off: the only UART traffic is the bench console, so a
 * host round-robin is the whole bus.
 *
 * Build: pio run -d rp2040 -e fly_micro4_gapstep
 * Bench-only. Flash only for a supervised thermal capture.
 */

#include <Arduino.h>

#include "bench_console.h"
#include "board_pins.h"
#include "fly_log.h"
#include "fly_node.h"
#include "gap_recorder.h"
#include "homing_ctrl.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "tmc_log.h"

// The bench console references this instance. This image never drives homing.
homing::Controller homing_ctrl;

namespace {

void tmc_log_line(const char* text) { fly_log("%s", text); }

}  // namespace

void setup() {
    Serial.begin(115200);
    // Prints issued before the host opens the CDC port are dropped. Wait so
    // a host that reconnects after USB enumeration still sees the PIO line.
    delay(1500);
    fly_log("gapstep boot: serial\n");
    bench_console::begin();
    fly_log("gapstep boot: console\n");

    // Steppers claim PIO0. The recorder must run after that.
    stepper_axes::begin();
    uint8_t axes_configured = 0;
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        if (stepper_axes::axis(i) != nullptr) {
            axes_configured++;
        }
    }
    fly_log("gapstep boot: stepper axes=%u\n", (unsigned)axes_configured);

    gap_recorder::begin();
    tmc2209::set_log_sink(tmc_log_line);
    uint8_t tmc_ready = tmc2209::begin();
    for (uint8_t attempt = 1; fly_node::tmc_boot_retry(attempt, tmc_ready);
         ++attempt) {
        fly_log("TMC init incomplete (ready=0x%02X); retry %u\n",
                (unsigned)tmc_ready, (unsigned)attempt);
        delay(fly_node::kTmcBootRetryMs);
        tmc_ready = tmc2209::begin();
    }
    fly_log("gapstep boot: tmc ready=0x%02X\n", (unsigned)tmc_ready);
    fly_log("gapstep: outputs stay off until enable <axis> 1\n");
}

void loop() {
    bench_console::poll();
    delay(1);
}
