#pragma once

#include <stdint.h>

#include "bench_core.h"
#include "fly_bsp.h"
#include "homing.h"

// The bench command effects, over the BSP and the shared modules. The console
// keeps only USB byte I/O, the parse and the printing; a parsed `home` line
// reaches homing::start here with the axis mask and the microsteps the caller
// read from the driver (doc/todo/hostgate-15).

namespace bench_ops {

// Start a home from the parsed line. `microsteps` is the driver's current
// value; the config geometry comes from `bench_core::home_config`. Stops
// playback and sine first, as the console always did.
bool homeStart(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl,
               const bench_core::HomeArg& arg, uint16_t microsteps);

// Cancel a home in flight.
void homeCancel(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl);

// Run the span sequence for the parsed `span run` line.
bool spanRun(uint8_t axis, uint16_t turns);

// Operational stop: cancel homing/span, stop playback/sine, then the axes.
void stopAll(const fly_bsp::Ops& ops, homing::Controller& homing_ctrl);
void stopAxis(const fly_bsp::Ops& ops, uint8_t axis);

}  // namespace bench_ops
