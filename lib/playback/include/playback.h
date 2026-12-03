#pragma once

#include <stdint.h>

#include "motion_core.h"

// Node show playback. The module owns its `show_node_t`, the rolling-tag miss
// report and the fault latch; it drives the hardware through `playback_bsp`.
//
// No Arduino, no Pico SDK, no FastAccelStepper here.

namespace playback {

void begin();

// Type-2 sync and type-0 motion from the master. on_motion ignores frames for
// positions this board does not drive.
void on_sync(const mc_sync_t& sync);
void on_motion(int field, uint8_t tag, const mc_segment_t& seg);

// PARAM/POSMAP is applied in the CAN path for the RX filter. The show engine
// keeps its own copy and must receive the same map.
void set_posmap(const mc_posmap_t& map);

// Global geometry from the panel (PARAM/GEOMETRY).  The HBP values stay as
// authored; the node maps each segment into T + HBP * L_min / 2000 mm before
// buffering it.
void set_geometry(uint16_t top_margin_0p1mm, uint16_t l_min_0p1mm);

// Called from the main loop: emits at most a few 2 ms chunks when due.
void poll();

// Operational stop: cancel the timeline and stop the four axes.
void stop();

bool active();
uint8_t fault_flags();
uint8_t buffer_depth();
uint8_t last_seq();

}  // namespace playback
