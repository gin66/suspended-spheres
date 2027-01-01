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
// authored; the mapping of each segment into physical millimetres is decided
// by the reported take extent (FR-MOT-017, todo/41): a take that fits L_min
// plays its authored millimetres, a larger take is scaled down, speeds
// included, so its maximum lands on L_min.  Without a reported extent the
// legacy nominal-2000 mm mapping (T + HBP * L_min / 2000 mm) applies.
void set_geometry(uint16_t top_margin_0p1mm, uint16_t l_min_0p1mm);

// The take's true extent from the panel (PARAM/TAKE): the largest authored
// position the loaded take reaches, in wire-scale micrometres.  0 clears it
// (no extent reported).  begin() clears it, like the geometry.
void set_take_extent(uint32_t take_max_um);

// True when the node's position map assigns this motor to the board.  The
// node loop reads it for the FR-MOT-017 show gate: a run is refused when any
// motor it would move has no stored range.
bool motor_assigned(uint8_t motor);

// Called from the main loop: emits at most a few 2 ms chunks when due.
void poll();

// Operational stop: cancel the timeline and stop the four axes.
void stop();

bool active();
uint8_t fault_flags();
uint8_t buffer_depth();
uint8_t last_seq();

// Site of the latched fault: 0 none, 1 sync, 2 motion ring, 3 tick, 4 chunk.
// fail_node_flags is the show-node fault word at that site. fail_pending is
// the per-motor ring count at that site.
uint8_t fail_where();
uint8_t fail_node_flags();
uint16_t fail_pending(uint8_t motor);
// moveTimed result for a chunk rejection (where=4). 0 otherwise.
int fail_code();
uint8_t fail_axis();
int16_t fail_steps();
uint16_t fail_ticks();

}  // namespace playback
