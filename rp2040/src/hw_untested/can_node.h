#pragma once

#include <stdint.h>

#include "can_core.h"
#include "motion_core.h"

namespace can_node {

// Standard 11-bit identifier layout from doc/Fly_Micro4_addressing.md:
//   bit 10 = 1 motion:  [9:3] field  [2:0] window
//   bit 10 = 0 control: [9:6] type   [5:1] board
// Decode and encode with motion_core (mc_id_field/mc_id_type/mc_id_window/
// mc_id_make); the frame type constants are MC_TYPE_*.

struct Frame {
    uint16_t id;
    uint8_t dlc;
    uint8_t data[8];
};

struct Stats {
    uint32_t rx;
    uint32_t tx;
    uint32_t error;
    uint32_t dropped;
};

void begin();
bool ready();
bool poll(Frame* out);
Stats stats();

// The driver's transmit path and the identity/map policy state it carries
// (lib/can_core::State). The controller, the queue and the flashcards are
// private to this file; the identity decisions are queried from the state.
bool send(uint16_t id, const uint8_t data[8], uint8_t dlc);
void tick();
can_core::State& state();

}  // namespace can_node
