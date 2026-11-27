#pragma once

#include <stdint.h>

#include "motion_core.h"

namespace can_node {

// Standard 11-bit identifier layout from doc/Fly_Micro4_addressing.md:
//   bit 10 = 1 motion:  [9:3] field  [2:0] window
//   bit 10 = 0 control: [9:6] type   [5:1] board
inline constexpr bool is_motion(uint16_t id) {
    return (id & MC_MOTION_BIT) != 0;
}
inline constexpr uint8_t field(uint16_t id) {
    return is_motion(id) ? (uint8_t)((id >> 3) & 0x7F)
                         : (uint8_t)((id >> 1) & 0x1F);
}
inline constexpr uint8_t type(uint16_t id) {
    return is_motion(id) ? 0 : (uint8_t)((id >> 6) & 0x0F);
}
inline constexpr uint8_t window(uint16_t id) {
    return (uint8_t)(id & MC_WINDOW_MAX);
}

enum Type : uint8_t {
    kMotion = 0,
    kSpanReport = 1,
    kSync = 2,
    kStatus = 3,
    kCommand = 4,
    kHome = 5,
    kParameter = 6,
    kFault = 7,
    kDisc = 8,
    kMiss = 9,
    kAssign = 10,
    kAsk = 11,
    kVersionReq = 12,
    kVersionRsp = 13,
    kHealth = 14,
};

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

// Discovery state and transmit. board_id is -1 until ASSIGN matches this
// board's flash id. tick() services the delayed DISC advertisement.
bool assigned();
int assigned_board_id();
bool send(uint16_t id, const uint8_t data[8], uint8_t dlc);
void tick();

// True once after a re-identify command addressed to this board (or to 127)
// cleared the RAM board ID. The caller stops the axes; the next ASK then
// re-advertises the board.
bool take_reidentify_request();

// Motor 0..3 -> grid position map from the last PARAM/POSMAP frame.  The
// board stores it in RAM; the panel re-sends it after ASSIGN and before a
// show.  Motion frames are accepted only for these four position fields.
bool owns_motion_field(int field);
// Local motor 0..3 for a type-0 position field, or -1.
int motor_for_field(int field);
int position_for_axis(int axis);

}  // namespace can_node
