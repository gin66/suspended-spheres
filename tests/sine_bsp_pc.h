#pragma once

#include <stdint.h>

namespace sine_fake {

extern uint16_t micro[4];
extern bool ready;
extern bool running;
extern bool homing;
extern bool playback;
extern int32_t pos;
extern uint16_t span;
extern bool enabled;
extern int enables;
extern int aborts;
extern int chunk_rc;
extern int chunks;
extern int logs;

void reset();

}  // namespace sine_fake
