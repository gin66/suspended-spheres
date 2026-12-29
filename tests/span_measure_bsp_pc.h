#pragma once

#include <stdint.h>

#include "homing_core.h"

namespace span_fake {

// Route span_measure_bsp::ops() to the simulated mechanical world
// (tests/span_world) instead of the scripted fake below. The scripted fake
// stays the default; the world mode serves the HOME x2 double-home test.
extern bool world_mode;

extern uint32_t now_ms;
extern uint16_t micro[4];
extern bool ready[4];
extern bool valid[4];
extern bool running[4];
extern bool faulted;
extern bool homing_busy;
extern int32_t last_accept;
extern uint16_t fast_speed_mm_s;
extern uint16_t fast_accel_mm_s2;
extern int32_t steps_per_mm_q16;
extern uint16_t microsteps;
extern uint32_t settle_ms;
extern homing_core::Config start_cfg;
extern int32_t backoff;
extern int32_t predown;
extern uint32_t speed_hz;
extern uint32_t accel_hz2;
extern bool start_ok;
extern bool move_ok;
extern int fail_move_at;  // 1-based move number that fails; 0 = none

extern int starts;
extern int cancels;
extern int stops;
extern int moves;
extern int speeds;
extern int accels;
extern int span_sets;
extern int reports;

extern uint8_t start_axis;
extern bool start_search_down;
extern int32_t start_cap;
extern uint8_t span_axis;
extern uint16_t span_turns;
extern int32_t move_steps;
extern uint32_t set_hz;
extern uint32_t set_hz2;

extern uint8_t rep_axis;
extern uint8_t rep_status;
extern uint16_t rep_turns;
extern int32_t rep_accept;

void reset();

}  // namespace span_fake
