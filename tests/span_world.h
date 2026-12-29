#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "homing.h"
#include "span_measure_bsp.h"

// Simulated motor and endstop for the homing tests.
//
// The shaft count belongs to this world. It changes only when the motor
// turns. Production `set_position` rewrites the counter the firmware reads
// and does not touch the shaft.
//
// One upper endstop. The travel between the two ways of meeting it is
// `stroke` motor steps (the tests use 80000). Shaft 0 is the stop reached
// by negative steps. Shaft `stroke` is the same stop reached by positive
// steps, after the fully unwound turnaround at `stroke/2`. That turnaround
// is not a stop. The weight clamps at 0 and at `stroke`. Steps commanded
// past either end keep increasing the shaft while the weight stays on the
// stop: that is the motor still turning into the endstop. SG_RESULT is the
// stall value only while that is happening, and the free value otherwise.
//
// Moves integrate with homing_core::travelAt. The ops tables run the
// production homing policy and the production span sequencer unchanged.

namespace span_world {

struct Config {
    int32_t stroke = 80000;          // endstop to endstop, motor steps
    int32_t start_pos = 40000;       // initial shaft position
    int32_t steps_per_mm_q16 = 655360;  // 10.0 steps/mm
    uint16_t microsteps = 16;
    uint16_t sg_free = 230;          // SG_RESULT while the weight is free
    uint16_t sg_stall = 20;          // SG_RESULT while turning into the stop
};

// Every fast (non-homing) stepper move. `from_track` and `to_track` are the
// weight position on [0, stroke]. `to_track` outside that range means the
// command runs past an endstop.
struct MoveRecord {
    int axis;
    int32_t steps;
    int32_t from_track;
    int32_t to_track;
};

// A fast move that drove the ball into the upper stop.
struct SlamRecord {
    int axis;
    int32_t steps;
    int32_t track_at_start;
    int side;  // +1 past shaft stroke, -1 past shaft 0
};

// One mechanical contact with the upper stop, homing search or fast move.
// `travel` is the free steps of that move before the contact.
struct Contact {
    bool fast;
    int32_t travel;
    int32_t commanded;
    int side;
    uint32_t speed_hz;
};

// Steps the simulated motor still took after the weight was already against
// the upper stop. Shaft numbers are this world's count, not the firmware
// counter.
struct Press {
    bool fast;
    int side;
    int32_t shaft_at_contact;
    int32_t pressed_steps;
    int32_t shaft_at_end;
};

struct Report {
    int count = 0;
    uint8_t axis = 0xFF;
    uint8_t status = 0xFF;
    uint16_t turns_x100 = 0;
    int32_t accept_steps = 0;
};

void reset(const Config& cfg);

uint32_t now_ms();
void tick(uint32_t dt_ms);  // advance time, integrate moves, update stalls

// Put the weight and the shaft at `pos`. Does not touch the homing policy.
void place(int axis, int32_t pos);
// Run a relative move on the simulated motor. Production code is not involved.
bool command(int axis, int32_t steps);
bool moving(int axis);

int32_t track_pos(int axis);  // weight, clamped to [0, stroke]
int32_t shaft_pos(int axis);  // motor steps, never rewritten by production
int32_t shaft_min(int axis);  // lowest shaft since place/reset
int32_t shaft_max(int axis);
int32_t cmd_pos(int axis);    // counter production reads and zeroes
uint16_t sg_now(int axis);    // SG_RESULT the next read would return
uint32_t sg_free_reads(int axis);
uint32_t sg_stall_reads(int axis);
bool axis_stalled(int axis);

int fast_move_count();
const MoveRecord& fast_move_at(int i);
int slam_count();
const SlamRecord& slam_at(int i);
int contact_count();
const Contact& contact_at(int i);
int press_count();
const Press& press_at(int i);

const Report& report();
int bootloader_requests();

void set_debug(bool on);  // mirror homing log lines to stdout

const fly_bsp::Ops& ops();
homing::Controller& ctrl();
const span_measure_bsp::Ops& span_ops();

}  // namespace span_world