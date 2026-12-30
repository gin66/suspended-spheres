#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "homing.h"
#include "span_measure_bsp.h"

// Simulated motor, spool and the one upper endstop for the homing tests.
//
// The shaft count belongs to this world. It changes only when the motor
// turns. Production `set_position` rewrites the counter the firmware reads
// and does not touch the shaft.
//
// The upper endstop is the only StallGuard homing reference. The travel
// between the two ways of meeting it is `stroke` motor steps (the tests use
// 80000): shaft 0 meets the stop from negative steps, shaft `stroke` meets
// the same stop from positive steps. Between the meetings the weight rides
// the thread; the fully unwound turnaround sits at `stroke/2` and is NOT a
// stop: any rotation from it winds the thread back up. The weight therefore
// lives on [0, stroke/2]; 0 is the top, stroke/2 the bottom.
//
// `wrap` is the software direction that pays thread out (+1) or winds it in
// (-1) at the current position. Paying out lowers the weight, winding raises
// it, and the bottom turnaround flips the wrap for the next move. At the top,
// motion in the winding direction drives the ball into the endstop: the shaft
// keeps counting (slip), SG_RESULT is the stall value and DIAG asserts. That
// is the only place a stall occurs; a stall at fast speed is invisible to
// StallGuard in the real motor, and this world does not model that blind
// spot — it models where the stop is and what the sequence must not do.
//
// Moves integrate with homing_core::travelAt. The ops tables run the
// production homing policy and the production span sequencer unchanged.

namespace span_world {

struct Config {
    int32_t stroke = 80000;          // top-to-top travel, motor steps
    int32_t start_pos = 40000;       // initial shaft position
    int32_t steps_per_mm_q16 = 655360;  // 10.0 steps/mm
    uint16_t microsteps = 16;
    uint16_t sg_free = 230;          // SG_RESULT while the weight is free
    uint16_t sg_stall = 20;          // SG_RESULT while turning into the stop
};

// Every fast (non-homing) stepper move. `from_track` and `to_track` are the
// weight position on [0, stroke/2]. Endstop contact is recorded in the
// Press/Slam records, not in the move's track range.
struct MoveRecord {
    int axis;
    int32_t steps;
    int32_t from_track;
    int32_t to_track;
};

// A fast move that drove the ball into the upper endstop. `track_at_start`
// is the weight position when the move began.
struct SlamRecord {
    int axis;
    int32_t steps;
    int32_t track_at_start;
    int side;  // +1 winding on positive steps, -1 winding on negative steps
};

// One mechanical contact with the upper endstop, homing search or fast move.
// `travel` is the free steps of that move before the contact.
struct Contact {
    bool fast;
    int32_t travel;
    int32_t commanded;
    int side;
    uint32_t speed_hz;
};

// Steps the simulated motor still took after the weight was already against
// the upper endstop. Shaft numbers are this world's count, not the firmware
// counter. `side` is the winding direction: +1 past the positive meeting of
// the stop, -1 past the negative one.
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

int32_t track_pos(int axis);  // weight, clamped to [0, stroke/2]
int32_t shaft_pos(int axis);  // motor steps, never rewritten by production
int32_t shaft_min(int axis);  // lowest shaft since place/reset
int32_t shaft_max(int axis);
int32_t cmd_pos(int axis);    // counter production reads and zeroes
int wrap_pos(int axis);       // +1 pays out on positive steps, -1 on negative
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