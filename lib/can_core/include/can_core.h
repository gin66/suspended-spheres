#pragma once

#include <stdint.h>

#include "motion_core.h"

// Node-side CAN receive policy. Pure over the decoded 11-bit identifier and
// payload: no can2040, no PIO, no clock. The hardware IRQ calls classify(),
// applies the returned action, and queues the frame when `queue` is set.

namespace can_core {

enum class Action : uint8_t {
    None,
    RequestDisc,      // ASK to an unidentified board: schedule DISC
    Assigned,         // ASSIGN matched this board's UUID
    ScheduleVersion,  // VERSION_REQ for this board: send the response later
    CopyPosmap,       // PARAM/POSMAP for this board: copy the payload
    CopyDrum,         // PARAM/DRUM for this board: copy the payload
    CopyMotion,       // PARAM/MOTION: linear envelope + max steps
    CopyHomeA,        // PARAM/HOME_A: pre-down/crawl
    CopyHomeB,        // PARAM/HOME_B: post-down/pos0
    CopyJog,          // PARAM/JOG: jog/move-to defaults
    CopyDirpol,       // PARAM/DIRPOL for this board: copy the payload
    CopySpanClear,    // PARAM/SPAN_CLEAR for this board: copy the payload
    CopyGeometry,     // PARAM/GEOMETRY (T/L_min/B): copy the payload
    CopyGeometryL,    // PARAM/GEOMETRY_L (four 15-bit L_i): copy the payload
    Reidentify,       // COMMAND/REIDENTIFY: drop the RAM id and stop the axes
};

// Identity and mapping policy state. The driver owns one instance and keeps
// only the controller, the frame queue and its own flashcards; every decision
// about which frames move a motor reads this (doc/todo/hostgate-10).
// `position_field[i]` is the motion field for local axis i under the current
// POSMAP (-1 when unassigned).
struct State {
    int board_id = -1;                         // -1 until ASSIGN matches
    int16_t position_field[MC_AXES_PER_NODE] = {-1, -1, -1, -1};
    uint8_t position[MC_AXES_PER_NODE] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                                          MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
    mc_geometry_t geometry = {100, 20000, 200, {0, 0, 0, 0}};
    bool reidentify_requested = false;
};

struct Decision {
    Action action;
    bool queue;          // pass the frame to the main-loop dispatch
    int board_id;        // Assigned: new id; Reidentify: -1; else unchanged
    uint32_t stagger_ms; // RequestDisc/ScheduleVersion: delay before send
};

// The 6-byte Katapult/Klipper UUID. A null pointer never matches an ASSIGN.
Decision classify(uint16_t id, uint8_t dlc, const uint8_t data[8],
                  const State& state, const uint8_t* own_uuid);

// Identity and position-map queries. The driver and the loop ask these; the
// driver itself never checks a board id when it dequeues a frame.
int assigned_board_id(const State& state);
bool owns_motion_field(const State& state, int field);
int motor_for_field(const State& state, int field);
int position_for_axis(const State& state, int axis);
const mc_geometry_t& geometry(const State& state);

// True once after a re-identify command addressed to this board.
bool take_reidentify_request(State& state);

// Install a decoded POSMAP/GEOMETRY outside the IRQ. Return true when the
// state changed and playback must see the same map/geometry.
void set_posmap(State& state, const mc_posmap_t& map);
bool apply_geometry(State& state, const uint8_t data[8]);
bool apply_geometry_l(State& state, const uint8_t data[8]);

// Map a decoded POSMAP to the per-axis motion field (-1 for unassigned).
void posmap_fields(const mc_posmap_t& map,
                   int16_t field[MC_AXES_PER_NODE]);

// Drum circumference (0.1 mm) to Q16.16 steps/mm, with the firmware default
// when the value is 0 or out of range.
int32_t drum_steps_per_mm_q16(uint16_t circumference_0p1mm);

// Wrap-correct "now is at or past at_us" for a 32-bit microsecond clock.
bool due(uint32_t now_us, uint32_t at_us);

// Retry delay after a failed DISC/version transmit, in milliseconds. Policy,
// not a hardware value; the adapter's clock is microseconds.
constexpr uint32_t kSendRetryMs = 1000;

}  // namespace can_core
