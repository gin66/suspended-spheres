#pragma once

#include <stdint.h>

#include "motion_core.h"
#include "show_core/show_core.h"

// Node show-playback policy: motion/sync acceptance, the chunk pump, the
// rolling-tag miss report and the fault latch. The HBP2 timeline itself is
// `show_core`; this file drives it and applies chunks through Ops.
//
// Pure over Ops: no Arduino, no CAN driver, no stepper call. The firmware
// binding owns the `show_node_t` and forwards these calls.

namespace playback_core {

struct Ops {
    void* ctx;

    // show_core forwarding. The binding owns one show_node_t.
    void (*node_init)(void* ctx);
    void (*node_reset)(void* ctx);
    int (*node_set_posmap)(void* ctx, const mc_posmap_t* map);
    int (*node_sync)(void* ctx, const mc_sync_t* sync, int64_t local_us);
    int (*node_motion_motor)(void* ctx, int motor, uint8_t tag,
                             const mc_segment_t* seg, int64_t local_us);
    int (*node_tick)(void* ctx, show_chunk_t* out);
    uint16_t (*node_pending_sum)(void* ctx);
    uint8_t (*node_sync_seq)(void* ctx);
    uint8_t (*node_fault)(void* ctx);

    // Hardware effects.
    void (*abort_all)(void* ctx);
    void (*sine_stop)(void* ctx);
    int (*motor_for_field)(void* ctx, int field);
    bool (*axis_enabled)(void* ctx, uint8_t axis);
    void (*set_axis_enabled)(void* ctx, uint8_t axis, bool enable);
    int (*timed_chunk)(void* ctx, uint8_t axis, int16_t steps, uint16_t ticks);
    // Send one packed miss frame; true when it left the node.
    bool (*send_miss)(void* ctx, const uint8_t out[8]);
    int64_t (*now_us)(void* ctx);
};

struct Machine {
    bool active = false;
    bool faulted = false;
    bool group_started = false;
    uint8_t fault = 0;
    uint8_t depth = 0;
    uint8_t seq = 0;
    uint8_t rx[MC_AXES_PER_NODE] = {0, 0, 0, 0};
    uint8_t position[MC_AXES_PER_NODE] = {MC_POS_UNASSIGNED, MC_POS_UNASSIGNED,
                                          MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
    show_miss_t miss = {};
};

void begin(Machine* m, const Ops& ops);
void stop(Machine* m, const Ops& ops);

void set_posmap(Machine* m, const Ops& ops, const mc_posmap_t* map);
void on_sync(Machine* m, const Ops& ops, const mc_sync_t* sync);
void on_motion(Machine* m, const Ops& ops, int field, uint8_t tag,
               const mc_segment_t* seg);
void poll(Machine* m, const Ops& ops);

bool active(const Machine& m);
uint8_t fault_flags(const Machine& m);
uint8_t buffer_depth(const Machine& m);
uint8_t last_seq(const Machine& m);

}  // namespace playback_core
