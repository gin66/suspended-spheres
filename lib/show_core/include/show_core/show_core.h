#ifndef SHOW_CORE_H
#define SHOW_CORE_H

/*
 * show_core — the HBP3 playback path shared by the panel master and the
 * Fly-Micro4 node (doc/hbp3_design.md).  The file view performs the two
 * runtime checks — magic and header length within the buffer — plus a
 * one-time header parse and a block-table sanity walk; body integrity
 * (CRC32, SHA-256) is validated at bake time, never at play time.  The body
 * is the wire format: zero transform from file bytes to CAN frames.
 *
 * Position model (Fly_Micro4_addressing.md §2.1): the master sends one
 * type-0 motion frame per grid position, addressed by
 * mc_position_field(position).  It does not know which board owns the
 * position.  A Fly is told, per local axis, which position it drives with a
 * PARAM/POSMAP frame and accepts only those four fields.
 *
 * A show window is N·Δt long.  The master sends a type-2 sync frame carrying
 * the window start T at T - SHOW_SYNC_LEAD_US, then the position frames.  The
 * node starts a 2 ms step-chunk timeline at T.
 */

#include "motion_core.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- */
/*  HBP3 view over a caller-owned buffer                             */
/* ---------------------------------------------------------------- */

#define SHOW_MAX_POSITIONS 120

typedef struct {
    const uint8_t *data;        /* whole file, caller owns it */
    size_t size;
    const uint8_t *frames;      /* body: window-major 8-byte segments */
    size_t frame_bytes;

    int cols;
    int rows;
    int balls;
    int dt_ms;
    int n;
    int window_ms;
    int window_count;
    int frame_count;
    int block_count;
    uint32_t duration_ms;
    uint32_t playback_ms;
} show_hbp_t;

/* Open one HBP3 file (doc/hbp3_design.md).  The runtime performs the two
 * design-doc checks — magic (first 4 bytes) and the header length field
 * within the buffer — plus a one-time header parse for the cached metadata
 * and a block-table sanity walk (order, sizes, offsets, coverage).  No CRC
 * and no SHA-256 at play time: integrity is validated at bake time by
 * pattern_core and the host tests.  The body must be contiguous in window
 * order so a frame is addressed as frames[(window * balls + ball) * 8].
 * Returns 0 on success, -1 with a short reason in `error`. */
int show_hbp_open(const uint8_t *data, size_t size, show_hbp_t *out,
                  char *error, size_t error_cap);

int show_hbp_window_ms(const show_hbp_t *hbp);
int show_hbp_frame_count(const show_hbp_t *hbp);

/* Unpack one wire segment (little-endian p0,v0,a0,j). */
int show_hbp_segment(const show_hbp_t *hbp, int window, int ball,
                     mc_segment_t *seg);

/* True when the last window ends where the first window starts and at the
 * same speed, so CYCLE can restart without a positioning jump.  The final
 * window of a take is padded to rest, so a take that does not end at its
 * start position is correctly reported as not loopable. */
int show_hbp_loopable(const show_hbp_t *hbp, int32_t position_tol_um,
                      int32_t speed_tol_um_s);

/* Position range of every segment start and end, sampled at the window start,
 * middle and end.  Used by the master to reject a pattern that lies outside
 * the machine's [top margin, top margin + span] before any frame is sent. */
int show_hbp_position_range(const show_hbp_t *hbp, int32_t *min_um,
                            int32_t *max_um);

/* 1 when every segment lies inside [margin_um, margin_um + span_um],
 * 0 when it does not, -1 on bad input.  This is the master's play gate. */
int show_hbp_fits_span(const show_hbp_t *hbp, int32_t margin_um,
                       int32_t span_um);

/* ---------------------------------------------------------------- */
/*  Window plan: sync + one frame per position                       */
/* ---------------------------------------------------------------- */

#define SHOW_SYNC_LEAD_US 20000
#define SHOW_MAX_WINDOW_FRAMES (SHOW_MAX_POSITIONS + 1)

typedef struct {
    uint16_t id;
    uint8_t data[8];
} show_frame_t;

/* Fill `out` with the sync frame followed by one type-0 frame per ball, in
 * position order 0…balls-1.  `t_start_us` is the window start T in master
 * time.  Returns the frame count (1 + balls), or -1 when `cap` is too small
 * or the file is malformed. */
int show_plan_window(const show_hbp_t *hbp, int window, int64_t t_start_us,
                     uint8_t seq, show_frame_t *out, int cap);

/* ---------------------------------------------------------------- */
/*  Node playback                                                    */
/* ---------------------------------------------------------------- */

#define SHOW_CHUNK_US 2000
#define SHOW_SYNC_TIMEOUT_US 100000
#define SHOW_LOOKAHEAD_US 10000

/* Buffered future windows per axis.  256 × 16 B × 4 axes ≈ 16 KB and covers
 * ~7.7 s at 30 ms windows.  The 3-bit window tag is the match key inside the
 * rolling front SHOW_WINDOW_TAGS group, not a depth limit. */
#define SHOW_PENDING_RING 256
#define SHOW_WINDOW_TAGS 8

typedef struct {
    mc_segment_t seg;
    uint8_t tag;        /* window seq & 7, the rolling match key */
} show_pending_t;

typedef struct {
    /* Configuration */
    uint8_t position[MC_AXES_PER_NODE];
    int positions_valid;

    /* Sync clock (master = local - offset) */
    int synced;
    int64_t offset_us;
    int64_t last_sync_local_us;
    mc_sync_time_t sync_time;
    uint8_t sync_seq;

    /* Current window */
    int64_t window_start_us;
    int64_t tseg_us;
    uint8_t window_tag;     /* sync seq & 7 for the current window */

    /* Per-axis pending frames (ring; oldest at pending_head) */
    show_pending_t pending[MC_AXES_PER_NODE][SHOW_PENDING_RING];
    uint16_t pending_head[MC_AXES_PER_NODE];
    uint16_t pending_count[MC_AXES_PER_NODE];

    /* Per-axis active segment end, and whether a segment is active */
    int64_t active_end_us[MC_AXES_PER_NODE];
    int active[MC_AXES_PER_NODE];

    /* Boundary correction (todo/61, the whitepaper's tracking loop): when
     * the activating frame does not join the animation end, the node starts
     * a correction that carries the axis onto the animation — the frame
     * plays, the axis keeps the animation's motion.  corr_end_us = the
     * planned landing (0 = none); corr_safety_us = the stuck-correction
     * deadline (fire + MC_TRANSITION_D_MAX_US + SHOW_SYNC_TIMEOUT_US,
     * B6). */
    int64_t corr_end_us[MC_AXES_PER_NODE];
    int64_t corr_safety_us[MC_AXES_PER_NODE];

    int64_t last_tick_us;
    int ticking;
    int started;
    int activate_pending;   /* a sync announced a window to start at T */
    int fault;              /* MC_STATUS_FAULT_* bits for the status frame */
} show_node_t;

typedef struct {
    int16_t steps[MC_AXES_PER_NODE];
    uint16_t ticks;
    uint8_t mask;           /* bit n: axis n has an active segment */
} show_chunk_t;

void show_node_init(show_node_t *node);

/* Drop the running timeline but keep the POSMAP.  A later show starts from
 * an absolute position again. */
void show_node_reset(show_node_t *node);

int show_node_set_posmap(show_node_t *node, const mc_posmap_t *map);

/* Feed a type-2 frame.  `local_us` is the node's free-running 1 MHz clock. */
int show_node_sync(show_node_t *node, const mc_sync_t *sync, int64_t local_us);

/* Feed one type-0 frame.  Frames for positions this node does not drive are
 * ignored.  `tag` is the 3-bit window tag from the CAN id.  Returns 0 when
 * accepted or ignored, -1 on an overflow/fault. */
int show_node_motion(show_node_t *node, int field, uint8_t tag,
                     const mc_segment_t *seg, int64_t local_us);

/* Same, when the caller already resolved the field to a local motor with the
 * CAN filter's position map (the firmware path). */
int show_node_motion_motor(show_node_t *node, int motor, uint8_t tag,
                           const mc_segment_t *seg, int64_t local_us);

/* The animation's requested state at master time t_us for one axis (the
 * setpoint the adjustment rule converges to, todo/20 D3).  The pending
 * ring is the buffered animation: entry k covers window
 * [window_start_us + k·tseg_us, window_start_us + (k+1)·tseg_us) at the
 * cadence of the last sync.  Returns the covering frame in *out_seg with
 * its local time in *out_tau; before the first buffered window it holds
 * the first frame's start state, after the last buffered window it holds
 * the last frame's end state (v from the last frame).  -1 when the ring
 * is empty or the node is not synced. */
int show_setpoint_at(show_node_t *node, int motor, int64_t t_us,
                     mc_segment_t *out_seg, int64_t *out_tau);

/* Produce at most one 2 ms chunk when it is due.  Returns 1 with a chunk,
 * 0 when nothing is due, -1 on a fault (the caller stops the axes). */
int show_node_tick(show_node_t *node, int64_t local_us, show_chunk_t *out);

int64_t show_node_master_us(const show_node_t *node, int64_t local_us);

/* ---------------------------------------------------------------- */
/*  Missing-frame report                                             */
/* ---------------------------------------------------------------- */

/* A node reports one rolling-tag group: 4 motors × 8 tags = 32 bits, plus a
 * group id, report counter and flags in one 8-byte CAN frame.  The panel
 * resends a position whose bit is clear. */
#define SHOW_MISS_TAGS 8

typedef struct {
    uint16_t mask[MC_AXES_PER_NODE];  /* bit tag = frame received */
    uint8_t seen;                     /* tags already reported on */
    uint8_t group;                    /* group id, seq >> 3 (wraps) */
    uint8_t counter;                  /* report sequence */
} show_miss_t;

void show_miss_init(show_miss_t *m, uint8_t group);

/* Call once per window with the four motors' received flags and the tag. */
void show_miss_add(show_miss_t *m, const uint8_t received[MC_AXES_PER_NODE],
                   uint8_t tag);

/* Finish a rolling group from the raw per-tag receive bits.  Motors whose
 * position is MC_POS_UNASSIGNED are marked received: the master never sends
 * frames for them, so reporting them as missing would flood the master with
 * false MISS groups. */
void show_miss_finalize(show_miss_t *m,
                        const uint8_t rx[MC_AXES_PER_NODE],
                        const uint8_t position[MC_AXES_PER_NODE]);

/* True when all SHOW_MISS_TAGS tags have a result. */
int show_miss_due(const show_miss_t *m);

/* Pack the report into 8 bytes and advance the group:
 *   [0] group  [1] counter  [2..5] 4 × 8-bit masks  [6] flags  [7] 0
 * flag bit 0 = at least one motor missed a frame. */
int show_miss_pack(show_miss_t *m, uint8_t out[8]);

/* Panel-side decode. */
int show_miss_unpack(const uint8_t in[8], uint16_t mask[MC_AXES_PER_NODE],
                     uint8_t *group, uint8_t *counter, uint8_t *flags);

/* ---------------------------------------------------------------- */
/*  CRC32 (bake-time block checksum helper)                          */
/* ---------------------------------------------------------------- */

uint32_t show_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SHOW_CORE_H */
