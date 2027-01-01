/* test_virtual_can.cpp — virtual CAN between the panel-side show planner
 * and one Fly node, built only from production cores.
 *
 * Panel side:  show_hbp_open + show_plan_window (lib/show_core) turn an
 * HBP3 file into sync/motion CAN frames, exactly as esp32gui's show_player
 * does.
 *
 * Wire:        a plain queue of fly_loop::RawFrame, delivered in the order
 * show_player sends them (motion frames ahead of their sync).
 *
 * Node side:   fly_loop::iterate with the host BSP stub and a Runtime of
 * fakes, over real lib/playback state on its PC stepper BSP.
 *
 * The only test doubles are the CAN queue and the BSP register file (the
 * hardware boundary); panel/node behaviour is production code.
 *
 * VC1 plays windows of the golden HBP through this bus and requires timed
 * chunks to reach the PC stepper BSP with no playback fault.
 *
 * VC2 replays one window's motion frames late (the show_player resend
 * path) and records what the node does with a stale, same-tag segment.
 *
 * VC3 runs one HOME frame through the bus and requires the node to home the
 * masked axes uniformly: the frame no longer carries a direction.
 */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "homing.h"
#include "motion_core.h"
#include "playback.h"
#include "playback_bsp_pc.h"
#include "show_core/show_core.h"
#include "sine.h"
#include "sine_bsp_pc.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "test_list.h"

#include <stdio.h>
#include <string.h>
#include <vector>

namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;

/* ---- the wire: an ordered queue of raw CAN frames ------------------ */

/* The golden HBP is a 120-ball take: one window is 1 + 120 = 121 frames.
 * A 64-frame queue silently drops the tail, so size it for two windows.
 * VC4–VC6 drive a synthetic single-ball stream over a multi-second run, so
 * the queue is sized for that instead.  VC7 streams the real 120-ball
 * sine_60s.hbp across hundreds of windows (only the four owned positions are
 * queued, 5 frames per window), so the queue must hold that run. */
constexpr uint32_t kMaxFrames = 12288;
fly_loop::RawFrame s_frames[kMaxFrames];
uint32_t s_frame_count;
uint32_t s_frame_at;

void queue_frame(uint16_t id, uint8_t dlc, const uint8_t data[8]) {
    if (s_frame_count >= kMaxFrames) return;
    fly_loop::RawFrame &f = s_frames[s_frame_count++];
    f.id = id;
    f.dlc = dlc;
    memcpy(f.data, data, 8);
}

/* ---- the node's Runtime: fakes for the hardware boundary ---------- */

uint8_t s_diag_mask;
uint8_t s_supply_mask;
uint8_t s_thermal_fresh;
bool s_reinit_request;
int s_board_id = -1;
bool s_owns_field = true;
int32_t s_axis_current[4];
uint8_t s_axis_ready_override = 0;  /* 0 = no override */
uint32_t s_send_calls;
uint8_t s_last_status[8];
bool s_status_seen;

void service_can(void *) {}
bool next_frame(void *, fly_loop::RawFrame *out) {
    if (s_frame_at >= s_frame_count) return false;
    *out = s_frames[s_frame_at++];
    return true;
}
int board_id(void *) { return s_board_id; }
bool take_reidentify(void *) { return false; }
bool owns_motion_field(void *, int field) {
    return s_owns_field && field >= 0 && field < 4;
}
bool send_can(void *, int id, const uint8_t *data, uint8_t dlc) {
    ++s_send_calls;
    if (mc_id_type(id) == MC_TYPE_STATUS && dlc >= 8) {
        for (int i = 0; i < 8; ++i) s_last_status[i] = data[i];
        s_status_seen = true;
    }
    return true;
}
/* The panel's persisted geometry.  FR-MOT-017: the show gate refuses a run
 * while any assigned motor has no stored range, so a show scenario must
 * carry one.  reset_all fills the commissioned stroke (nominal 2 m on all
 * four axes); the margins stay 0 so seedHomedAxes' fold is the identity
 * inside the stroke, which the tests' seed arithmetic assumes. */
mc_geometry_t s_geometry;

const mc_geometry_t *geometry(void *) { return &s_geometry; }
void poll_console(void *) {}
bool take_reinit(void *) { return s_reinit_request; }
void axis_input(void *, uint8_t axis, fly_loop::AxisInput *out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    out->current_steps = s_axis_current[axis];
}
uint8_t take_diag(void *) { return s_diag_mask; }
uint8_t diag_level(void *) { return 0; }
uint8_t supply_lost(void *) { return s_supply_mask; }
void tmc_poll(void *, uint32_t) {}
uint8_t tmc_begin(void *) { return fly_loop::kTmcAll; }
int mcu_temp(void *) { return 25; }
void log_line(void *, const char *) {}
bool console_stats(void *) { return false; }
uint8_t thermal_sample(void *, uint8_t, uint8_t *ot, uint8_t *otpw,
                       uint8_t *fault) {
    *ot = 0;
    *otpw = 0;
    *fault = 0;
    return s_thermal_fresh;
}
void status_poll(void *, uint8_t) {}
void set_motion_lock(void *, bool) {}

const fly_loop::Runtime kRuntime = {
    /* ctx */ nullptr,
    /* service_can */ service_can,
    /* next_frame */ next_frame,
    /* board_id */ board_id,
    /* send_can */ send_can,
    /* geometry */ geometry,
    /* take_reidentify */ take_reidentify,
    /* owns_motion_field */ owns_motion_field,
    /* axis_input */ axis_input,
    /* poll_console */ poll_console,
    /* take_reinit */ take_reinit,
    /* take_diag_events */ take_diag,
    /* supply_lost_mask */ supply_lost,
    /* tmc_poll */ tmc_poll,
    /* tmc_begin */ tmc_begin,
    /* mcu_temp_c */ mcu_temp,
    /* log_line */ log_line,
    /* console_stats */ console_stats,
    /* diag_level_mask */ diag_level,
    /* thermal_sample */ thermal_sample,
    /* tmc_status_poll */ status_poll,
    /* set_motion_lock */ set_motion_lock,
};

/* ---- bus frames ---------------------------------------------------- */

void push_home(uint8_t mask) {
    fly_loop::RawFrame f = {};
    f.id = (uint16_t)mc_id_make(s_board_id, MC_TYPE_HOME);
    f.dlc = 8;
    mc_home_t h = {};
    h.axis_mask = mask;
    h.mode = MC_HOME_MODE_NORMAL;
    h.max_turns = 100;
    h.backoff_mm = 10;
    mc_pack_home_ex(&h, f.data);
    queue_frame(f.id, f.dlc, f.data);
}

void push_sync(int window, uint8_t seq) {
    mc_sync_t s = {};
    s.t_us_low = (uint32_t)(window * 1000);
    s.dt_us = 2000;
    s.n = 1;
    s.seq = seq;
    uint8_t data[8];
    const uint16_t id = (uint16_t)mc_id_make(0, MC_TYPE_SYNC);
    mc_pack_sync(&s, data);
    queue_frame(id, 8, data);
}

/* An explicit sync: master time t_us, segment time n·dt_us, sequence seq.
 * VC4–VC6 drive a synthetic window sequence at an arbitrary cadence. */
void push_sync_t(int64_t t_us, uint16_t dt_us, uint8_t n, uint8_t seq) {
    mc_sync_t s = {};
    s.t_us_low = (uint32_t)t_us;
    s.dt_us = dt_us;
    s.n = n;
    s.seq = seq;
    uint8_t data[8];
    const uint16_t id = (uint16_t)mc_id_make(0, MC_TYPE_SYNC);
    mc_pack_sync(&s, data);
    queue_frame(id, 8, data);
}

void push_motion(int ball, uint8_t tag, const mc_segment_t *seg) {
    uint8_t data[8];
    mc_pack_frame(0, seg, data);
    const uint16_t id =
        (uint16_t)mc_id_motion(mc_position_field(ball), tag);
    queue_frame(id, 8, data);
}

mc_segment_t seg_at(int p0_um, int v0_um_s) {
    mc_segment_t s = {};
    s.p0 = mc_um_to_code(p0_um);
    s.v0 = mc_speed_encode(v0_um_s);
    s.a0 = 0;
    s.j = 0;
    return s;
}

void reset_all(uint32_t now_ms) {
    stub::reset();
    stub::set_now_ms(now_ms);
    playback_fake::reset();
    sine_fake::reset();
    span_fake::reset();
    playback::begin();
    sine::stop();
    span_measure::cancel();
    homing::init(s_ctrl, homing::Config{}, s_trace);
    /* motion_core keeps span/floor across mc_core_reset() (persistence
     * semantics); a host scenario must clear them explicitly or a previous
     * test's geometry leaks into the next one. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_set_axis_span_um(i, 0);
        mc_set_axis_floor_um(i, 0);
    }
    /* FR-MOT-017: the show gate refuses the run while an assigned motor has
     * no stored range.  The fake panel carries the commissioned geometry:
     * the nominal 2 m stroke on every axis. */
    s_geometry = {};
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        s_geometry.l_axis_0p1mm[i] = 20000;
    s_frame_count = 0;
    s_frame_at = 0;
    s_diag_mask = 0;
    s_supply_mask = 0;
    s_thermal_fresh = 0x0F;
    s_reinit_request = false;
    s_board_id = -1;
    s_owns_field = true;
    s_send_calls = 0;
    s_status_seen = false;
    for (int i = 0; i < 4; ++i) s_axis_current[i] = 0;
}

std::vector<uint8_t> load_golden(void) {
    std::vector<uint8_t> buf;
#ifdef SHOW_GOLDEN_HBP
    FILE *f = fopen(SHOW_GOLDEN_HBP, "rb");
    if (f == nullptr) return buf;
    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size > 0) {
        buf.resize((size_t)size);
        if (fread(buf.data(), 1, buf.size(), f) != buf.size()) buf.clear();
    }
    fclose(f);
#endif
    return buf;
}

std::vector<uint8_t> load_sine60(void) {
    std::vector<uint8_t> buf;
#ifdef SHOW_SINE60_HBP
    FILE *f = fopen(SHOW_SINE60_HBP, "rb");
    if (f == nullptr) return buf;
    fseek(f, 0, SEEK_END);
    const long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (size > 0) {
        buf.resize((size_t)size);
        if (fread(buf.data(), 1, buf.size(), f) != buf.size()) buf.clear();
    }
    fclose(f);
#endif
    return buf;
}

}  // namespace

/* VC1 — the golden HBP plays through the virtual bus: every window's sync
 * and motion frames arrive, and the node emits timed chunks to the PC
 * stepper BSP without a playback fault. */
static int test_vc1_golden_take_over_bus(void) {
    std::vector<uint8_t> file = load_golden();
    ASSERT(!file.empty());  /* the golden fixture ships with the tree */

    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err,
                          sizeof(err)) == 0);
    /* The golden HBP is a 120-ball take.  The node owns positions 0..3; the
     * rest of the take is other boards and never reaches this node's queue. */
    ASSERT(hbp.balls >= 4);

    reset_all(1000);
    s_board_id = 0;

    /* The node drives positions 0..balls-1. */
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i)
        map.position[i] = (uint8_t)(i < hbp.balls ? i : MC_POS_UNASSIGNED);
    map.seq = 1;
    playback::set_posmap(map);

    /* Send two windows ahead of their syncs, exactly like show_player. */
    const int windows = hbp.window_count < 2 ? hbp.window_count : 2;
    for (int w = 0; w < windows; ++w) {
        show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
        const int count = show_plan_window(&hbp, w, (int64_t)w * 30000,
                                           (uint8_t)(w & 0xFF), plan,
                                           SHOW_MAX_WINDOW_FRAMES);
        ASSERT(count > 0);
        /* Only the frames this node owns (positions 0..3) are queued; the
         * rest belong to other boards. */
        for (int i = 1; i < count && i <= 4; ++i) {
            queue_frame(plan[i].id, 8, plan[i].data);
        }
        /* The sync goes last for this window. */
        queue_frame(plan[0].id, 8, plan[0].data);
    }

    /* Advance the node clock through the take.  Stop within the sync-timeout
     * window after the last sync so the node does not raise SYNC_LOST for a
     * legitimately finished show (SHOW_SYNC_TIMEOUT_US = 100 ms). */
    const int64_t span_us = (int64_t)windows * 30000 + 20000;
    for (int64_t t = 0; t <= span_us; t += 250) {
        playback_fake::now_us = 100000 + t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        fly_loop::AppState s;
        s.tmc_ready = fly_loop::kTmcAll;
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    }

    ASSERT(playback::fault_flags() == 0);
    ASSERT(playback_fake::timed_calls > 0);
    return 0;
}

/* VC2 — the resend path: a window's motion frames are re-sent after their
 * sync was already consumed. The stale, same-tag duplicate must not be
 * matched again; the evidence is what the node does with it. */
static int test_vc2_resend_stale_tag(void) {
    reset_all(1000);
    s_board_id = 0;

    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);

    /* Window 0: sync at T = 100 ms, one frame per axis, all zero. */
    push_sync(0, 0);
    const mc_segment_t zero = seg_at(0, 0);
    for (int axis = 0; axis < 4; ++axis) {
        push_motion(axis, 0, &zero);
    }

    /* First sync at T - lead: the node anchors and activates window 0. */
    playback_fake::now_us = 100000 - SHOW_SYNC_LEAD_US;
    fly_loop::AppState s;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    /* The resend: the same window's frames arrive a second time after the
     * window was already consumed.  Record what the node does with the
     * stale, same-tag duplicate. */
    push_sync(0, 0);
    const mc_segment_t zero2 = seg_at(0, 0);
    for (int axis = 0; axis < 4; ++axis) {
        push_motion(axis, 0, &zero2);
    }
    playback_fake::now_us = 100000 + 1000;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    /* Evidence, not a verdict: the resend is replayed into the pending ring
     * and the window is re-activated.  Whether that is correct is the
     * show_core diagnosis; the harness only observes it. */
    return 0;
}

/* VC3 — the HOME frame carries no direction. The node homes the masked
 * axes the same way. A reversed motor is a DIR-pin polarity, applied at
 * the stepper. The frame's reserved direction byte is ignored. */
static int test_vc3_home_frame_uniform(void) {
    reset_all(1000);
    s_board_id = 1;

    push_home(0x03);  /* axes 0 and 1 */

    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(homing::busy(s_ctrl));
    ASSERT(homing::activeAxis(s_ctrl) == 0);  /* the lowest masked axis */
    /* A normal home searches up on every axis: no per-axis software sign. */
    ASSERT(!s_ctrl.config.search_down);
    return 0;
}

/* C1 — D5 (todo/20): position knowledge comes from the step counter.  After
 * homing, the show's first sync seeds every homed axis from the driver's
 * step count; the first gapped window then starts a correction from the
 * seeded position — no MOVE_TO involved (the bus carries none).  An axis
 * that was never homed is not seeded (the homing gate): it keeps the
 * absolute-frame behaviour of an unknown axis. */
static int test_c1_seed_axes_at_show_start(void) {
    reset_all(1000);
    s_board_id = 0;
    /* Homing has run on axes 0..1 (the homed mask it would set). A
     * position below the top stop is a positive count. */
    s_ctrl.homed_mask = 0x03;

    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);

    /* The drivers sit 40000 steps below the top endstop.  The steps-per-mm
     * is set explicitly: mc_core_reset deliberately keeps it, and an
     * earlier test may have left another value on an axis. */
    for (int i = 0; i < 4; ++i) {
        stub::set_position((uint8_t)i, 40000);
        mc_set_axis_steps_per_mm_q16((uint8_t)i, MC_STEPS_PER_MM_Q16);
    }
    const uint16_t payout =
        mc_position_payout_0p1mm(40000, MC_STEPS_PER_MM_Q16);
    const int32_t seed_um = (int32_t)payout * 100;
    ASSERT(seed_um > 0 && seed_um <= 2000000);

    /* Window 0: sync at T = 100 ms, one gapped frame per axis. */
    push_sync(100, 0);
    const mc_segment_t frame0 = seg_at(1500000, 0);
    for (int axis = 0; axis < 4; ++axis)
        push_motion(axis, 0, &frame0);

    /* The first sync arrives 20 ms before T: the seed is in, the window
     * has not activated.  Homed axes sit at the step counter's position;
     * the unhomed pair is still unknown (the homing gate). */
    playback_fake::now_us = 100000 - SHOW_SYNC_LEAD_US;
    fly_loop::AppState s;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    for (int axis = 0; axis < 4; ++axis) {
        int32_t p = 0, v = -1;
        int known = 0;
        ASSERT(mc_axis_end(axis, &p, &v, &known) == 0);
        if (axis < 2) {
            ASSERT(known == 1);
            ASSERT(p == mc_um_to_code(seed_um));
            ASSERT(v == 0);
        } else {
            ASSERT(known == 0);
        }
    }

    /* T arrives and the correction runs.  Duplicate syncs heartbeat the
     * master (delta 0 — accepted, no re-anchor, no slew) so the 100 ms
     * sync timeout does not fire mid-correction; 1 s in, the homed axes
     * sit strictly between the seed and the frame, converging (a played
     * static frame would sit exactly on 1500000).  The unhomed axes play
     * the absolute frame instead. */
    for (int64_t t = 100000; t <= 1100000; t += 250) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        if (t % 30000 == 10000) push_sync(100, 0);
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    }
    ASSERT(playback::fault_flags() == 0);
    for (int axis = 0; axis < 2; ++axis) {
        const int32_t p = mc_eval(axis, 1100000);
        ASSERT(p > 1500000 + 10000 && p < seed_um - 5000);
    }
    /* The unhomed pair never seeded: it played the absolute frame, so it
     * sits on the frame's position (± the step quantisation of one chunk),
     * not on the seed and not converging. */
    for (int axis = 2; axis < 4; ++axis) {
        const int32_t p = mc_eval(axis, 1100000);
        ASSERT(p > 1500000 - 100 && p < 1500000 + 100);
    }
    return 0;
}

/* ---- VC4–VC6: a synthetic window stream over the bus ---------------- */

/* show_player feeds each window's frame kLookaheadUs ahead of its window and
 * its sync SHOW_SYNC_LEAD_US ahead, ticking every 2 ms.  The driver mirrors
 * that feed over the virtual bus and samples mc_eval(0, t) every 2 ms from t0,
 * so a test judges convergence and smoothness from the node's own timeline.
 * Axis 0 is driven through posmap position 0; the other axes stay idle. */
constexpr int64_t kVcFeedAheadUs = 5000000;
constexpr int kVcMaxSamples = 4096;

struct vc_stream_t {
    int64_t t0;
    int64_t win_us;
    int n_windows;
    int seq0;
    const mc_segment_t *segs;
    int64_t sample_t[kVcMaxSamples];
    int32_t sample_p[kVcMaxSamples];
    int n_samples;
    bool faulted;
};

/* Home axis 0 and park its step counter at p_um, so the first sync seeds the
 * axis there (C1).  mc_um_to_steps_axis carries the uniform crossing
 * (downward micrometres are positive counts), the inverse of seedHomedAxes'
 * payout. */
static void vc_seed_axis0(int32_t p_um) {
    s_ctrl.homed_mask = 0x01;
    mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16);
    stub::set_position(0, mc_um_to_steps_axis(0, p_um));
}

/* Drive only axis 0: position 0 maps to it, the other three stay unassigned
 * so their (empty) pending rings are never activated — a window activation
 * for an axis with no buffered frame is an UNDERRUN, by design. */
static void vc_map_pos0(void) {
    mc_posmap_t map = {};
    map.position[0] = 0;
    for (int i = 1; i < 4; ++i) map.position[i] = MC_POS_UNASSIGNED;
    map.seq = 1;
    playback::set_posmap(map);
}

static void vc_run(vc_stream_t *st, int64_t t_end) {
    st->n_samples = 0;
    st->faulted = false;
    int next_frame = 0, next_sync = 0;
    for (int64_t t = st->t0 - kVcFeedAheadUs - 100000; t <= t_end; t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        while (next_frame < st->n_windows &&
               t >= st->t0 + (int64_t)next_frame * st->win_us - kVcFeedAheadUs) {
            push_motion(0, (uint8_t)((st->seq0 + next_frame) & 7),
                        &st->segs[next_frame]);
            ++next_frame;
        }
        while (next_sync < st->n_windows &&
               t >= st->t0 + (int64_t)next_sync * st->win_us -
                       SHOW_SYNC_LEAD_US) {
            push_sync_t(st->t0 + (int64_t)next_sync * st->win_us, 1000,
                        (uint8_t)(st->win_us / 1000),
                        (uint8_t)(st->seq0 + next_sync));
            ++next_sync;
        }
        fly_loop::AppState s;
        s.tmc_ready = fly_loop::kTmcAll;
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
        if (playback::fault_flags() != 0) st->faulted = true;
        if (t >= st->t0 && st->n_samples < kVcMaxSamples) {
            st->sample_t[st->n_samples] = t;
            st->sample_p[st->n_samples] = mc_eval(0, t);
            ++st->n_samples;
        }
    }
}

/* Smoothness of a sampled run: no step may jump further than a policy-speed
 * 2 ms slice allows, and the motion is monotone toward the target (the
 * rest-to-rest cubic does not overshoot). */
static int vc_assert_smooth(const vc_stream_t *st, int32_t from, int32_t to) {
    const int dir = (to >= from) ? 1 : -1;
    for (int i = 1; i < st->n_samples; ++i) {
        const int32_t dp = st->sample_p[i] - st->sample_p[i - 1];
        /* |v| <= MC_TRANSITION_V_MAX_UM_S over 2 ms is 600 um; allow the
         * 30.5 um position code plus jitter, far below any profile jump. */
        ASSERT(dp * dp <= 2000 * 2000);
        /* Monotone toward the target once moving (small deadband for the
         * quantisation of the final approach). */
        if (dir > 0)
            ASSERT(st->sample_p[i] >= st->sample_p[i - 1] - 2);
        else
            ASSERT(st->sample_p[i] <= st->sample_p[i - 1] + 2);
    }
    return 0;
}

/* VC4 — playlist concatenation: animation 1 (static at P1) then animation 2
 * (static at P2), a boundary delta of P2-P1.  No JOIN/UNDERRUN/FOLLOWING
 * fault; the axis converges from P1 to P2 within D + margin; the motion is
 * smooth; animation 2's timeline stays continuous (the axis is never
 * re-seeded — it keeps its known position across the boundary). */
static int test_vc4_playlist_concatenation(void) {
    constexpr int64_t kWin = 30000;
    constexpr int64_t t0 = 200000;          /* 200 ms, room to feed ahead */
    constexpr int kN1 = 5;                  /* animation 1 windows */
    constexpr int kN2 = 170;                /* animation 2 windows (D+margin) */
    constexpr int32_t p1 = 1000000;
    constexpr int32_t p2 = 1500000;

    reset_all(1000);
    s_board_id = 0;
    s_owns_field = true;
    vc_map_pos0();
    vc_seed_axis0(p1);                      /* axis 0 starts on animation 1 */

    static mc_segment_t segs[kN1 + kN2];
    for (int i = 0; i < kN1; ++i) segs[i] = seg_at(p1, 0);
    for (int i = kN1; i < kN1 + kN2; ++i) segs[i] = seg_at(p2, 0);

    vc_stream_t st = {};
    st.t0 = t0;
    st.win_us = kWin;
    st.n_windows = kN1 + kN2;
    st.seq0 = 1;
    st.segs = segs;
    const int64_t boundary = t0 + (int64_t)kN1 * kWin;
    vc_run(&st, t0 + (int64_t)(kN1 + kN2) * kWin);

    ASSERT(!st.faulted);
    ASSERT(playback::fault_flags() == 0);

    /* The axis sat on P1 through animation 1 (seeded there, frame there). */
    int first_after = -1;
    for (int i = 0; i < st.n_samples; ++i) {
        if (st.sample_t[i] >= boundary + 20000) { first_after = i; break; }
    }
    ASSERT(first_after >= 0);
    ASSERT(st.sample_p[first_after] < p1 + 5000);   /* not yet jumped to P2 */

    /* Converged onto P2 by the 4 s policy landing plus the 20 ms sample
     * margin (4.02 s), and stayed there. */
    const int64_t land = boundary + 4020000;
    int idx_land = -1, idx_end = st.n_samples - 1;
    for (int i = 0; i < st.n_samples; ++i)
        if (st.sample_t[i] >= land) { idx_land = i; break; }
    ASSERT(idx_land >= 0);
    ASSERT(st.sample_p[idx_land] > p2 - 2000);
    ASSERT(st.sample_p[idx_end] > p2 - 2000);

    /* Smooth and monotone across the whole boundary crossing. */
    ASSERT(vc_assert_smooth(&st, p1, p2) == 0);
    return 0;
}

/* VC5 — in-sync playlist: animation 2 starts exactly where animation 1 ends
 * (zero delta).  No correction starts; the axis follows the frames exactly —
 * it never leaves P1, so there is no profile deviation to smooth. */
static int test_vc5_in_sync_is_immediate(void) {
    constexpr int64_t kWin = 30000;
    constexpr int64_t t0 = 200000;
    constexpr int kN = 120;
    constexpr int32_t p = 1000000;

    reset_all(1000);
    s_board_id = 0;
    s_owns_field = true;
    vc_map_pos0();
    vc_seed_axis0(p);                      /* axis 0 on the (single) position */

    static mc_segment_t segs[kN];
    for (int i = 0; i < kN; ++i) segs[i] = seg_at(p, 0);

    vc_stream_t st = {};
    st.t0 = t0;
    st.win_us = kWin;
    st.n_windows = kN;
    st.seq0 = 1;
    st.segs = segs;
    vc_run(&st, t0 + (int64_t)kN * kWin);

    ASSERT(!st.faulted);
    ASSERT(playback::fault_flags() == 0);
    /* The axis never left P1: zero delta means no correction starts, so
     * the sampled trajectory is the flat frame line to within the code. */
    for (int i = 0; i < st.n_samples; ++i) {
        ASSERT(st.sample_p[i] > p - 200 && st.sample_p[i] < p + 200);
    }
    return 0;
}

/* VC6 — arbitrary start: the axis is seeded well away from the animation's
 * first position and START runs animation 1.  The axis converges onto the
 * frame within D + margin, smoothly, with no fault. */
static int test_vc6_arbitrary_start(void) {
    constexpr int64_t kWin = 30000;
    constexpr int64_t t0 = 200000;
    constexpr int kN = 180;
    constexpr int32_t p_seed = 800000;
    constexpr int32_t p1 = 1500000;

    reset_all(1000);
    s_board_id = 0;
    s_owns_field = true;
    vc_map_pos0();
    vc_seed_axis0(p_seed);                 /* arbitrary, away from the frame */

    static mc_segment_t segs[kN];
    for (int i = 0; i < kN; ++i) segs[i] = seg_at(p1, 0);

    vc_stream_t st = {};
    st.t0 = t0;
    st.win_us = kWin;
    st.n_windows = kN;
    st.seq0 = 1;
    st.segs = segs;
    vc_run(&st, t0 + (int64_t)kN * kWin);

    ASSERT(!st.faulted);
    ASSERT(playback::fault_flags() == 0);

    /* The first sample (t0, the window that starts the correction) is
     * still near the seed; by the computed policy landing plus a 20 ms
     * sample margin the axis is on the frame and stays. */
    ASSERT(st.n_samples > 0);
    ASSERT(st.sample_p[0] < p_seed + 5000);
    int32_t dur = 0;
    ASSERT(mc_correction_duration(p_seed - p1, 0, &dur) == 0);
    const int64_t land = t0 + dur + 20000;
    int idx_land = -1;
    for (int i = 0; i < st.n_samples; ++i)
        if (st.sample_t[i] >= land) { idx_land = i; break; }
    ASSERT(idx_land >= 0);
    ASSERT(st.sample_p[idx_land] > p1 - 2000);
    ASSERT(st.sample_p[st.n_samples - 1] > p1 - 2000);

    ASSERT(vc_assert_smooth(&st, p_seed, p1) == 0);
    return 0;
}

/* VC7 — the real bench take over the virtual bus.  sine_60s.hbp (120 balls,
 * 2000 windows × 30 ms) is streamed exactly the way show_player does it —
 * motion frames kLookaheadUs ahead of their window, the sync SHOW_SYNC_LEAD_US
 * ahead, seq = window & 0xFF, tag = window & 7 — into one node that owns
 * positions 0..3, with the axes in the bench's `openrange` state (homed, step
 * counters zeroed).  The bench faults FOLLOWING at ~14 s wall (~window 312);
 * this replay must reproduce it through production code only. */
static int test_vc7_sine60_bench_fault(void) {
    std::vector<uint8_t> file = load_sine60();
    ASSERT(!file.empty());  /* the bench take ships with the tree */

    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err)) == 0);
    ASSERT(hbp.balls >= 4);

    reset_all(1000);
    s_board_id = 0;
    s_owns_field = true;

    /* The node drives positions 0..3 (the bench board's four motors). */
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);

    /* The panel's stored geometry and reported take extent scale the take
     * down to the stroke (FR-MOT-017).  The bench stroke is shorter than
     * sine_60s.hbp's authored extent, so the take is scaled. */
    int32_t take_lo = 0, take_hi = 0;
    show_hbp_position_range(&hbp, &take_lo, &take_hi);
    ASSERT(take_hi > 0);
    playback::set_geometry(0, 2900);
    playback::set_take_extent((uint32_t)take_hi);

    /* openrange: every axis homed, step counters zeroed (not a physical
     * position).  The seed folds the zeroed counter at the commissioned span. */
    s_ctrl.homed_mask = 0x0F;
    for (int i = 0; i < 4; ++i) {
        stub::set_position((uint8_t)i, 0);
        mc_set_axis_steps_per_mm_q16((uint8_t)i, MC_STEPS_PER_MM_Q16);
    }

    const int64_t t0 = 200000;                 /* window 0's T in wall clock */
    const int64_t win_us = (int64_t)hbp.window_ms * 1000;
    const int64_t feed_ahead = 5000000;        /* show_player kLookaheadUs */
    const int windows = hbp.window_count;

    int next_frames = 0, next_sync = 0;
    bool faulted = false;
    int64_t fault_t = 0;

    for (int64_t t = t0 - feed_ahead - 100000;
         t <= t0 + (int64_t)windows * win_us && !faulted; t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));

        /* Motion frames kLookaheadUs ahead, only the owned positions. */
        while (next_frames < windows &&
               t >= t0 + (int64_t)next_frames * win_us - feed_ahead) {
            show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
            const int count = show_plan_window(
                &hbp, next_frames, t0 + (int64_t)next_frames * win_us,
                (uint8_t)(next_frames & 0xFF), plan, SHOW_MAX_WINDOW_FRAMES);
            ASSERT(count > 0);
            for (int i = 1; i < count && i <= 4; ++i)
                queue_frame(plan[i].id, 8, plan[i].data);
            ++next_frames;
        }
        /* The sync SHOW_SYNC_LEAD_US ahead, after this window's frames. */
        while (next_sync < windows &&
               t >= t0 + (int64_t)next_sync * win_us - SHOW_SYNC_LEAD_US) {
            show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
            const int count = show_plan_window(
                &hbp, next_sync, t0 + (int64_t)next_sync * win_us,
                (uint8_t)(next_sync & 0xFF), plan, SHOW_MAX_WINDOW_FRAMES);
            ASSERT(count > 0);
            queue_frame(plan[0].id, 8, plan[0].data);
            ++next_sync;
        }

        fly_loop::AppState s;
        s.tmc_ready = fly_loop::kTmcAll;
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
        if (playback::fault_flags() != 0) {
            faulted = true;
            fault_t = t;
        }
    }

    if (faulted) {
        std::printf(
            "VC7 fault: wall=%.3fs master=%.3fs window~%d flags=0x%02X "
            "where=%u seq=%u pending=%u,%u,%u,%u\n",
            (fault_t) / 1e6, (fault_t - t0) / 1e6,
            (int)((fault_t - t0) / win_us), (unsigned)playback::fault_flags(),
            (unsigned)playback::fail_where(),
            (unsigned)playback::last_seq(),
            (unsigned)playback::fail_pending(0),
            (unsigned)playback::fail_pending(1),
            (unsigned)playback::fail_pending(2),
            (unsigned)playback::fail_pending(3));
    } else {
        std::printf("VC7 no fault over %d windows\n", windows);
    }

    /* The bench reproduces a FOLLOWING fault; the replay must too.  Against
     * the unfixed code this assertion FAILS (the fault fires), which is the
     * repro; the fix makes the take play clean. */
    ASSERT(!faulted);
    ASSERT(playback::fault_flags() == 0);
    return 0;
}

static int reg_vc1 = add_test("VC1 golden take over virtual CAN",
                              test_vc1_golden_take_over_bus);
static int reg_vc2 = add_test("VC2 resend stale same-tag window",
                              test_vc2_resend_stale_tag);
static int reg_vc3 = add_test("VC3 home frame uniform",
                              test_vc3_home_frame_uniform);
static int reg_c1 = add_test("C1 seed axes from step counter at show start",
                             test_c1_seed_axes_at_show_start);
static int reg_vc4 = add_test("VC4 playlist concatenation over virtual CAN",
                              test_vc4_playlist_concatenation);
static int reg_vc5 = add_test("VC5 in-sync playlist is immediate",
                              test_vc5_in_sync_is_immediate);
static int reg_vc6 = add_test("VC6 arbitrary start position over virtual CAN",
                              test_vc6_arbitrary_start);
static int reg_vc7 = add_test("VC7 sine_60s bench take over virtual CAN",
                              test_vc7_sine60_bench_fault);