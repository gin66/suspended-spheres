/* test_e2e_stroke.cpp — todo/40 + todo/41 over a virtual CAN bus.
 *
 * E2E tier: the production panel planner (show_plan_window / the HBP wire
 * format), the production node loop (fly_loop::iterate) and the production
 * playback + motion_core, over a queue of raw CAN frames. The only doubles
 * are the CAN queue, the BSP register file and the TMC UART simulator — the
 * overtemperature case (ES4) runs the production tmc2209 read path on the
 * uart_sim responder and the production fly_safety thermal policy, because a
 * bench run does not overheat and the fault exists only as a host injection.
 *
 * Separate starts (work/40-41-orchestration.md):
 *   ES1 — no range: a golden take on the bus issues no steps.
 *   ES2 — range defined, take fits: the take plays its authored millimetres.
 *   ES3 — range defined, take larger: one scale-down puts the take's max on
 *          the stroke, speeds included.
 *   ES4 — animating: already double-homed, inside a stream; arbitrary
 *          position requests keep the stream running inside the measured
 *          range, the maximum speed and the maximum acceleration; the same
 *          case injects the overtemperature status over UART mid-stream.
 *
 * ES1–ES3 fail on the tree that plays the 2000 mm authoring scale as a
 * stroke; ES4 fails on the tree that faults (MC_FAULT_RANGE) a streamed
 * request past the band instead of holding it.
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
#include "tmc2209.h"
#include "tmc_log.h"
#include "tmc_regs.h"
#include "test_list.h"
#include "uart_sim.h"

#include "bsp_pc.h"

#include <stdio.h>
#include <string.h>
#include <vector>

namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;
fly_loop::AppState s_state;

/* ---- the wire: an ordered queue of raw CAN frames ---------------------- */

constexpr uint32_t kMaxFrames = 4096;
fly_loop::RawFrame s_frames[kMaxFrames];
uint32_t s_frame_count = 0;
uint32_t s_frame_at = 0;

void queue_frame(uint16_t id, const uint8_t data[8]) {
    if (s_frame_count >= kMaxFrames) return;
    fly_loop::RawFrame& f = s_frames[s_frame_count++];
    f.id = id;
    f.dlc = 8;
    for (int i = 0; i < 8; ++i) f.data[i] = data[i];
}

void push_sync(int64_t t_us, uint16_t dt_us, uint8_t n, uint8_t seq) {
    mc_sync_t sync = {};
    sync.t_us_low = (uint32_t)t_us;
    sync.dt_us = dt_us;
    sync.n = n;
    sync.seq = seq;
    uint8_t data[8];
    mc_pack_sync(&sync, data);
    queue_frame((uint16_t)mc_id_make(0, MC_TYPE_SYNC), data);
}

void push_motion(int position, uint8_t tag, const mc_segment_t* seg) {
    uint8_t data[8];
    mc_pack_frame(0, seg, data);
    queue_frame((uint16_t)mc_id_motion(mc_position_field(position), tag),
                data);
}

/* The panel reports the take extent with PARAM sub-command 8 (MC_PARAM_TAKE,
 * motion_streaming_whitepaper.md §4.5): [0]=8, [1..4] take max in µm (u32
 * LE), [5] seq, [6..7] 0. The bytes are laid out here by hand so this file
 * compiles against the tree before the constant exists; the production
 * pack/unpack is covered by the payload tests. */
void push_take_extent(uint32_t take_max_um, uint8_t seq) {
    uint8_t data[8] = {};
    data[0] = 8;
    data[1] = (uint8_t)(take_max_um & 0xFFu);
    data[2] = (uint8_t)((take_max_um >> 8) & 0xFFu);
    data[3] = (uint8_t)((take_max_um >> 16) & 0xFFu);
    data[4] = (uint8_t)((take_max_um >> 24) & 0xFFu);
    data[5] = seq;
    queue_frame((uint16_t)mc_id_make(0, MC_TYPE_PARAM), data);
}

/* ---- the node's Runtime: fakes at the hardware boundary ----------------- */

int s_board_id = 0;
bool s_owns_field = true;
int32_t s_axis_current[4];
uint8_t s_diag_mask = 0;
uint8_t s_diag_level = 0;

bool s_geometry_valid = false;
uint16_t s_l_axis_0p1mm[4] = {};

void service_can(void*) {}
bool next_frame(void*, fly_loop::RawFrame* out) {
    if (s_frame_at >= s_frame_count) return false;
    *out = s_frames[s_frame_at++];
    return true;
}
int board_id(void*) { return s_board_id; }
bool take_reidentify(void*) { return false; }
bool owns_motion_field(void*, int field) {
    return s_owns_field && field >= 0 && field < 4;
}
bool send_can(void*, int, const uint8_t*, uint8_t) { return true; }
const mc_geometry_t* geometry(void*) {
    static mc_geometry_t g = {};
    if (!s_geometry_valid) return &g;
    g.top_margin_0p1mm = 100;
    g.bottom_margin_0p1mm = 200;
    g.l_min_0p1mm = 20000;
    for (int i = 0; i < 4; ++i) g.l_axis_0p1mm[i] = s_l_axis_0p1mm[i];
    return &g;
}
void poll_console(void*) {}
bool take_reinit(void*) { return false; }
void axis_input(void*, uint8_t axis, fly_loop::AxisInput* out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    out->current_steps = s_axis_current[axis];
}
uint8_t take_diag(void*) { return s_diag_mask; }
uint8_t diag_level(void*) { return s_diag_level; }
uint8_t supply_lost(void*) { return 0; }
void tmc_poll(void*, uint32_t) {}
uint8_t tmc_begin(void*) { return fly_loop::kTmcAll; }
int mcu_temp(void*) { return 25; }
void log_line(void*, const char*) {}
bool console_stats(void*) { return false; }
uint8_t thermal_sample_fake(void*, uint8_t, uint8_t* ot, uint8_t* otpw,
                            uint8_t* fault) {
    *ot = 0;
    *otpw = 0;
    *fault = 0;
    return 0;
}
void status_poll_fake(void*, uint8_t) {}
void set_motion_lock(void*, bool) {}

const fly_loop::Runtime kRuntime = {
    nullptr,        service_can,     next_frame,     board_id,
    send_can,       geometry,        take_reidentify, owns_motion_field,
    axis_input,     poll_console,    take_reinit,    take_diag,
    supply_lost,    tmc_poll,        tmc_begin,      mcu_temp,
    log_line,       console_stats,   diag_level,     thermal_sample_fake,
    status_poll_fake,               set_motion_lock,
};

/* ES4 runs the production TMC read path: the thermal sample refreshes
 * DRV_STATUS through tmc2209 (on the uart_sim line) exactly like
 * rp2040 main.cpp's rt_thermal_sample, so the overtemperature injection is
 * classified by the production policy, not by a test fake. */
uart_sim::Sim s_sim;

uint8_t thermal_sample_tmc(void*, uint8_t mask, uint8_t* ot, uint8_t* otpw,
                           uint8_t* fault) {
    uint8_t fresh = 0;
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        const uint8_t bit = (uint8_t)(1u << i);
        if ((mask & bit) != 0 && tmc2209::refreshDrvStatus(i)) fresh |= bit;
    }
    *ot = tmc2209::otMask();
    *otpw = tmc2209::otpwMask();
    *fault = tmc2209::driverFaultMask();
    return fresh;
}
void status_poll_tmc(void*, uint8_t axis) { tmc2209::refreshDrvStatus(axis); }
void tmc_poll_real(void*, uint32_t now_ms) { tmc2209::poll(now_ms); }
uint8_t tmc_begin_real(void*) { return tmc2209::begin(); }

const fly_loop::Runtime kRuntimeTmc = {
    nullptr,        service_can,     next_frame,     board_id,
    send_can,       geometry,        take_reidentify, owns_motion_field,
    axis_input,     poll_console,    take_reinit,    take_diag,
    supply_lost,    tmc_poll_real,   tmc_begin_real, mcu_temp,
    log_line,       console_stats,   diag_level,     thermal_sample_tmc,
    status_poll_tmc,               set_motion_lock,
};

void set_posmap(int positions[4]) {
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i)
        map.position[i] = positions[i] >= 0 ? (uint8_t)positions[i]
                                            : MC_POS_UNASSIGNED;
    map.seq = 1;
    playback::set_posmap(map);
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
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_set_axis_span_um(i, 0);
        mc_set_axis_floor_um(i, 0);
        mc_set_axis_hw_sign(i, 1);
        mc_set_axis_steps_per_mm_q16(i, MC_STEPS_PER_MM_Q16);
    }
    mc_core_reset();
    s_frame_count = 0;
    s_frame_at = 0;
    s_board_id = 0;
    s_owns_field = true;
    s_diag_mask = 0;
    s_diag_level = 0;
    s_geometry_valid = false;
    for (int i = 0; i < 4; ++i) {
        s_l_axis_0p1mm[i] = 0;
        s_axis_current[i] = 0;
    }
    s_state = fly_loop::AppState{};
    s_state.tmc_ready = fly_loop::kTmcAll;
}

std::vector<uint8_t> load_golden(void) {
    std::vector<uint8_t> buf;
#ifdef SHOW_GOLDEN_HBP
    FILE* f = fopen(SHOW_GOLDEN_HBP, "rb");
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

/* A join-safe ramp segment: p0 in µm, the window advance in codes. */
mc_segment_t seg_ramp(int32_t p0_um, int32_t d_code, int64_t tseg_us) {
    mc_segment_t s = {};
    s.p0 = mc_um_to_code(p0_um);
    const int32_t d_um = mc_code_to_um((uint16_t)d_code);
    s.v0 = mc_speed_encode((int32_t)((int64_t)d_um * 1000000 / tseg_us));
    s.a0 = 0;
    s.j = 0;
    return s;
}

/* Home axis 0 conceptually: the wiring seeds it from the step counter, so
 * park the counter at p_um with the bench wiring sign (-1). */
void seed_axis0(int32_t p_um) {
    s_ctrl.homed_mask = 0x01;
    s_ctrl.axis_up_sign[0] = -1;
    mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16);
    stub::set_position(0, mc_um_to_steps_axis(0, p_um));
}

/* The sampled outcome of one synthetic take (see es_run_take). */
struct es_result_t {
    int64_t last_t = 0;
    int32_t last_p = 0;
    int32_t max_p = 0;
    int32_t max_v = 0;
    bool faulted = false;
    int samples = 0;
};

/* Drive one synthetic take over the bus at the panel's cadence and sample
 * mc_eval(0, t) every 2 ms. Returns the last sample, the maximum position
 * and the maximum commanded speed (µm/s, Δ of the cumulative steps the
 * steppers were told to take, between consecutive 2 ms samples).  The
 * commanded steps, not the mc_eval reference, are the speed probe: the
 * reference briefly reports the next window's p0 from its sync until the
 * window time (mc_eval clamps a negative tau to 0), which is a reference
 * artifact, not motion. */
void es_run_take(int64_t t0, int64_t win_us, const mc_segment_t* segs,
                 int n_windows, es_result_t* out) {
    constexpr int64_t kFeedAheadUs = 5000000;
    out->max_p = INT32_MIN;
    int next_frame = 0, next_sync = 0;
    int32_t prev_pc = 0;
    bool have_pc = false;
    const int64_t t_end = t0 + (int64_t)n_windows * win_us + 20000;
    for (int64_t t = t0 - kFeedAheadUs - 100000; t <= t_end; t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        while (next_frame < n_windows &&
               t >= t0 + (int64_t)next_frame * win_us - kFeedAheadUs) {
            push_motion(0, (uint8_t)(next_frame & 7), &segs[next_frame]);
            ++next_frame;
        }
        while (next_sync < n_windows &&
               t >= t0 + (int64_t)next_sync * win_us - SHOW_SYNC_LEAD_US) {
            push_sync(t0 + (int64_t)next_sync * win_us, 1000,
                      (uint8_t)(win_us / 1000), (uint8_t)next_sync);
            ++next_sync;
        }
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
        if (playback::fault_flags() != 0) out->faulted = true;
        if (t >= t0) {
            const int32_t p = mc_eval(0, t);
            out->last_t = t;
            out->last_p = p;
            ++out->samples;
            if (p > out->max_p) out->max_p = p;
            /* The commanded position: cumulative steps the steppers were
             * told to take, in convention µm. */
            const int32_t pc =
                mc_steps_to_um_axis(0, playback_fake::total_steps[0]);
            if (have_pc) {
                const int32_t v = (pc - prev_pc) * 1000 / 2;
                if (v > out->max_v) out->max_v = v;
            }
            prev_pc = pc;
            have_pc = true;
        }
    }
}

/* ------------------------------------------------------------------ */
/* ES1 — no range: a golden take on the bus issues no steps.           */
/* ------------------------------------------------------------------ */

static int test_es1_no_range_zero_steps(void) {
    std::vector<uint8_t> file = load_golden();
    /* A missing fixture fails: it must not silently skip (quality check). */
    ASSERT(!file.empty());

    reset_all(1000);
    int positions[4] = {0, 1, 2, 3};
    set_posmap(positions);
    /* No geometry, no span: the node has no range. */

    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err,
                          sizeof(err)) == 0);
    ASSERT(hbp.balls >= 4);

    /* Two windows through the production panel planner, on the bus. */
    const int windows = hbp.window_count < 2 ? hbp.window_count : 2;
    for (int w = 0; w < windows; ++w) {
        show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
        const int count = show_plan_window(&hbp, w, (int64_t)w * 30000,
                                           (uint8_t)(w & 0xFF), plan,
                                           SHOW_MAX_WINDOW_FRAMES);
        ASSERT(count > 0);
        for (int i = 1; i < count && i <= 4; ++i)
            queue_frame(plan[i].id, plan[i].data);
        queue_frame(plan[0].id, plan[0].data);
    }

    for (int64_t t = -1000000; t <= 2000000; t += 2000) {
        playback_fake::now_us = 100000 + t;
        stub::set_now_ms(1000 + (uint32_t)((t + 1000000) / 1000));
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
    }
    ASSERT(playback_fake::timed_calls == 0);
    ASSERT(!playback::active());
    ASSERT(playback::fault_flags() == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/* ES2 — range defined, the take fits: it plays its authored millimetres.
 * The panel reports the 1200 mm take extent; the stroke is 1450 mm.   */
/* ------------------------------------------------------------------ */

static int test_es2_fitting_take_authored_mm(void) {
    constexpr int kWin = 30;          /* ms */
    constexpr int kDCode = 257;       /* 153 * 257 = 39321 = 0.6 * 65535 */
    constexpr int kN = 153;           /* 4.59 s at 30 ms */
    constexpr int32_t kTakeUm = 1200000;

    reset_all(1000);
    s_geometry_valid = true;
    for (int i = 0; i < 4; ++i) s_l_axis_0p1mm[i] = 14500;  /* 1450 mm */
    int positions[4] = {0, -1, -1, -1};  /* this node drives position 0 */
    set_posmap(positions);
    playback::set_geometry(0, 14500);    /* the panel's PARAM/GEOMETRY */
    seed_axis0(0);

    /* The take: 0 -> 1200 mm, one window of 257 codes per step. */
    static mc_segment_t segs[kN];
    const int32_t d_um = mc_code_to_um(kDCode);
    for (int k = 0; k < kN; ++k)
        segs[k] = seg_ramp((int32_t)((int64_t)k * d_um), kDCode, 30000);
    ASSERT(mc_code_to_um((uint16_t)(kN * kDCode)) >= kTakeUm - 2000);

    push_take_extent(kTakeUm, 0);

    es_result_t r = {};
    es_run_take(200000, 30000, segs, kN, &r);
    ASSERT(!r.faulted);
    ASSERT(playback::fault_flags() == 0);
    ASSERT(r.samples > 1000);
    /* Authored millimetres: the final position is the file's 1200 mm. */
    ASSERT(r.last_p > kTakeUm - 500 && r.last_p < kTakeUm + 500);
    ASSERT(r.max_p <= 1450000 + 500);
    return 0;
}

/* ------------------------------------------------------------------ */
/* ES3 — range defined, the take is larger: one scale-down (speeds
 * included) puts the take's max on the stroke. The take spans ~1762 mm
 * on a 1450 mm stroke.  The window cadence keeps the scaled window
 * speed (1.45 m / (kN * 30 ms) = 292.9 mm/s) inside the transition
 * policy maximum, the regime a real take is authored in.            */
/* ------------------------------------------------------------------ */

static int test_es3_larger_take_scales_to_stroke(void) {
    constexpr int kDCode = 350;
    constexpr int kN = 165;           /* 165 * 350 = 57750 codes */
    constexpr int32_t kSpanUm = 1450000;
    constexpr int64_t kWinUs = 30000;

    reset_all(1000);
    s_geometry_valid = true;
    for (int i = 0; i < 4; ++i) s_l_axis_0p1mm[i] = 14500;
    int positions[4] = {0, -1, -1, -1};
    set_posmap(positions);
    playback::set_geometry(0, 14500);
    seed_axis0(0);

    static mc_segment_t segs[kN];
    const int32_t d_um = mc_code_to_um(kDCode);
    for (int k = 0; k < kN; ++k)
        segs[k] = seg_ramp((int32_t)((int64_t)k * d_um), kDCode, kWinUs);
    /* The panel reports the take's true extent (show_hbp_position_range). */
    const int32_t take_max_um = mc_code_to_um((uint16_t)(kN * kDCode));
    ASSERT(take_max_um > kSpanUm + 100000);  /* not vacuous */

    push_take_extent((uint32_t)take_max_um, 0);

    es_result_t r = {};
    es_run_take(200000, 30000, segs, kN, &r);
    ASSERT(!r.faulted);
    ASSERT(playback::fault_flags() == 0);
    /* Inside the stroke at every sample ... */
    ASSERT(r.max_p <= kSpanUm + 500);
    /* ... and scaled down to it: the take's max lands on the stroke. */
    ASSERT(r.last_p > kSpanUm - 500 && r.last_p < kSpanUm + 500);
    /* Smaller than the authored travel. */
    ASSERT(r.last_p < take_max_um - 100000);
    /* Speeds included: the same scale that shrinks p shrinks v.  The
     * authored cadence is d_um per 30 ms window (~356.0 mm/s); scaled by
     * L_min/take_max the commanded stream runs near 292.9 mm/s (the
     * 2 ms sampling adds one step of quantisation, ≈ ±5 mm/s).  The
     * playback accept path never clamps v0 — mc_trajectory_push checks
     * the position range and the accel floor only — so a tree that
     * scales p0 but drops the v0/a0/j scale would run the authored
     * cadence here (todo/41 quality finding; E-TKE catches it at the
     * unit level, this is the end-to-end confirmation). */
    const int64_t v_authored = (int64_t)d_um * 1000000 / kWinUs;
    const int64_t v_scaled = v_authored * kSpanUm / take_max_um;
    ASSERT(r.max_v > (int32_t)(v_scaled - 20000));   /* the scaled cadence ran */
    ASSERT(r.max_v < (int32_t)(v_authored - 20000)); /* not the authored one */
    return 0;
}

/* ------------------------------------------------------------------ */
/* ES4 — animating: already double-homed, inside a stream. Arbitrary
 * position requests keep the stream running; every commanded sample
 * stays inside the measured range, the maximum speed and the maximum
 * acceleration. Then the overtemperature injection: DIAG held and the OT
 * status over the production tmc2209/UART read path stops the stream.  */
/* ------------------------------------------------------------------ */

static int test_es4_arbitrary_requests_and_overtemp(void) {
    constexpr int64_t kWin = 30000;         /* 30 ms windows */
    constexpr int32_t kSpanUm = 1450000;    /* the measured range */
    constexpr int32_t kHoldUm = 700000;     /* the slow choreography */
    constexpr int kNHold = 100;             /* 3 s of hold */
    constexpr int kNRamp = 60;              /* 1.8 s ramp past the stroke */
    /* The sustain outlasts the adjustment time constant (~4 s, up to the
     * 30 s ceiling): the setpoint at any landing is a request past the
     * measured range for the whole phase. */
    constexpr int kNSustain = 300;          /* 9 s at the far request */
    constexpr int kNEnd = 100;              /* 3 s back on the hold */
    constexpr int kTotal = kNHold + kNRamp + kNSustain + kNEnd;
    /* The configured limits the commanded motion must stay inside:
     * MC_TRANSITION_V_MAX_UM_S (300 mm/s) and MC_TRANSITION_A_MAX_UM_S2
     * (1.5 m/s²) are the motion_core policy maxima. The sample bounds add
     * one step of quantisation (39.3 µm per 2 ms) and the 200 ms window
     * adds the sample noise. */
    constexpr int32_t kVMax = MC_TRANSITION_V_MAX_UM_S;
    constexpr int32_t kVBound = kVMax + 20000;
    constexpr int32_t kABound = MC_TRANSITION_A_MAX_UM_S2 * 200 / 1000 +
                                40000;

    reset_all(1000);
    s_geometry_valid = true;
    for (int i = 0; i < 4; ++i) s_l_axis_0p1mm[i] = 14500;
    int positions[4] = {0, -1, -1, -1};
    set_posmap(positions);
    /* Identity mapping: no PARAM/GEOMETRY, no take extent. */
    seed_axis0(kHoldUm);  /* already double-homed, seated on the hold */

    /* Bind the TMC UART simulator and bring the drivers up through the
     * production tmc2209 code, exactly like test_tmc2209. */
    s_sim.reset();
    s_sim.enable_tmc_responder(true);
    bsp_pc::bind(&s_sim);
    tmc2209::set_log_sink(nullptr);
    ASSERT(tmc2209::begin() == fly_loop::kTmcAll);

    static mc_segment_t segs[kTotal];
    const uint16_t hold_code = mc_um_to_code(kHoldUm);
    for (int k = 0; k < kTotal; ++k) {
        mc_segment_t s = {};
        if (k < kNHold) {
            s.p0 = hold_code;
        } else if (k < kNHold + kNRamp) {
            /* Arbitrary position requests: a ramp from the hold to the
             * far end of the wire scale, at rest. */
            const int32_t frac =
                (int32_t)(k - kNHold + 1) * 100 / (int32_t)kNRamp;
            s.p0 = (uint16_t)(hold_code +
                              (int32_t)(65535 - hold_code) * frac / 100);
        } else if (k < kNHold + kNRamp + kNSustain) {
            /* The far request, sustained: 2000 mm on a 1450 mm range. */
            s.p0 = 65535;
        } else {
            /* Back on the hold: the stream resumes inside the range. */
            s.p0 = hold_code;
        }
        s.v0 = 0;
        s.a0 = 0;
        s.j = 0;
        segs[k] = s;
    }

    /* Sampled commanded position, speed and the 200 ms acceleration check. */
    static int32_t v_hist[16384];
    int n_v = 0;
    int64_t last_t = 0;
    int32_t last_p = 0;
    int timed_at_trip = -1;
    bool tripped = false;
    int next_frame = 0, next_sync = 0;
    const int64_t t0 = 200000;
    /* The injection lands inside the running stream: 1.5 s into the
     * sustained far request, so the overtemperature is handled while the
     * show plays. */
    const int64_t t_inject =
        t0 + (int64_t)(kNHold + kNRamp + 50) * kWin;

    bool phase2 = false;
    for (int64_t t = t0 - 5000000 - 100000; t <= t_inject + 2500000;
         t += 2000) {
        playback_fake::now_us = t;
        stub::set_now_ms(1000 + (uint32_t)(t / 1000));
        while (next_frame < kTotal &&
               t >= t0 + (int64_t)next_frame * kWin - 5000000) {
            push_motion(0, (uint8_t)(next_frame & 7), &segs[next_frame]);
            ++next_frame;
        }
        while (next_sync < kTotal &&
               t >= t0 + (int64_t)next_sync * kWin - SHOW_SYNC_LEAD_US) {
            push_sync(t0 + (int64_t)next_sync * kWin, 1000, 30,
                      (uint8_t)next_sync);
            ++next_sync;
        }

        fly_loop::iterate(stub::ops(), kRuntimeTmc, s_ctrl, s_state);

        /* Phase 2: hold DIAG and inject the overtemperature status. The
         * production read path classifies it and latches the emergency. */
        if (!phase2 && t >= t_inject) {
            phase2 = true;
            s_diag_level = 0x01;
            s_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 1);  /* OT */
        }

        ASSERT(playback::fault_flags() == 0);
        ASSERT(s_state.node_state != MC_STATUS_FAULT ||
               s_state.loop_state.thermal.latched);

        if (t >= t0 && t < t_inject) {
            /* The commanded position: the cumulative steps the steppers
             * were told to take, in convention µm. */
            const int32_t p =
                mc_steps_to_um_axis(0, playback_fake::total_steps[0]);
            ASSERT(p >= -200 && p <= kSpanUm + 200);
            if (last_t != 0) {
                const int32_t v = (p - last_p) * 1000 / 2;  /* µm/s per 2 ms */
                ASSERT(v >= -kVBound && v <= kVBound);
                if (n_v < 16384) v_hist[n_v++] = v;
                if (n_v > 100) {
                    const int32_t dv = v_hist[n_v - 1] - v_hist[n_v - 1 - 100];
                    ASSERT(dv >= -kABound && dv <= kABound);
                }
            }
            last_t = t;
            last_p = p;
        }

        /* The thermal trip: the stream stops and stays stopped. */
        if (!tripped && s_state.loop_state.thermal.latched) {
            tripped = true;
            timed_at_trip = playback_fake::timed_calls;
        }
        if (tripped) {
            ASSERT(playback_fake::timed_calls == timed_at_trip);
            ASSERT(!playback::active());
            ASSERT(s_state.node_state == MC_STATUS_FAULT);
        }
    }

    ASSERT(tripped);
    ASSERT(timed_at_trip >= 0);
    /* Not vacuous: the stream really ran before the injection. */
    ASSERT(timed_at_trip > 1000);
    bsp_pc::clear();
    return 0;
}

static int reg_es1 = add_test(
    "ES1 no range: a golden take on the bus issues no steps",
    test_es1_no_range_zero_steps);
static int reg_es2 = add_test(
    "ES2 fitting take plays its authored millimetres",
    test_es2_fitting_take_authored_mm);
static int reg_es3 = add_test(
    "ES3 larger take scales down to the stroke",
    test_es3_larger_take_scales_to_stroke);
static int reg_es4 = add_test(
    "ES4 animating: arbitrary requests held in band; overtemperature over "
    "UART stops the stream",
    test_es4_arbitrary_requests_and_overtemp);

}  // namespace