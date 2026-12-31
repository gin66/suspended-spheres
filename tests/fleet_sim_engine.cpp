#include "fleet_sim_engine.h"

#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "homing.h"
#include "motion_core.h"
#include "panel_core.h"
#include "pattern_core/pattern_core.h"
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

namespace fleet_sim {
namespace {

constexpr int kBoards = 30;
constexpr int kAxes = 4;
constexpr uint32_t kMaxFrames = 4096;
constexpr int64_t kFeedAheadUs = 5000000;

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;
fly_loop::AppState s_state;
fly_loop::RawFrame s_frames[kMaxFrames];
uint32_t s_frame_count;
uint32_t s_frame_at;
int s_board_id;
int32_t s_axis_current[4];
int32_t s_stroke_0p1mm;
int32_t s_axis_l_0p1mm[4];

void service_can(void *) {}
bool next_frame(void *, fly_loop::RawFrame *out) {
    if (s_frame_at >= s_frame_count) return false;
    *out = s_frames[s_frame_at++];
    return true;
}
int board_id(void *) { return s_board_id; }
bool take_reidentify(void *) { return false; }
bool owns_motion_field(void *, int field) {
    return field >= 0 && field < 4;
}
void queue_frame(uint16_t id, const uint8_t data[8]) {
    if (s_frame_count >= kMaxFrames) return;
    fly_loop::RawFrame &f = s_frames[s_frame_count++];
    f.id = id;
    f.dlc = 8;
    memcpy(f.data, data, 8);
}
bool send_can(void *, int id, const uint8_t *data, uint8_t dlc) {
    if (mc_id_type(id) == MC_TYPE_STATUS && dlc >= 8) {
        /* status is not needed by the simulation */
    }
    return true;
}
const mc_geometry_t *geometry(void *) {
    static mc_geometry_t g = {};
    g = {};
    g.top_margin_0p1mm = 0;
    g.bottom_margin_0p1mm = 0;
    g.l_min_0p1mm = (uint16_t)s_stroke_0p1mm;
    for (int i = 0; i < 4; ++i)
        g.l_axis_0p1mm[i] = (uint16_t)s_axis_l_0p1mm[i];
    return &g;
}
void poll_console(void *) {}
bool take_reinit(void *) { return false; }
void axis_input(void *, uint8_t axis, fly_loop::AxisInput *out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    out->current_steps = s_axis_current[axis];
}
uint8_t take_diag(void *) { return 0; }
uint8_t diag_level(void *) { return 0; }
uint8_t supply_lost(void *) { return 0; }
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
    return 0;
}
void status_poll(void *, uint8_t) {}
void set_motion_lock(void *, bool) {}

const fly_loop::Runtime kRuntime = {
    nullptr, service_can, next_frame, board_id, send_can, geometry,
    take_reidentify, owns_motion_field, axis_input, poll_console,
    take_reinit, take_diag, supply_lost, tmc_poll, tmc_begin, mcu_temp,
    log_line, console_stats, diag_level, thermal_sample, status_poll,
    set_motion_lock,
};

void reset_node(uint32_t now_ms) {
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
        mc_set_axis_steps_per_mm_q16(i, MC_STEPS_PER_MM_Q16);
    }
    mc_core_reset();
    s_frame_count = 0;
    s_frame_at = 0;
    s_state = fly_loop::AppState{};
    s_state.tmc_ready = fly_loop::kTmcAll;
    for (int i = 0; i < kAxes; ++i) {
        s_axis_current[i] = 0;
        mc_set_axis_steps_per_mm_q16(i, MC_STEPS_PER_MM_Q16);
        stub::set_position(i, 0);
    }
    s_ctrl.homed_mask = 0x0F;
}

int32_t pose_target_um(int pose, int ball, int cols, int rows, int stroke_mm) {
    const int col = ball % cols;
    const int row = ball / cols;
    const int32_t nominal = pc::pose_value_um(pose, col, row, cols, rows,
                                              200000, 512);
    if (pose == pc::POSE_CENTRE_PEAK) {
        const int32_t v = nominal;
        return v < 0 ? 0 : (v > 2000000 ? 2000000 : v);
    }
    const int64_t stroke_um = (int64_t)stroke_mm * 1000;
    int64_t v = (int64_t)nominal * stroke_um / 2000000;
    if (v < 0) v = 0;
    if (v > 2000000) v = 2000000;
    return (int32_t)v;
}

}  // namespace

bool run_pose(int pose_index, int transition_ms, int settle_ms, int stroke_mm,
              PoseResult *out, std::string *error) {
    if (out == nullptr) return false;
    if (transition_ms < 100) transition_ms = 4000;
    const int cols = 10, rows = 12;
    const int balls = cols * rows;
    PoseResult res;
    res.pose = pose_index;
    res.transitions_ms = transition_ms;
    res.settle_ms = settle_ms;
    res.stroke_mm = stroke_mm;
    res.cols = cols;
    res.rows = rows;
    res.target_um.resize(balls);
    for (int b = 0; b < balls; ++b)
        res.target_um[b] = pose_target_um(pose_index, b, cols, rows, stroke_mm);

    pc::AnimFile f;
    f.version = 1;
    f.cols = cols;
    f.rows = rows;
    f.dt_ms = 10;
    f.n = 3;
    const int gap_ms = (int)PC_POSE_GAP_CLOSING_MS;
    f.duration_ms = transition_ms + gap_ms;
    f.tier = pc::TIER_ORDINARY;
    f.base_um = 0;
    pc::Layer layer;
    layer.op = pc::OP_POSE;
    layer.pose = pose_index;
    layer.amplitude_um = 200000;
    layer.sigma_q8 = 512;
    f.layers.push_back(layer);

    pc::Trajectory traj = pc::bake(f);
    const int balls_grid = f.cols * f.rows;
    for (int fr = 0; fr < traj.frame_count; ++fr)
        for (int b = 0; b < balls_grid; ++b)
            traj.samples[(size_t)fr * balls_grid + b] = res.target_um[b];
    std::vector<uint8_t> hbp_bytes;
    if (!pc::encode_hbp(f, traj, &hbp_bytes, error)) return false;

    show_hbp_t hbp;
    char err[64];
    if (show_hbp_open(hbp_bytes.data(), hbp_bytes.size(), &hbp, err,
                      sizeof(err)) != 0) {
        if (error) *error = err;
        return false;
    }
    std::vector<std::vector<show_frame_t>> plans((size_t)hbp.window_count);
    for (int w = 0; w < hbp.window_count; ++w) {
        plans[(size_t)w].resize(SHOW_MAX_WINDOW_FRAMES);
        const int n = show_plan_window(&hbp, w, (int64_t)w * hbp.window_ms * 1000,
                                       (uint8_t)(w & 0xFF),
                                       plans[(size_t)w].data(),
                                       SHOW_MAX_WINDOW_FRAMES);
        if (n != balls + 1) {
            if (error) *error = "window plan failed";
            return false;
        }
    }

    const int window_us = hbp.window_ms * 1000;
    const int total_ms = transition_ms + gap_ms + settle_ms;
    const int64_t t0 = 200000;
    const int64_t t_end = t0 + (int64_t)total_ms * 1000;
    const int64_t sample_step_us = 100000;  /* 100 ms */
    const int frame_count = total_ms / 100 + 1;
    res.frames.resize((size_t)frame_count);
    for (int i = 0; i < frame_count; ++i)
        res.frames[(size_t)i].t_ms = i * 100;
    /* A ball's facts live in every frame it appears in. */
    for (int b = 0; b < balls; ++b) {
        for (int i = 0; i < frame_count; ++i) {
            BallSample &bs = res.frames[(size_t)i].balls[b];
            bs.assigned = true;
            bs.range_mm = stroke_mm;
            bs.homed = true;
        }
    }

    const int32_t stroke_um = stroke_mm * 1000;
    for (int board = 0; board < kBoards; ++board) {
        reset_node(1000);
        s_board_id = board;
        s_stroke_0p1mm = stroke_mm * 10;
        for (int a = 0; a < kAxes; ++a) s_axis_l_0p1mm[a] = s_stroke_0p1mm;
        mc_posmap_t map = {};
        for (int a = 0; a < kAxes; ++a) map.position[a] = (uint8_t)a;
        map.seq = 1;
        playback::set_posmap(map);
        playback::set_geometry(0, (uint16_t)s_stroke_0p1mm);
        uint32_t take_max = 0;
        for (int a = 0; a < kAxes; ++a) {
            const int p = board * kAxes + a;
            if ((uint32_t)res.target_um[p] > take_max)
                take_max = (uint32_t)res.target_um[p];
        }
        playback::set_take_extent(take_max);

        int next_frame = 0;
        int next_sync = 0;
        int64_t last_sample_t = -1;
        int32_t final_pos[kAxes] = {};
        bool board_fault = false;
        for (int64_t t = t0 - kFeedAheadUs - 100000; t <= t_end; t += 2000) {
            playback_fake::now_us = t;
            stub::set_now_ms(1000 + (uint32_t)(t / 1000));
            while (next_frame < hbp.window_count &&
                   t >= t0 + (int64_t)next_frame * window_us - kFeedAheadUs) {
                const std::vector<show_frame_t> &plan =
                    plans[(size_t)next_frame];
                for (int a = 0; a < kAxes; ++a) {
                    const int p = board * kAxes + a;
                    const show_frame_t &mf = plan[(size_t)(1 + p)];
                    /* The firmware CAN filter maps the field to the local
                     * axis; the PC playback BSP uses identity field->axis. */
                    const uint16_t id = (uint16_t)mc_id_motion(
                        a, (uint8_t)(next_frame & MC_WINDOW_MAX));
                    queue_frame(id, mf.data);
                }
                ++next_frame;
            }
            while (next_sync < hbp.window_count &&
                   t >= t0 + (int64_t)next_sync * window_us -
                            SHOW_SYNC_LEAD_US) {
                const show_frame_t &sf = plans[(size_t)next_sync][0];
                queue_frame(sf.id, sf.data);
                ++next_sync;
            }
            fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s_state);
            if (playback::fault_flags() != 0) board_fault = true;

            for (int a = 0; a < kAxes; ++a) {
                const int p = board * kAxes + a;
                const int32_t pos =
                    mc_steps_to_um_axis(a, playback_fake::total_steps[a]);
                if (t >= t0 && pos < -2000) res.out_of_stroke = true;
                if (t >= t0 && pos > stroke_um + 2000) res.out_of_stroke = true;
                if (t >= t0) final_pos[a] = pos;
                /* Record the sample at the 100 ms grid, once per bucket. */
                if (t >= t0 && (int64_t)t <
                        t0 + (int64_t)total_ms * 1000 + 1) {
                    const int idx = (int)((t - t0) / sample_step_us);
                    if (idx >= 0 && idx < frame_count &&
                        (t - t0) % sample_step_us < 2000) {
                        if (last_sample_t >= 0 && t - last_sample_t < 50000) {
                            /* keep the first 2 ms sample of this bucket */
                        } else {
                            last_sample_t = t;
                        }
                        if ((t - t0) - (int64_t)idx * sample_step_us < 2000) {
                            BallSample &bs =
                                res.frames[(size_t)idx].balls[p];
                            bs.pos_um = pos;
                            bs.homed =
                                (homing::homedMask(s_ctrl) &
                                 (uint8_t)(1u << a)) != 0;
                            bs.fault = playback::fault_flags();
                            if (bs.fault != 0) bs.fault = MC_STATUS_FAULT;
                        }
                    }
                }
            }
        }
        if (board_fault) res.faulted = true;
        for (int a = 0; a < kAxes; ++a) {
            const int p = board * kAxes + a;
            const int32_t err_um = final_pos[a] - res.target_um[p];
            const int32_t aerr = err_um < 0 ? -err_um : err_um;
            if (aerr > res.max_final_error_um) res.max_final_error_um = aerr;
            BallSample &last = res.frames.back().balls[p];
            last.pos_um = final_pos[a];
            last.homed = (homing::homedMask(s_ctrl) &
                          (uint8_t)(1u << a)) != 0;
            last.fault = playback::fault_flags() != 0 ? MC_STATUS_FAULT : 0;
        }
        res.samples += kAxes;
    }
    *out = std::move(res);
    return true;
}

}  // namespace fleet_sim
