#pragma once

#include <stdint.h>

#include <string>
#include <vector>

/* Fleet simulation over the production planner and production node loop
 * (todo 43 amendment).  Thirty simulated Fly boards (120 motors) are run
 * through show_hbp_open / show_plan_window / fly_loop::iterate / playback on
 * the host BSP stubs, one board at a time; because boards do not interact on
 * the wire, the recorded time series is the same as running them in
 * parallel.  Every ball carries the node's actual reported position and the
 * node facts (homed, range, fault). */

namespace fleet_sim {

struct BallSample {
    int32_t pos_um = 0;       /* actual reported position (node state) */
    bool homed = false;
    int32_t range_mm = 0;
    uint8_t fault = 0;
    bool assigned = false;
};

struct Frame {
    int32_t t_ms = 0;
    bool playback_fault = false;
    BallSample balls[120];
};

struct PoseResult {
    int pose = 0;
    int transitions_ms = 4000;
    int settle_ms = 12000;
    int stroke_mm = 1450;
    int cols = 10;
    int rows = 12;
    std::vector<Frame> frames;
    std::vector<int32_t> target_um;   /* per ball */
    int32_t max_final_error_um = 0;
    bool faulted = false;
    bool out_of_stroke = false;
    int samples = 0;
};

/* Run one static pose for all 30 boards / 120 positions.  Returns false on a
 * setup/planner error with a short reason in *error. */
bool run_pose(int pose_index, int transition_ms, int settle_ms, int stroke_mm,
              PoseResult *out, std::string *error);

}  // namespace fleet_sim
