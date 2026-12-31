/* test_pose_fleet.cpp — todo 43 amendment: every static pose runs end to end
 * through the production planner and production node loop on a 30-board /
 * 120-motor virtual fleet.  Each test calls fleet_sim::run_pose, which uses
 * the same production cores as the panel and Fly; the doubles are only the
 * CAN frame queue and the BSP register stubs. */

#include "assert.h"
#include "fleet_sim_engine.h"
#include "pattern_core/types.h"
#include "test_list.h"

#include <stdio.h>

static int run_all_poses(void) {
    const int poses[6] = {
        pc::POSE_ALL_ZERO, pc::POSE_ALL_MID, pc::POSE_ALL_END,
        pc::POSE_TILTED_PLANE, pc::POSE_CENTRE_PEAK, pc::POSE_SINE_XY,
    };
    for (int k = 0; k < 6; ++k) {
        fleet_sim::PoseResult res;
        std::string err;
        ASSERT(fleet_sim::run_pose(poses[k], 4000, 0, 1450, &res, &err));
        ASSERT(res.frames.size() > 100);
        ASSERT(!res.faulted);
        ASSERT(!res.out_of_stroke);
        /* Every motor reaches its commanded position within the transition
         * time plus the gap-closing bound (settle 16 s after the 4 s take). */
        if (res.max_final_error_um > 5000) {
            std::fprintf(stderr, "pose %d max error %d um\n", poses[k],
                         res.max_final_error_um);
        }
        ASSERT(res.max_final_error_um <= 5000);
        /* The recorded stream carries actual reported positions and the node
         * facts for all 120 balls in the final frame. */
        const fleet_sim::Frame &last = res.frames.back();
        for (int b = 0; b < 120; ++b) {
            ASSERT(last.balls[b].assigned);
            ASSERT(last.balls[b].homed);
            ASSERT(last.balls[b].fault == 0);
            ASSERT(last.balls[b].range_mm == 1450);
        }
    }
    return 0;
}

static int reg_pose_fleet = add_test(
    "E2E 30-board fleet runs all six poses over 120 motors",
    run_all_poses);
