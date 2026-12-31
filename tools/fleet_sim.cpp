/* fleet_sim — host simulation of the 30-board / 120-motor fleet.
 *
 * Runs one static pose (todo 43 amendment) through the production pattern
 * bake, HBP planner and node loop using the host BSP stubs, then writes the
 * nodes' actual reported positions and facts as JSON lines for the webapp's
 * "simulated installation" mode (vite /api/sim).
 *
 * Usage: fleet_sim [--pose 0..5] [--out file.jsonl] [--transition ms]
 *                  [--settle ms] [--stroke mm] [--stream]
 */

#include "fleet_sim_engine.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <sys/stat.h>
#include <unistd.h>
#endif

const char *g_current_test_name = "fleet_sim";

static const char *kPoseNames[6] = {
    "ALL ZERO", "ALL MID", "ALL END",
    "TILTED PLANE", "CENTRE PEAK", "SINE XY",
};

int main(int argc, char **argv) {
    int pose = 3;
    const char *out_path = "work/fleet_sim.jsonl";
    int transition_ms = 4000;
    int settle_ms = 0;
    int stroke_mm = 1450;
    bool stream = false;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--pose") == 0 && i + 1 < argc) {
            pose = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--transition") == 0 && i + 1 < argc) {
            transition_ms = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--settle") == 0 && i + 1 < argc) {
            settle_ms = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--stroke") == 0 && i + 1 < argc) {
            stroke_mm = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--stream") == 0) {
            stream = true;
        } else {
            std::fprintf(stderr, "usage: %s [--pose 0..5] [--out file] "
                         "[--transition ms] [--settle ms] [--stroke mm] "
                         "[--stream]\n", argv[0]);
            return 2;
        }
    }
    if (pose < 0 || pose > 5) {
        std::fprintf(stderr, "pose must be 0..5\n");
        return 2;
    }
    fleet_sim::PoseResult res;
    std::string err;
    if (!fleet_sim::run_pose(pose, transition_ms, settle_ms, stroke_mm, &res,
                             &err)) {
        std::fprintf(stderr, "fleet_sim: %s\n", err.c_str());
        return 1;
    }
#ifndef _WIN32
    if (strncmp(out_path, "work/", 5) == 0) mkdir("work", 0777);
#endif
    FILE *fp = std::fopen(out_path, "w");
    if (fp == nullptr) {
        std::fprintf(stderr, "fleet_sim: cannot write %s\n", out_path);
        return 1;
    }
    for (const fleet_sim::Frame &f : res.frames) {
        std::fprintf(fp, "{\"pose\":%d,\"pose_name\":\"%s\",\"t_ms\":%d,"
                     "\"grid\":[%d,%d],\"playback_fault\":%s,\"balls\":[",
                     res.pose, kPoseNames[res.pose], f.t_ms, res.cols,
                     res.rows, f.playback_fault ? "true" : "false");
        for (int b = 0; b < res.cols * res.rows; ++b) {
            const fleet_sim::BallSample &s = f.balls[b];
            std::fprintf(fp, "%s{\"pos_um\":%d,\"homed\":%s,\"range_mm\":%d,"
                         "\"fault\":%u,\"assigned\":%s}",
                         b ? "," : "", s.pos_um, s.homed ? "true" : "false",
                         s.range_mm, (unsigned)s.fault,
                         s.assigned ? "true" : "false");
        }
        std::fprintf(fp, "]}\n");
        std::fflush(fp);
        if (stream) {
#ifndef _WIN32
            usleep(100000);
#endif
        }
    }
    std::fclose(fp);
    std::fprintf(stderr, "pose %d %s: %d samples, max final error %d um, "
                 "faulted=%d out_of_stroke=%d\n",
                 res.pose, kPoseNames[res.pose], (int)res.frames.size(),
                 res.max_final_error_um, res.faulted ? 1 : 0,
                 res.out_of_stroke ? 1 : 0);
    return (res.faulted || res.out_of_stroke) ? 1 : 0;
}
