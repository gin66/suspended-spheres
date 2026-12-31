/* boundary_probe — analysis tool: what a take does at the loop boundary.
 *
 * Streams a checked-in .hbp through the production show_node (the same code
 * the fly runs), one column phase at a time, and measures:
 *   - the end->start boundary gap of the take (per column phase),
 *   - when the adjustment rule fires at each loop boundary and where it
 *     lands (D),
 *   - the axis speed vs the animation setpoint speed around the boundary
 *     (a visible slow/fast modulation), quantified in mm/s and mm.
 *
 * Build (from the repository root):
 *   g++ -std=c++17 -O2 -I lib/motion_core/include -I lib/show_core/include \
 *       tools/boundary_probe.cpp lib/motion_core/src/motion_core.cpp \
 *       lib/show_core/src/show_node.cpp lib/show_core/src/show_hbp.cpp \
 *       -o build/boundary_probe -lm
 * Usage:  ./build/boundary_probe sd/animations/sine_30s.hbp [loops]
 *
 * Evidence for todo/61 (the CYCLE slow/fast observation) and any future
 * loop-boundary question; it runs production code, no doubles.
 */

#include "motion_core.h"
#include "show_core/show_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <math.h>

static const int64_t kFeedAheadUs = 5000000;  /* the panel's kLookaheadUs */
static const int64_t kTickUs = 2000;          /* show_node's chunk period */

struct sample {
    int64_t t;        /* master us */
    int32_t p;        /* axis position, µm (mc_eval) */
    int32_t v;        /* axis speed, µm/s (finite difference) */
    int32_t sp;       /* setpoint position, µm */
    int32_t sv;       /* setpoint speed, µm/s */
    int adjusting;    /* a transition is planned to land after this t */
};

struct fire {
    int64_t t;        /* window start the adjustment fired at */
    int64_t land;     /* planned landing (transition_end) */
};

static int read_file(const char *path, std::vector<uint8_t> &out) {
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    out.resize((size_t)n);
    if (fread(out.data(), 1, (size_t)n, f) != (size_t)n) { fclose(f); return -1; }
    fclose(f);
    return 0;
}

static mc_sync_t mk_sync(int64_t t_us, uint16_t dt_us, uint8_t n, uint8_t seq) {
    mc_sync_t s;
    s.t_us_low = (uint32_t)t_us;
    s.dt_us = dt_us;
    s.n = n;
    s.seq = seq;
    return s;
}

/* One column run: stream `loops` copies of the take for `ball`, sample the
 * axis and the setpoint every 20 ms, and collect fires. */
static void run_column(const show_hbp_t *hbp, int ball, int loops,
                       std::vector<sample> &samples, std::vector<fire> &fires,
                       int64_t *fault_t) {
    mc_core_reset();
    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) map.position[i] = MC_POS_UNASSIGNED;
    map.position[0] = (uint8_t)ball;
    map.seq = 1;
    show_node_set_posmap(&node, &map);

    const int64_t win = (int64_t)hbp->window_ms * 1000;
    const int wc = hbp->window_count;
    const int64_t t0 = 10000000;  /* master time of window 0 */

    /* Seed the axis at the take's start position, at rest (the bench seeds
     * from the step counters; the first window's velocity gap then fires the
     * start adjustment, exactly as the preload does). */
    mc_segment_t seg0;
    show_hbp_segment(hbp, 0, ball, &seg0);
    mc_axis_seed(0, mc_code_to_um(seg0.p0));

    const int64_t n_win = (int64_t)loops * wc;
    const int64_t t_end = t0 + n_win * win;

    int next_frame = 0, next_sync = 0;
    int64_t prev_end = node.transition_end_us[0];
    int32_t prev_p = mc_eval(0, t0 - kFeedAheadUs);
    int64_t prev_t = t0 - kFeedAheadUs;
    show_chunk_t chunk;

    for (int64_t t = t0 - kFeedAheadUs - 200000; t <= t_end; t += kTickUs) {
        while (next_frame < n_win &&
               t >= t0 + (int64_t)next_frame * win - kFeedAheadUs) {
            mc_segment_t seg;
            show_hbp_segment(hbp, (int)(next_frame % wc), ball, &seg);
            if (show_node_motion_motor(&node, 0, (uint8_t)(next_frame & 7),
                                       &seg, t) != 0) {
                *fault_t = t; return;
            }
            ++next_frame;
        }
        while (next_sync < n_win &&
               t >= t0 + (int64_t)next_sync * win - SHOW_SYNC_LEAD_US) {
            mc_sync_t s = mk_sync(t0 + (int64_t)next_sync * win,
                                  (uint16_t)(hbp->dt_ms * 1000),
                                  (uint8_t)hbp->n, (uint8_t)next_sync);
            if (show_node_sync(&node, &s, t) != 0) { *fault_t = t; return; }
            ++next_sync;
        }
        const int rc = show_node_tick(&node, t, &chunk);
        if (rc < 0) {
            fprintf(stderr, "  fault at t=%lld ms, node->fault=%02x\n",
                    (long long)((t - t0) / 1000), node.fault);
            *fault_t = t; return;
        }

        const int64_t end = node.transition_end_us[0];
        if (end > 0 && prev_end == 0) {
            fire f; f.t = node.window_start_us; f.land = end;
            fires.push_back(f);
        }
        prev_end = end;

        /* 20 ms sampling of axis and setpoint. */
        if (((t - (t0 - kFeedAheadUs)) / kTickUs) % 10 == 0) {
            sample s;
            s.t = t;
            const int32_t p = mc_eval(0, t);
            s.p = p;
            s.v = (prev_p >= 0 && p >= 0)
                      ? (int32_t)((int64_t)(p - prev_p) * 1000000 / (t - prev_t))
                      : 0;
            prev_p = p; prev_t = t;
            mc_segment_t sp;
            int64_t tau = 0;
            if (show_setpoint_at(&node, 0, t, &sp, &tau) == 0) {
                s.sp = mc_segment_eval_um(&sp, tau);
                s.sv = mc_segment_speed_um_s(&sp, tau);
            } else { s.sp = 0x7fffffff; s.sv = 0x7fffffff; }
            s.adjusting = (end > 0 && end > t) ? 1 : 0;
            samples.push_back(s);
        }
    }
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: %s <file.hbp> [loops]\n", argv[0]); return 2; }
    const int loops = argc > 2 ? atoi(argv[2]) : 3;
    std::vector<uint8_t> buf;
    if (read_file(argv[1], buf) != 0) { fprintf(stderr, "cannot read %s\n", argv[1]); return 2; }
    show_hbp_t hbp;
    char err[64];
    if (show_hbp_open(buf.data(), buf.size(), &hbp, err, sizeof(err)) != 0) {
        fprintf(stderr, "hbp open: %s\n", err); return 2;
    }
    printf("take: %dx%d %d balls, %d windows x %d ms = %u ms, loopable=%d\n",
           hbp.cols, hbp.rows, hbp.balls, hbp.window_count, hbp.window_ms,
           hbp.duration_ms, show_hbp_loopable(&hbp, 1000, 1000));

    /* Per-ball boundary gap: window 0 start vs last window end. */
    printf("\nboundary gap per ball (um), unique values:\n");
    std::vector<int> gaps;
    for (int b = 0; b < hbp.balls; ++b) {
        mc_segment_t first, last;
        show_hbp_segment(&hbp, 0, b, &first);
        show_hbp_segment(&hbp, hbp.window_count - 1, b, &last);
        const int32_t p_start = mc_code_to_um(first.p0);
        const int32_t p_end = mc_segment_eval_um(&last, (int64_t)hbp.window_ms * 1000);
        gaps.push_back(p_start - p_end);
        if (b < 12)
            printf("  ball %2d: start=%7d end=%7d gap=%+7d um\n", b,
                   p_start, p_end, p_start - p_end);
    }
    /* Unique gaps (column phases). */
    std::vector<int> uniq;
    for (int b = 0; b < hbp.balls; ++b) {
        bool seen = false;
        for (size_t u = 0; u < uniq.size(); ++u)
            if (abs(gaps[b] - uniq[u]) < 50) { seen = true; break; }
        if (!seen) uniq.push_back(gaps[b]);
    }
    printf("  unique gaps:");
    for (int g : uniq) printf(" %+d", g);
    printf(" um\n");

    /* Per column run: pick the first ball with each unique gap. */
    for (size_t u = 0; u < uniq.size(); ++u) {
        int ball = -1;
        for (int b = 0; b < hbp.balls; ++b)
            if (abs(gaps[b] - (int)uniq[u]) < 50) { ball = b; break; }
        std::vector<sample> samples;
        std::vector<fire> fires;
        int64_t fault_t = -1;
        run_column(&hbp, ball, loops, samples, fires, &fault_t);
        printf("\n=== column run: ball %d, gap %+d um, %zu fires, fault=%s ===\n",
               ball, uniq[u], fires.size(), fault_t >= 0 ? "YES" : "no");
        for (const fire &f : fires)
            printf("  fire at window %lld -> lands +%lld ms\n",
                   (long long)f.t, (long long)((f.land - f.t) / 1000));
        /* Around each loop boundary: max |dv| and position deviation, and
         * the time until |dv| stays below 5 mm/s. */
        const int64_t win = (int64_t)hbp.window_ms * 1000;
        for (int loop = 1; loop < loops; ++loop) {
            const int64_t tb = 10000000 + (int64_t)loop * hbp.window_count * win;
            int32_t max_dv = 0, max_dp = 0;
            int64_t last_big_t = tb;
            for (const sample &s : samples) {
                if (s.t < tb - 2000000 || s.t > tb + 8000000) continue;
                if (s.sp == 0x7fffffff) continue;
                const int32_t dv = abs(s.v - s.sv);
                const int32_t dp = abs(s.p - s.sp);
                if (dv > max_dv) max_dv = dv;
                if (dp > max_dp) max_dp = dp;
                if (dv > 5000 || dp > 1000) last_big_t = s.t;
            }
            printf("  boundary %d: max|dv|=%d um/s (%.1f mm/s), max|dp|=%d um, "
                   "deviation ends by +%d ms\n",
                   loop, max_dv, max_dv / 1000.0, max_dp,
                   (int)((last_big_t - tb) / 1000));
        }
        /* Speed profile dump around boundary 1 (for the report). */
        if (loops > 1 && u <= 1) {
            const int64_t tb = 10000000 + (int64_t)hbp.window_count * win;
            printf("  profile (t-tb ms: axis_v setpoint_v | p-sp um | adj):\n");
            for (const sample &s : samples) {
                const int64_t rel = s.t - tb;
                if (rel < -500000 || rel > 4500000) continue;
                if ((rel % 250000) != 0) continue;
                if (s.sp == 0x7fffffff) continue;
                printf("   %+6lld: %+7d %+7d | %+7d | %d\n",
                       (long long)(rel / 1000), s.v, s.sv, s.p - s.sp,
                       s.adjusting);
            }
        }
    }
    return 0;
}