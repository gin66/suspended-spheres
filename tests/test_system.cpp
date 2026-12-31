/* test_system.cpp — system-of-systems harness on a virtual CAN bus.
 *
 * A panel driver and a simulated Fly run the real show_core and motion_core
 * code against a shared virtual clock.  The panel copies the firmware
 * schedule: window W's frames at T_W - 1 s, its type-2 sync at T_W - 20 ms.
 * Each simulated board runs at its own ppm and one takes a clock step, so
 * the harness checks send-ahead tag binding, pre-sync buffering, drift
 * correction and exact step totals.  motion_core playback state is a
 * singleton (one MCU), so the boards are run one show at a time.
 */

#include "assert.h"
#include "show_core/show_core.h"
#include "test_list.h"

#include <stdio.h>
#include <string.h>
#include <functional>
#include <vector>

namespace {

constexpr int64_t kLeadUs = SHOW_SYNC_LEAD_US;
constexpr int64_t kLookaheadUs = 1000000;
constexpr int64_t kEpochUs = 2000000;

struct VNode {
    show_node_t node;
    uint8_t position[MC_AXES_PER_NODE];
    int board;
    int ppm;
    int64_t step_at_us;
    int64_t step_us;
    bool fault;
    int64_t steps[MC_AXES_PER_NODE];
    uint8_t active_mask;
    int64_t max_err_us;
    int64_t err_after_step_us;

    void reset(int b) {
        show_node_init(&node);
        board = b;
        ppm = ((b % 5) - 2) * 500;   /* -1000 … +1000 ppm */
        step_at_us = -1;
        step_us = 0;
        fault = false;
        active_mask = 0;
        max_err_us = 0;
        err_after_step_us = 0;
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            position[i] = (uint8_t)(4 * b + i);
            steps[i] = 0;
        }
        mc_posmap_t map;
        memcpy(map.position, position, sizeof(position));
        map.seq = 1;
        show_node_set_posmap(&node, &map);
    }

    int64_t local(int64_t t) const {
        int64_t v = t + t * ppm / 1000000;
        if (step_at_us >= 0 && t >= step_at_us) v += step_us;
        return v;
    }

    void on_frame(int64_t t, uint16_t id, const uint8_t *data, uint8_t len) {
        const int type = mc_id_type(id);
        if (type == 0) {
            const int field = mc_id_field(id);
            if (mc_posmap_motor(position, field) < 0) return;
            mc_segment_t seg;
            if (mc_unpack_frame(data, len, 0, &seg) != 0) return;
            const uint8_t tag = (uint8_t)mc_id_window(id);
            if (show_node_motion(&node, field, tag, &seg, local(t)) != 0)
                fault = true;
        } else if (type == 2) {
            mc_sync_t s;
            if (mc_unpack_sync(data, &s) != 0) return;
            if (show_node_sync(&node, &s, local(t)) != 0) fault = true;
        }
    }

    void tick(int64_t t) {
        if (node.synced && t >= kEpochUs) {
            const int64_t truth = t - kEpochUs;
            int64_t err = show_node_master_us(&node, local(t)) - truth;
            if (err < 0) err = -err;
            if (err > max_err_us) max_err_us = err;
            if (step_at_us >= 0 && t >= step_at_us + 500000 &&
                err > err_after_step_us)
                err_after_step_us = err;
        }
        for (;;) {
            show_chunk_t chunk;
            const int rc = show_node_tick(&node, local(t), &chunk);
            if (rc < 0) {
                fault = true;
                return;
            }
            if (rc == 0) return;
            for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
                if (chunk.mask & (uint8_t)(1u << i)) {
                    steps[i] += chunk.steps[i];
                    active_mask |= (uint8_t)(1u << i);
                }
            }
        }
    }
};

struct Panel {
    show_hbp_t hbp;
    int64_t window_us = 0;
    int next_window = 0;
    int next_frames = 0;
    std::function<void(int64_t, uint16_t, const uint8_t *, uint8_t)> send;

    void step(int64_t t) {
        while (next_frames < hbp.window_count) {
            const int64_t due =
                kEpochUs + (int64_t)next_frames * window_us - kLookaheadUs;
            if (t < due) break;
            show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
            const int count = show_plan_window(
                &hbp, next_frames, (int64_t)next_frames * window_us,
                (uint8_t)(next_frames & 0xFF), plan, SHOW_MAX_WINDOW_FRAMES);
            if (count <= 0) break;
            for (int i = 1; i < count; ++i)
                send(t, plan[i].id, plan[i].data, 8);
            ++next_frames;
        }
        if (next_window < hbp.window_count) {
            const int64_t t_start = (int64_t)next_window * window_us;
            const int64_t due = kEpochUs + t_start - kLeadUs;
            if (t >= due && next_frames > next_window) {
                show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
                const int count = show_plan_window(
                    &hbp, next_window, t_start, (uint8_t)(next_window & 0xFF),
                    plan, SHOW_MAX_WINDOW_FRAMES);
                if (count > 0) {
                    send(t, plan[0].id, plan[0].data, 8);
                    ++next_window;
                }
            }
        }
    }
};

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

}  // namespace

/* SYS1 — every board runs the golden take over the virtual CAN with ppm
 * drift (and a clock step on board 7): no faults, bounded master-time error
 * and exact step totals. */
static int test_sys1_virtual_can(void) {
    std::vector<uint8_t> file = load_golden();
    ASSERT(!file.empty());  /* the golden fixture ships with the tree */

    /* The golden fixture is authored at the optional acceleration tier;
     * play it with that configured envelope so the exact totals hold. */
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S, 4000000) == 0);

    const int boards = 30;
    for (int b = 0; b < boards; ++b) {
        show_hbp_t hbp;
        char err[64];
        ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err,
                              sizeof(err)) == 0);

        Panel panel;
        panel.hbp = hbp;
        panel.window_us = (int64_t)hbp.window_ms * 1000;
        VNode n;
        n.reset(b);
        if (b == 7) {
            n.step_at_us = kEpochUs + 100000;
            n.step_us = 5000;
        }
        panel.send = [&n](int64_t t, uint16_t id, const uint8_t *data,
                          uint8_t len) { n.on_frame(t, id, data, len); };

        const int64_t end_us =
            kEpochUs + (int64_t)hbp.window_count * panel.window_us + 1000000;
        for (int64_t t = 0; t <= end_us; t += 1000) {
            panel.step(t);
            n.tick(t);
        }

        ASSERT(panel.next_window == hbp.window_count);
        ASSERT(panel.next_frames == hbp.window_count);
        ASSERT(n.fault == false);
        ASSERT(n.active_mask == 0x0F);
        /* 1000 ppm and the 5 ms step stay well inside a window. */
        ASSERT(n.max_err_us < (n.step_at_us >= 0 ? 6000 : 1500));
        if (n.step_at_us >= 0) ASSERT(n.err_after_step_us < 1500);

        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            const int ball = 4 * b + i;
            mc_segment_t first, last;
            ASSERT(show_hbp_segment(&hbp, 0, ball, &first) == 0);
            ASSERT(show_hbp_segment(&hbp, hbp.window_count - 1, ball, &last) ==
                   0);
            const int32_t start_um = mc_code_to_um(first.p0);
            const int32_t end_um = mc_segment_eval_um(&last, panel.window_us);
            const int32_t want = mc_um_to_steps_axis(i, end_um) -
                                 mc_um_to_steps_axis(i, start_um);
            /* The remainder carries across windows; allow one step. */
            ASSERT(n.steps[i] - want <= 1 && want - n.steps[i] <= 1);
        }
    }
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
    return 0;
}

static int reg_sys1 = add_test("SYS1", test_sys1_virtual_can);
