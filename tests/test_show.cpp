/* test_show.cpp — HBP3 view, position plan and node playback (show_core). */

#include "assert.h"
#include "show_core/show_core.h"
#include "pattern_core/pattern_core.h"
#include "test_list.h"

#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

/* ------------------------------------------------------------------ */
/*  S1 — POSMAP payload and position fields                            */
/* ------------------------------------------------------------------ */

static int test_s1_posmap(void) {
    uint8_t p[MC_AXES_PER_NODE] = {0, 63, 119, MC_POS_UNASSIGNED};
    ASSERT(mc_posmap_valid(p) == 1);
    ASSERT(mc_position_field(0) == 0);
    ASSERT(mc_position_field(62) == 62);
    ASSERT(mc_position_field(63) == 64);   /* Katapult 0x3F0 is skipped */
    ASSERT(mc_position_field(119) == 120);
    ASSERT(mc_posmap_motor(p, 0) == 0);
    ASSERT(mc_posmap_motor(p, 64) == 1);
    ASSERT(mc_posmap_motor(p, 120) == 2);
    ASSERT(mc_posmap_motor(p, 63) == -1);
    ASSERT(mc_posmap_motor(p, 1) == -1);

    uint8_t dup[MC_AXES_PER_NODE] = {1, 1, MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
    ASSERT(mc_posmap_valid(dup) == 0);
    uint8_t bad[MC_AXES_PER_NODE] = {120, MC_POS_UNASSIGNED,
                                     MC_POS_UNASSIGNED, MC_POS_UNASSIGNED};
    ASSERT(mc_posmap_valid(bad) == 0);

    mc_posmap_t m;
    memcpy(m.position, p, sizeof(p));
    m.seq = 9;
    uint8_t buf[8];
    ASSERT(mc_pack_param_posmap(&m, buf) == 0);
    ASSERT(buf[0] == MC_PARAM_POSMAP);
    ASSERT(buf[5] == 9);
    mc_posmap_t out;
    ASSERT(mc_unpack_param_posmap(buf, 8, &out) == 0);
    ASSERT(memcmp(out.position, m.position, sizeof(p)) == 0);
    ASSERT(out.seq == 9);

    buf[0] = 2;
    ASSERT(mc_unpack_param_posmap(buf, 8, &out) == -1);
    ASSERT(mc_pack_param_posmap(&m, 0) == -1);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A small in-memory HBP3 writer for the plan and node tests         */
/* ------------------------------------------------------------------ */

static void put16(std::vector<uint8_t> &v, unsigned x) {
    v.push_back((uint8_t)(x & 0xFF));
    v.push_back((uint8_t)((x >> 8) & 0xFF));
}

static void put32(std::vector<uint8_t> &v, unsigned x) {
    for (int i = 0; i < 4; ++i) v.push_back((uint8_t)((x >> (8 * i)) & 0xFF));
}

static std::vector<uint8_t> build_hbp(int cols, int rows, int dt_ms, int n,
                                      int windows,
                                      const std::vector<mc_segment_t> &frames) {
    const int balls = cols * rows;
    const int window_ms = n * dt_ms;
    const int frame_count = windows * balls;
    if ((int)frames.size() != frame_count) return std::vector<uint8_t>();

    std::vector<uint8_t> body;
    body.reserve((size_t)frame_count * 8);
    for (int i = 0; i < frame_count; ++i) {
        put16(body, frames[(size_t)i].p0);
        put16(body, (uint16_t)frames[(size_t)i].v0);
        put16(body, (uint16_t)frames[(size_t)i].a0);
        put16(body, (uint16_t)frames[(size_t)i].j);
    }

    char header[384];
    std::snprintf(header, sizeof(header),
                  "{\"version\":3,\"grid\":[%d,%d],\"dt_ms\":%d,\"n\":%d,"
                  "\"window_ms\":%d,\"window_count\":%d,\"frame_count\":%d,"
                  "\"duration_ms\":%d,\"playback_ms\":%d,\"tier\":0,"
                  "\"units\":\"wire\",\"layout\":\"window-major\","
                  "\"wire\":\"p0u16_v0s16_a0s16_js16\",\"codec\":\"none\","
                  "\"block_windows\":64,\"sha256\":\"00\"}",
                  cols, rows, dt_ms, n, window_ms, windows, frame_count,
                  windows * window_ms, windows * window_ms);
    const size_t header_len = strlen(header);

    std::vector<uint8_t> out;
    out.push_back('H');
    out.push_back('B');
    out.push_back('P');
    out.push_back((char)0x03);
    put16(out, 3);
    put16(out, (unsigned)header_len);
    out.insert(out.end(), header, header + header_len);
    put32(out, 1);                          /* one block */
    const size_t body_start = out.size() + 24;
    /* Design-doc entry: block_number, windows, byte_count, crc32,
     * data_offset, reserved. */
    put32(out, 0);                          /* w0 */
    put32(out, (unsigned)windows);          /* wc */
    put32(out, (unsigned)body.size());      /* byte_count */
    put32(out, show_crc32(body.data(), body.size()));
    put32(out, (unsigned)body_start);
    put32(out, 0);                          /* reserved */
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

static mc_segment_t seg_um(int p0_um, int v0_um_s) {
    mc_segment_t s;
    s.p0 = mc_um_to_code(p0_um);
    s.v0 = mc_speed_encode(v0_um_s);
    s.a0 = 0;
    s.j = 0;
    return s;
}

/* ------------------------------------------------------------------ */
/*  S2 — parse a synthetic HBP3 file                                   */
/* ------------------------------------------------------------------ */

static int test_s2_parse(void) {
    std::vector<mc_segment_t> frames;
    for (int w = 0; w < 2; ++w)
        for (int b = 0; b < 4; ++b)
            frames.push_back(seg_um(1000000 + b * 10000 + w * 100, 1000 * b));

    std::vector<uint8_t> file = build_hbp(2, 2, 10, 3, 2, frames);
    show_hbp_t hbp;
    char err[64];
    if (show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err)) != 0) {
        const unsigned hl = (unsigned)(file[6] | (file[7] << 8));
        std::printf("S2 parse error: %s\nheader: %.*s\n", err, (int)hl,
                    (const char *)file.data() + 8);
        return 1;
    }
    ASSERT(hbp.cols == 2 && hbp.rows == 2 && hbp.balls == 4);
    ASSERT(hbp.window_ms == 30 && hbp.window_count == 2);
    ASSERT(hbp.frame_count == 8 && hbp.dt_ms == 10 && hbp.n == 3);

    mc_segment_t s;
    ASSERT(show_hbp_segment(&hbp, 1, 2, &s) == 0);
    ASSERT(s.p0 == frames[(size_t)(1 * 4 + 2)].p0);

    /* No runtime CRC (doc/hbp3_design.md): a flipped body byte still opens.
     * Body integrity is a bake-time check, covered by the host-side
     * read_hbp CRC/SHA-256 tests in test_pattern.cpp. */
    std::vector<uint8_t> broken = file;
    broken[broken.size() - 1] ^= 0x01;
    ASSERT(show_hbp_open(broken.data(), broken.size(), &hbp, err,
                         sizeof(err)) == 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  S3 — the real golden file parses                                   */
/* ------------------------------------------------------------------ */

static int test_s3_golden(void) {
#ifdef SHOW_GOLDEN_HBP
    FILE *f = fopen(SHOW_GOLDEN_HBP, "rb");
    ASSERT(f != NULL);
    ASSERT(fseek(f, 0, SEEK_END) == 0);
    const long size = ftell(f);
    ASSERT(size > 0);
    ASSERT(fseek(f, 0, SEEK_SET) == 0);
    std::vector<uint8_t> buf((size_t)size);
    ASSERT(fread(buf.data(), 1, buf.size(), f) == buf.size());
    fclose(f);

    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(buf.data(), buf.size(), &hbp, err, sizeof(err)) == 0);
    ASSERT(hbp.cols == 10 && hbp.rows == 12 && hbp.balls == 120);
    ASSERT(hbp.window_count == 34 && hbp.frame_count == 4080);
    ASSERT(hbp.window_ms == 30);
#endif
#ifdef SHOW_SINE60_HBP
    FILE *g = fopen(SHOW_SINE60_HBP, "rb");
    ASSERT(g != NULL);
    ASSERT(fseek(g, 0, SEEK_END) == 0);
    const long gsize = ftell(g);
    ASSERT(gsize > 0);
    ASSERT(fseek(g, 0, SEEK_SET) == 0);
    std::vector<uint8_t> gbuf((size_t)gsize);
    ASSERT(fread(gbuf.data(), 1, gbuf.size(), g) == gbuf.size());
    fclose(g);
    show_hbp_t big;
    ASSERT(show_hbp_open(gbuf.data(), gbuf.size(), &big, err, sizeof(err)) == 0);
    ASSERT(big.cols == 10 && big.rows == 12 && big.balls == 120);
    ASSERT(big.window_count == 2000 && big.frame_count == 240000);
    ASSERT(big.duration_ms == 60000);
#endif
    return 0;
}

/* ------------------------------------------------------------------ */
/*  S4 — one window is sync plus one frame per position                */
/* ------------------------------------------------------------------ */

static int test_s4_plan(void) {
    std::vector<mc_segment_t> frames;
    for (int w = 0; w < 2; ++w)
        for (int b = 0; b < 4; ++b)
            frames.push_back(seg_um(500000 + b * 1000 + w * 50, 0));
    std::vector<uint8_t> file = build_hbp(2, 2, 10, 3, 2, frames);
    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err)) == 0);

    show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
    const int n = show_plan_window(&hbp, 1, 130000, 7, plan,
                                   SHOW_MAX_WINDOW_FRAMES);
    ASSERT(n == 5);
    ASSERT(plan[0].id == mc_id_make(0, 2));
    mc_sync_t sync;
    ASSERT(mc_unpack_sync(plan[0].data, &sync) == 0);
    ASSERT(sync.t_us_low == 130000);
    ASSERT(sync.dt_us == 10000);
    ASSERT(sync.n == 3);
    ASSERT(sync.seq == 7);

    for (int ball = 0; ball < 4; ++ball) {
        ASSERT(plan[1 + ball].id ==
               (uint16_t)mc_id_motion(mc_position_field(ball), 1));
        mc_segment_t want, got;
        ASSERT(show_hbp_segment(&hbp, 1, ball, &want) == 0);
        ASSERT(mc_unpack_frame(plan[1 + ball].data, 8, 0, &got) == 0);
        ASSERT(got.p0 == want.p0 && got.v0 == want.v0);
    }

    /* Position 63 is the first skipped field (maps to field 64). */
    ASSERT(mc_position_field(63) == 64);
    ASSERT(mc_id_make(mc_position_field(63), 0) ==
           (MC_MOTION_BIT | (64 << 3)));
    return 0;
}

/* ------------------------------------------------------------------ */
/*  S5 — node chunks follow the trajectory                             */
/* ------------------------------------------------------------------ */

static int test_s5_node_chunks(void) {
    const int cols = 2, rows = 2, dt = 10, n = 3, windows = 2;
    const int wms = n * dt;
    std::vector<mc_segment_t> frames;
    int p_um[4] = {1000000, 1200000, 800000, 1500000};
    int v_um[4] = {40000, -40000, 0, 20000};
    for (int w = 0; w < windows; ++w) {
        for (int b = 0; b < 4; ++b) {
            const int start = p_um[b] + v_um[b] * (w * wms) / 1000;
            frames.push_back(seg_um(start, v_um[b]));
        }
    }
    std::vector<uint8_t> file = build_hbp(cols, rows, dt, n, windows, frames);
    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err)) == 0);

    show_node_init(NULL);   /* no-op guard */
    show_node_t node;
    show_node_init(&node);
    /* The golden fixture is authored at the optional acceleration tier
     * (its last window reaches 1.99 m/s²); play it with that configured
     * envelope so the golden total is not clipped. */
    for (int i = 0; i < 4; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S, 4000000) == 0);
    mc_posmap_t map;
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    const int64_t t0 = 100000;
    mc_sync_t sync;
    bool fed[2] = {false, false};
    int chunks = 0;
    int64_t total[4] = {0, 0, 0, 0};

    /* Feed each window at its real sync time, exactly as the master does. */
    for (int64_t t = t0 - SHOW_SYNC_LEAD_US; t <= t0 + 70000; t += 500) {
        for (int w = 0; w < windows; ++w) {
            const int64_t t_sync =
                t0 + (int64_t)w * wms * 1000 - SHOW_SYNC_LEAD_US;
            if (fed[w] || t < t_sync) continue;
            show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
            ASSERT(show_plan_window(&hbp, w,
                                    t0 + (int64_t)w * wms * 1000,
                                    (uint8_t)w, plan,
                                    SHOW_MAX_WINDOW_FRAMES) == 5);
            ASSERT(mc_unpack_sync(plan[0].data, &sync) == 0);
            ASSERT(show_node_sync(&node, &sync, t) == 0);
            for (int ball = 0; ball < 4; ++ball) {
                mc_segment_t s;
                ASSERT(mc_unpack_frame(plan[1 + ball].data, 8, 0, &s) == 0);
                ASSERT(show_node_motion(&node, mc_position_field(ball),
                                        (uint8_t)(w & 7), &s, t) == 0);
            }
            fed[w] = true;
        }
        show_chunk_t chunk;
        for (;;) {
            const int r = show_node_tick(&node, t, &chunk);
            ASSERT(r >= 0);
            if (r == 0) break;
            ++chunks;
            for (int i = 0; i < 4; ++i) total[i] += chunk.steps[i];
        }
        if (t < t0) {
            /* The first chunk must not be queued before T. */
            ASSERT(chunks == 0);
        }
    }
    ASSERT(chunks == 2 * (wms / 2));       /* 2 windows x 15 chunks */
    for (int b = 0; b < 4; ++b) {
        /* The sub-step remainder carries across windows, so the total is the
         * last window's end minus the first window's start, in the signed
         * count space the accumulator uses (downward is negative). */
        const mc_segment_t &first = frames[(size_t)b];
        const mc_segment_t &last = frames[(size_t)((windows - 1) * 4 + b)];
        const int64_t want =
            (int64_t)mc_um_to_steps_axis(
                b, mc_segment_eval_um(&last, wms * 1000)) -
            (int64_t)mc_um_to_steps_axis(b, mc_code_to_um(first.p0));
        ASSERT(total[b] == want);
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/*  S6 — a node ignores positions it does not drive                    */
/* ------------------------------------------------------------------ */

static int test_s6_posmap_filter(void) {
    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    map.position[0] = 0;
    map.position[1] = 2;
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    mc_sync_t sync;
    sync.t_us_low = 100000;
    sync.dt_us = 10000;
    sync.n = 3;
    sync.seq = 1;
    ASSERT(show_node_sync(&node, &sync, 80000) == 0);

    const uint8_t tag = (uint8_t)(sync.seq & 7);
    mc_segment_t s = seg_um(1000000, 1000);
    ASSERT(show_node_motion(&node, mc_position_field(0), tag, &s, 80000) == 0);
    ASSERT(node.pending_count[0] == 1);
    ASSERT(show_node_motion(&node, mc_position_field(1), tag, &s, 80000) == 0);
    ASSERT(node.pending_count[1] == 0);   /* position 1 is another board's */
    ASSERT(show_node_motion(&node, mc_position_field(2), tag, &s, 80000) == 0);
    ASSERT(node.pending_count[1] == 1);
    /* The firmware path resolves the field in the CAN filter and passes the
     * motor index directly. */
    ASSERT(show_node_motion_motor(&node, 3, tag, &s, 80000) == 0);
    ASSERT(node.pending_count[3] == 1);
    return 0;
}

static int reg_s1 = add_test("S1", test_s1_posmap);
static int reg_s2 = add_test("S2", test_s2_parse);
static int reg_s3 = add_test("S3", test_s3_golden);
static int reg_s4 = add_test("S4", test_s4_plan);
static int reg_s5 = add_test("S5", test_s5_node_chunks);
static int reg_s6 = add_test("S6", test_s6_posmap_filter);

/* ------------------------------------------------------------------ */
/*  S7 — loopability                                                    */
/* ------------------------------------------------------------------ */

static int test_s7_loopable(void) {
    /* A 30 ms window with zero velocity is loopable at any start position. */
    std::vector<mc_segment_t> frames;
    for (int w = 0; w < 2; ++w)
        for (int b = 0; b < 4; ++b)
            frames.push_back(seg_um(700000 + b * 1000, 0));
    std::vector<uint8_t> file = build_hbp(2, 2, 10, 3, 2, frames);
    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err)) == 0);
    ASSERT(show_hbp_loopable(&hbp, 0, 0) == 1);

    /* Constant speed leaves the second window 1200 µm further on. */
    std::vector<mc_segment_t> moving;
    for (int w = 0; w < 2; ++w)
        for (int b = 0; b < 4; ++b)
            moving.push_back(seg_um(700000 + b * 1000 + w * 1200, 40000));
    std::vector<uint8_t> file2 = build_hbp(2, 2, 10, 3, 2, moving);
    ASSERT(show_hbp_open(file2.data(), file2.size(), &hbp, err, sizeof(err)) == 0);
    ASSERT(show_hbp_loopable(&hbp, 0, 0) == 0);
    return 0;
}

static int reg_s7 = add_test("S7", test_s7_loopable);

/* ------------------------------------------------------------------ */
/*  S8 — the real golden take feeds a node for all 34 windows          */
/* ------------------------------------------------------------------ */

static void tick_all(show_node_t &node, int64_t local, int64_t total[4],
                     int *chunks) {
    show_chunk_t chunk;
    for (;;) {
        const int r = show_node_tick(&node, local, &chunk);
        if (r < 0) {
            node.fault = 1;   /* reported by the caller's ASSERT */
            return;
        }
        if (r == 0) break;
        ++*chunks;
        for (int i = 0; i < 4; ++i) total[i] += chunk.steps[i];
    }
    /* The queue must stay filled ahead of the timeline; a window-start guard
     * that blocks lookahead leaves last_tick 20 ms behind. */
    if (node.last_tick_us < local - 2000 && node.active[0]) node.fault = 2;
}

static int test_s8_golden_playback(void) {
#ifdef SHOW_GOLDEN_HBP
    FILE *f = fopen(SHOW_GOLDEN_HBP, "rb");
    ASSERT(f != NULL);
    ASSERT(fseek(f, 0, SEEK_END) == 0);
    const long size = ftell(f);
    ASSERT(size > 0);
    ASSERT(fseek(f, 0, SEEK_SET) == 0);
    std::vector<uint8_t> buf((size_t)size);
    ASSERT(fread(buf.data(), 1, buf.size(), f) == buf.size());
    fclose(f);

    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(buf.data(), buf.size(), &hbp, err, sizeof(err)) == 0);

    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    const int64_t t0 = 100000;
    const int64_t wms_us = (int64_t)hbp.window_ms * 1000;
    int64_t local = t0 - SHOW_SYNC_LEAD_US;
    int64_t total[4] = {0, 0, 0, 0};
    int chunks = 0;

    for (int w = 0; w < hbp.window_count; ++w) {
        const int64_t t = t0 + (int64_t)w * wms_us;
        while (local < t - SHOW_SYNC_LEAD_US) {
            tick_all(node, local, total, &chunks);
            local += 500;
        }
        show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
        ASSERT(show_plan_window(&hbp, w, t, (uint8_t)w, plan,
                                SHOW_MAX_WINDOW_FRAMES) == 1 + hbp.balls);
        mc_sync_t sync;
        ASSERT(mc_unpack_sync(plan[0].data, &sync) == 0);
        ASSERT(show_node_sync(&node, &sync, local) == 0);
        for (int ball = 0; ball < 4; ++ball) {
            mc_segment_t seg;
            ASSERT(mc_unpack_frame(plan[1 + ball].data, 8, 0, &seg) == 0);
            ASSERT(show_node_motion(&node, mc_position_field(ball),
                                    (uint8_t)(w & 7), &seg, local) == 0);
        }
        if (w == 0) {
            /* The first chunk must not start before T. */
            show_chunk_t before;
            ASSERT(show_node_tick(&node, t - 1000, &before) == 0);
        }
    }
    const int64_t end = t0 + (int64_t)hbp.window_count * wms_us + 50000;
    while (local <= end) {
        tick_all(node, local, total, &chunks);
        local += 500;
    }
    ASSERT(node.fault == 0);
    ASSERT(chunks == hbp.window_count * (hbp.window_ms / 2));
    for (int b = 0; b < 4; ++b) {
        mc_segment_t first, last;
        ASSERT(show_hbp_segment(&hbp, 0, b, &first) == 0);
        ASSERT(show_hbp_segment(&hbp, hbp.window_count - 1, b, &last) == 0);
        const int64_t want =
            (int64_t)mc_um_to_steps_axis(
                b, mc_segment_eval_um(&last, wms_us)) -
            (int64_t)mc_um_to_steps_axis(b, mc_code_to_um(first.p0));
        ASSERT(total[b] == want);
    }
    for (int i = 0; i < 4; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
#endif
    return 0;
}

static int reg_s8 = add_test("S8", test_s8_golden_playback);

/* S20 — the HBP position range is checked against the installed span, not the
 * 2 m wire range.  The golden fixture is authored around 500 mm ±50 mm; it
 * must be rejected for a span that excludes it and accepted for the
 * 1000 mm span.  The regenerated SD take is authored around 500 mm ±30 mm
 * and must fit the 1000 mm span. */
static int test_s20_span_range(void) {
    char err[64];
#ifdef SHOW_GOLDEN_HBP
    {
        FILE *f = fopen(SHOW_GOLDEN_HBP, "rb");
        ASSERT(f != NULL);
        ASSERT(fseek(f, 0, SEEK_END) == 0);
        const long size = ftell(f);
        ASSERT(size > 0);
        ASSERT(fseek(f, 0, SEEK_SET) == 0);
        std::vector<uint8_t> buf((size_t)size);
        ASSERT(fread(buf.data(), 1, buf.size(), f) == buf.size());
        fclose(f);
        show_hbp_t hbp;
        ASSERT(show_hbp_open(buf.data(), buf.size(), &hbp, err,
                              sizeof(err)) == 0);
        int32_t lo = 0, hi = 0;
        ASSERT(show_hbp_position_range(&hbp, &lo, &hi) == 0);
        /* 0…2000 mm wire range: valid. */
        ASSERT(lo >= 400000 && hi <= 600000);
        /* 10…410 mm installed span: this 500 mm-centred file is outside. */
        ASSERT(show_hbp_fits_span(&hbp, 10000, 400000) == 0);
        /* 10…1010 mm installed span: inside. */
        ASSERT(show_hbp_fits_span(&hbp, 10000, 1000000) == 1);
    }
#endif
#ifdef SHOW_SINE60_HBP
    {
        FILE *f = fopen(SHOW_SINE60_HBP, "rb");
        ASSERT(f != NULL);
        ASSERT(fseek(f, 0, SEEK_END) == 0);
        const long size = ftell(f);
        ASSERT(size > 0);
        ASSERT(fseek(f, 0, SEEK_SET) == 0);
        std::vector<uint8_t> buf((size_t)size);
        ASSERT(fread(buf.data(), 1, buf.size(), f) == buf.size());
        fclose(f);
        show_hbp_t hbp;
        ASSERT(show_hbp_open(buf.data(), buf.size(), &hbp, err,
                              sizeof(err)) == 0);
        int32_t lo = 0, hi = 0;
        ASSERT(show_hbp_position_range(&hbp, &lo, &hi) == 0);
        ASSERT(lo >= 10000 && hi <= 1010000);
        ASSERT(show_hbp_fits_span(&hbp, 10000, 1000000) == 1);
    }
#endif
    return 0;
}

static int reg_s20 = add_test("S20", test_s20_span_range);


/* ------------------------------------------------------------------ */
/*  S9 — sync-rate correction bounds crystal drift                     */
/* ------------------------------------------------------------------ */

static int test_s9_drift(void) {
    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    for (int i = 0; i < 4; ++i) map.position[i] = MC_POS_UNASSIGNED;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    const int64_t ppm = 35;
    const int64_t window_us = 30000;
    mc_sync_t sync;
    sync.dt_us = 10000;
    sync.n = 3;
    sync.seq = 0;
    int64_t worst = 0;
    for (int w = 0; w < 2000; ++w) {
        const int64_t T = (int64_t)w * window_us;
        const int64_t real = T - SHOW_SYNC_LEAD_US;   /* master send time */
        const int64_t local = real + real * ppm / 1000000;
        sync.t_us_low = (uint32_t)T;
        sync.seq = (uint8_t)w;
        ASSERT(show_node_sync(&node, &sync, local) == 0);

        const int64_t local_at_T = T + T * ppm / 1000000;
        const int64_t error = show_node_master_us(&node, local_at_T) - T;
        if (error > worst) worst = error;
        if (-error > worst) worst = -error;
    }
    /* Free-running at 35 ppm for 60 s is 2100 µs; the correction must keep it
     * far inside the 1 ms sync budget. */
    ASSERT(worst < 200);
    return 0;
}

static int reg_s9 = add_test("S9", test_s9_drift);

/* ------------------------------------------------------------------ */
/*  S10 — parser rejects values the wire cannot carry                  */
/* ------------------------------------------------------------------ */

static int test_s10_parse_limits(void) {
    char err[64];
    show_hbp_t hbp;

    /* n must fit uint8. */
    std::vector<mc_segment_t> four(4, seg_um(1000000, 0));
    std::vector<uint8_t> big_n = build_hbp(2, 2, 10, 300, 1, four);
    ASSERT(!big_n.empty());
    ASSERT(show_hbp_open(big_n.data(), big_n.size(), &hbp, err,
                          sizeof(err)) == -1);

    /* dt_ms * 1000 must fit uint16. */
    std::vector<uint8_t> big_dt = build_hbp(2, 2, 100, 1, 1, four);
    ASSERT(!big_dt.empty());
    ASSERT(show_hbp_open(big_dt.data(), big_dt.size(), &hbp, err,
                          sizeof(err)) == -1);

    /* 120 balls in a 3 ms window cannot fit the 60 % bus budget. */
    std::vector<mc_segment_t> full(120 * 2, seg_um(1000000, 0));
    std::vector<uint8_t> short_window = build_hbp(10, 12, 1, 3, 2, full);
    ASSERT(!short_window.empty());
    ASSERT(show_hbp_open(short_window.data(), short_window.size(), &hbp, err,
                          sizeof(err)) == -1);

    /* The 30 ms golden geometry is accepted. */
    std::vector<mc_segment_t> ok(120, seg_um(1000000, 0));
    std::vector<uint8_t> good = build_hbp(10, 12, 10, 3, 1, ok);
    ASSERT(!good.empty());
    ASSERT(show_hbp_open(good.data(), good.size(), &hbp, err, sizeof(err)) == 0);
    ASSERT(hbp.window_ms == 30);
    return 0;
}

static int reg_s10 = add_test("S10", test_s10_parse_limits);

/* ------------------------------------------------------------------ */
/*  S11 — duplicate / older sync frames cannot rewind the window        */
/* ------------------------------------------------------------------ */

static int test_s11_sync_seq(void) {
    show_node_t node;
    show_node_init(&node);
    mc_sync_t s;
    s.dt_us = 10000;
    s.n = 3;
    s.t_us_low = 0;
    s.seq = 5;
    ASSERT(show_node_sync(&node, &s, 1000000) == 0);
    ASSERT(node.sync_seq == 5);
    const int64_t offset = node.offset_us;
    const int64_t ws = node.window_start_us;

    /* Duplicate seq is dropped and leaves the clock untouched. */
    ASSERT(show_node_sync(&node, &s, 2000000) == 0);
    ASSERT(node.sync_seq == 5);
    ASSERT(node.offset_us == offset);
    ASSERT(node.window_start_us == ws);

    /* Older seq is dropped even though it carries a later t_us_low. */
    s.seq = 4;
    s.t_us_low = 30000;
    ASSERT(show_node_sync(&node, &s, 3000000) == 0);
    ASSERT(node.sync_seq == 5);
    ASSERT(node.window_start_us == ws);

    /* The following seq is accepted. */
    s.seq = 6;
    s.t_us_low = 30000;
    ASSERT(show_node_sync(&node, &s, 4000000) == 0);
    ASSERT(node.sync_seq == 6);
    ASSERT(node.window_start_us == 30000);
    return 0;
}

static int reg_s11 = add_test("S11", test_s11_sync_seq);

/* ------------------------------------------------------------------ */
/*  S12 — the pending ring buffers a whole lookahead, then faults      */
/* ------------------------------------------------------------------ */

static int test_s12_pending_ring(void) {
    show_node_t node;
    show_node_init(&node);
    mc_posmap_t map;
    map.position[0] = 0;   /* motor 0 drives grid position 0 */
    map.position[1] = MC_POS_UNASSIGNED;
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);

    const int64_t window_us = 30000;
    mc_sync_t s;
    s.dt_us = 10000;
    s.n = 3;
    mc_segment_t seg;
    seg.p0 = mc_um_to_code(1000000);
    seg.v0 = 0;
    seg.a0 = 0;
    seg.j = 0;

    for (int w = 0; w < SHOW_PENDING_RING; ++w) {
        s.t_us_low = (uint32_t)((int64_t)w * window_us);
        s.seq = (uint8_t)w;
        ASSERT(show_node_sync(&node, &s, (int64_t)w * window_us) == 0);
        ASSERT(show_node_motion(&node, mc_position_field(0),
                                (uint8_t)(w & 7), &seg, 0) == 0);
    }
    ASSERT(node.pending_count[0] == SHOW_PENDING_RING);

    /* One frame beyond the ring is an underrun, not silent loss. */
    s.t_us_low = (uint32_t)((int64_t)SHOW_PENDING_RING * window_us);
    s.seq = (uint8_t)SHOW_PENDING_RING;
    ASSERT(show_node_sync(&node, &s,
                          (int64_t)SHOW_PENDING_RING * window_us) == 0);
    ASSERT(show_node_motion(&node, mc_position_field(0),
                            (uint8_t)(SHOW_PENDING_RING & 7), &seg, 0) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    return 0;
}

static int reg_s12 = add_test("S12", test_s12_pending_ring);

/* ------------------------------------------------------------------ */
/*  S13 — per-axis drum calibration drives the step conversion         */
/* ------------------------------------------------------------------ */

static int test_s13_axis_calibration(void) {
    mc_core_reset();
    ASSERT(mc_axis_steps_per_mm_q16(0) == MC_STEPS_PER_MM_Q16);

    /* A 20 mm drum at 1/16 is exactly twice the 40 mm default. */
    const int32_t half_drum = 2 * MC_STEPS_PER_MM_Q16;
    ASSERT(mc_set_axis_steps_per_mm_q16(0, half_drum) == 0);
    ASSERT(mc_axis_steps_per_mm_q16(0) == half_drum);
    ASSERT(mc_axis_steps_per_mm_q16(1) == MC_STEPS_PER_MM_Q16);
    ASSERT(mc_set_axis_steps_per_mm_q16(MC_AXIS_COUNT, half_drum) == -1);
    ASSERT(mc_set_axis_steps_per_mm_q16(0, 0) == -1);

    ASSERT(mc_um_to_steps_axis(0, 2000000) == 101859);
    ASSERT(mc_um_to_steps_axis(1, 2000000) == 50930);
    const int32_t back0 =
        mc_steps_to_um_axis(0, mc_um_to_steps_axis(0, 2000000));
    const int32_t back1 =
        mc_steps_to_um_axis(1, mc_um_to_steps_axis(1, 2000000));
    ASSERT(back0 > 2000000 - 20 && back0 < 2000000 + 20);
    ASSERT(back1 > 2000000 - 20 && back1 < 2000000 + 20);

    /* Calibration is configuration, not show state: reset keeps it. */
    mc_core_reset();
    ASSERT(mc_axis_steps_per_mm_q16(0) == half_drum);

    /* 100 mm/s for 4 ms is 400 µm: 20.4 half-drum steps, 10.2 default;
     * downward travel is positive steps. */
    mc_segment_t seg;
    seg.p0 = mc_um_to_code(0);
    seg.v0 = mc_speed_encode(100000);
    seg.a0 = 0;
    seg.j = 0;
    ASSERT(mc_trajectory_push(0, 0, 0, 10000, &seg) == 0);
    ASSERT(mc_trajectory_push(1, 0, 0, 10000, &seg) == 0);
    int16_t steps[4];
    uint16_t ticks = 0;
    ASSERT(mc_step_chunk(steps, &ticks, 4000, 4000) == 0);
    ASSERT(steps[0] == 20);
    ASSERT(steps[1] == 10);

    mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16);
    mc_core_reset();
    return 0;
}

static int reg_s13 = add_test("S13", test_s13_axis_calibration);

/* ------------------------------------------------------------------ */
/*  S14 — drum circumference maps to steps/mm                          */
/* ------------------------------------------------------------------ */

static int test_s14_drum_circumference(void) {
    ASSERT(mc_steps_per_mm_q16_from_circumference_0p1mm(0) ==
           MC_STEPS_PER_MM_Q16);

    /* 125.7 mm circumference ≈ the 40 mm drum.
     * mechanical_analysis.md "Doubled drive": one payout revolution
     * moves the load by C. N counts the trip down and the trip back,
     * so the one-way length is N×C/2. 3200 microsteps (200 × 1/16)
     * at this circumference are 125.7 mm, not 62.85 mm. */
    const int32_t q = mc_steps_per_mm_q16_from_circumference_0p1mm(1257);
    ASSERT(q > 1668000 && q < 1668800);
    ASSERT(mc_set_axis_steps_per_mm_q16(2, q) == 0);
    ASSERT(mc_steps_to_um_axis(2, 3200) == 125700);

    /* A 20 mm drum (62.8 mm circumference) is about double. */
    const int32_t q20 = mc_steps_per_mm_q16_from_circumference_0p1mm(628);
    ASSERT(q20 > 2 * q - 5000 && q20 < 2 * q + 5000);

    /* Out-of-range circumferences are rejected, not clamped. */
    ASSERT(mc_steps_per_mm_q16_from_circumference_0p1mm(100) == 0);
    ASSERT(mc_steps_per_mm_q16_from_circumference_0p1mm(5000) == 0);

    /* The derived value is a valid axis calibration. */
    ASSERT(mc_set_axis_steps_per_mm_q16(2, q) == 0);
    ASSERT(mc_axis_steps_per_mm_q16(2) == q);
    mc_set_axis_steps_per_mm_q16(2, MC_STEPS_PER_MM_Q16);
    return 0;
}

static int reg_s14 = add_test("S14", test_s14_drum_circumference);

/* ------------------------------------------------------------------ */
/*  S15 — drum calibration travels in one PARAM/DRUM frame (4 × 12 bit) */
/* ------------------------------------------------------------------ */

static int test_s15_param_drum(void) {
    const uint16_t circ[MC_AXES_PER_NODE] = {1257, 628, 0, 4000};
    uint8_t b[8];
    ASSERT(mc_pack_param_drum(circ, b) == 0);
    ASSERT(b[0] == MC_PARAM_DRUM);

    uint16_t out[MC_AXES_PER_NODE];
    ASSERT(mc_unpack_param_drum(b, 8, out) == 0);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) ASSERT(out[i] == circ[i]);

    const uint16_t too_big[MC_AXES_PER_NODE] = {4096, 0, 0, 0};
    ASSERT(mc_pack_param_drum(too_big, b) == -1);
    ASSERT(mc_unpack_param_drum(b, 7, out) == -1);
    b[0] = 1;
    ASSERT(mc_unpack_param_drum(b, 8, out) == -1);
    return 0;
}

static int reg_s15 = add_test("S15", test_s15_param_drum);

/* ------------------------------------------------------------------ */
/*  S16 — a single outlier sync cannot drag the timeline               */
/* ------------------------------------------------------------------ */

static int test_s16_drift_bound(void) {
    show_node_t node;
    show_node_init(&node);
    mc_sync_t s;
    s.dt_us = 10000;
    s.n = 3;
    s.t_us_low = 0;
    s.seq = 0;
    ASSERT(show_node_sync(&node, &s, 1000000) == 0);
    const int64_t off0 = node.offset_us;

    /* A 1000 s window jump would otherwise be a 60 ms correction. */
    s.t_us_low = 1000000000u;
    s.seq = 1;
    ASSERT(show_node_sync(&node, &s, 2000000) == 0);
    const int64_t delta = node.offset_us - off0;
    ASSERT(delta <= 2000 && delta >= -2000);
    ASSERT(delta != 0);
    return 0;
}

static int reg_s16 = add_test("S16", test_s16_drift_bound);

/* ------------------------------------------------------------------ */
/*  S17 — the 8-byte miss report carries 4 × 8 tag masks + group      */
/* ------------------------------------------------------------------ */

static int test_s17_miss_report(void) {
    show_miss_t m;
    show_miss_init(&m, 3);
    uint8_t out[8];
    ASSERT(show_miss_pack(&m, out) == -1);   /* nothing to report yet */

    uint8_t rec[MC_AXES_PER_NODE];
    for (int tag = 0; tag < SHOW_MISS_TAGS; ++tag) {
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) rec[i] = 1;
        if (tag == 3) rec[2] = 0;
        if (tag == 7) rec[0] = 0;
        show_miss_add(&m, rec, (uint8_t)tag);
    }
    ASSERT(show_miss_due(&m) == 1);
    ASSERT(show_miss_pack(&m, out) == 0);
    ASSERT(show_miss_due(&m) == 0);
    ASSERT(out[0] == 3 && out[1] == 0);
    ASSERT((out[6] & 0x01u) != 0);

    uint16_t mask[MC_AXES_PER_NODE];
    uint8_t group = 0xFF, counter = 0xFF, flags = 0xFF;
    ASSERT(show_miss_unpack(out, mask, &group, &counter, &flags) == 0);
    const uint16_t full = (uint16_t)((1u << SHOW_MISS_TAGS) - 1u);
    ASSERT(mask[0] == (uint16_t)(full & ~(1u << 7)));
    ASSERT(mask[1] == full);
    ASSERT(mask[2] == (uint16_t)(full & ~(1u << 3)));
    ASSERT(mask[3] == full);
    ASSERT(group == 3 && counter == 0 && flags == 1);

    /* The next group advances the group id and the counter. */
    for (int tag = 0; tag < SHOW_MISS_TAGS; ++tag) {
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) rec[i] = 1;
        show_miss_add(&m, rec, (uint8_t)tag);
    }
    ASSERT(show_miss_due(&m) == 1);
    ASSERT(show_miss_pack(&m, out) == 0);
    ASSERT(out[0] == 4);
    ASSERT(out[1] == 1);
    ASSERT(out[6] == 0);
    return 0;
}

static int reg_s17 = add_test("S17", test_s17_miss_report);

/* ------------------------------------------------------------------ */
/*  S18 — MISS ignores axes without an assigned position               */
/* ------------------------------------------------------------------ */

static int test_s18_miss_unassigned(void) {
    show_miss_t m;
    show_miss_init(&m, 0);
    uint8_t rx[MC_AXES_PER_NODE] = {0xFF, 0x00, 0x00, 0x00};
    uint8_t position[MC_AXES_PER_NODE] = {7, MC_POS_UNASSIGNED,
                                          MC_POS_UNASSIGNED,
                                          MC_POS_UNASSIGNED};
    show_miss_finalize(&m, rx, position);
    ASSERT(show_miss_due(&m) == 1);
    uint8_t out[8];
    ASSERT(show_miss_pack(&m, out) == 0);
    ASSERT(out[2] == 0xFF);   /* assigned axis: all tags received */
    ASSERT(out[3] == 0xFF);   /* unused axes are not "missing" */
    ASSERT(out[4] == 0xFF);
    ASSERT(out[5] == 0xFF);
    ASSERT(out[6] == 0x00);   /* no missed frame, so no false MISS alarm */

    /* A real miss on an assigned axis keeps the flag and the clear bit. */
    show_miss_init(&m, 0);
    rx[0] = 0x7F;             /* tag 7 did not arrive */
    show_miss_finalize(&m, rx, position);
    ASSERT(show_miss_pack(&m, out) == 0);
    ASSERT(out[2] == 0x7F);
    ASSERT(out[3] == 0xFF);
    ASSERT(out[6] == 0x01);
    return 0;
}

static int reg_s18 = add_test("S18", test_s18_miss_unassigned);
/* ------------------------------------------------------------------ */
/*  S19 — a large backward sync jump re-anchors to a restarted master  */
/* ------------------------------------------------------------------ */

static int test_s19_sync_restart(void) {
    show_node_t node;
    show_node_init(&node);
    mc_sync_t s;
    s.dt_us = 10000;
    s.n = 3;
    s.t_us_low = 0;
    s.seq = 40;
    ASSERT(show_node_sync(&node, &s, 1000000) == 0);
    ASSERT(node.sync_seq == 40);
    ASSERT(node.synced == 1);

    /* Stale pending frames from the old take must not survive the re-anchor. */
    node.pending_count[0] = 7;
    node.pending_count[1] = 2;

    /* A small backward step is still a duplicate, not a restart. */
    s.seq = 39;
    ASSERT(show_node_sync(&node, &s, 2000000) == 0);
    ASSERT(node.sync_seq == 40);
    ASSERT(node.pending_count[0] == 7);

    /* Seq 0 after 40 is a new master epoch: reset and accept it. */
    s.seq = 0;
    s.t_us_low = 0;
    ASSERT(show_node_sync(&node, &s, 3000000) == 0);
    ASSERT(node.sync_seq == 0);
    ASSERT(node.synced == 1);
    ASSERT(node.pending_count[0] == 0);
    ASSERT(node.pending_count[1] == 0);
    ASSERT(node.window_start_us == 0);
    return 0;
}

static int reg_s19 = add_test("S19", test_s19_sync_restart);

// Coverage: NULL paths + tag masking + unpack NULLs + MC_POS_UNASSIGNED.
static int test_cov_show_miss(void) {
    show_miss_t m;
    show_miss_init(NULL, 0);            // null init
    show_miss_init(&m, 3);
    uint8_t rx[MC_AXES_PER_NODE] = {0};
    uint8_t pos[MC_AXES_PER_NODE] = {0};
    // null args
    show_miss_add(NULL, rx, 0);
    show_miss_add(&m, NULL, 0);
    show_miss_add(&m, rx, SHOW_MISS_TAGS);  // tag out of range
    // received[i] both ways
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) rx[i] = 1;
    show_miss_add(&m, rx, 0);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) rx[i] = 0;
    show_miss_add(&m, rx, 1);
    // finalize nulls + MC_POS_UNASSIGNED
    show_miss_finalize(NULL, rx, pos);
    show_miss_finalize(&m, NULL, pos);
    show_miss_finalize(&m, rx, NULL);
    pos[0] = MC_POS_UNASSIGNED;
    show_miss_finalize(&m, rx, pos);
    // due null
    ASSERT(show_miss_due(NULL) == 0);
    // pack nulls + not due
    uint8_t out[8];
    ASSERT(show_miss_pack(NULL, out) == -1);
    ASSERT(show_miss_pack(&m, NULL) == -1);
    show_miss_t empty; show_miss_init(&empty, 0);
    ASSERT(show_miss_pack(&empty, out) == -1);  // not due
    // unpack nulls + group/counter/flags nulls
    uint16_t mask[MC_AXES_PER_NODE];
    uint8_t in[8] = {0};
    ASSERT(show_miss_unpack(NULL, mask, NULL, NULL, NULL) == -1);
    ASSERT(show_miss_unpack(in, NULL, NULL, NULL, NULL) == -1);
    uint8_t grp, ctr, fl;
    ASSERT(show_miss_unpack(in, mask, &grp, &ctr, &fl) == 0);
    ASSERT(show_miss_unpack(in, mask, NULL, NULL, NULL) == 0);
    return 0;
}
static int reg_cov_miss = add_test("cov show_miss", test_cov_show_miss);

// Coverage for show_node fault paths.
static int test_cov_show_node_faults(void) {
    show_node_t n;
    show_node_init(&n);
    // synced
    mc_sync_t sync; memset(&sync,0,sizeof(sync));
    sync.dt_us = 2000; sync.n = 1; sync.seq = 0; sync.t_us_low = 0;
    // synced via show_node_sync if it succeeds
    show_node_sync(&n, &sync, 0);
    n.synced = 1;
    // has_motion via pending_count
    n.pending_count[0] = 1;
    show_chunk_t out;
    // sync lost: has_motion && local_us - last_sync > kTimeoutUs
    int64_t big = n.last_sync_local_us + SHOW_SYNC_TIMEOUT_US + 100;
    (void)show_node_tick(&n, big, &out);
    return 0;
}
static int reg_cov_node = add_test("cov show_node faults", test_cov_show_node_faults);

// Coverage: show_hbp_open error paths.
static int test_cov_hbp_parse(void) {
    show_hbp_t out; char err[64];
    uint8_t buf[256]; memset(buf,0,sizeof(buf));
    // null
    ASSERT(show_hbp_open(NULL, 16, &out, err, sizeof(err)) == -1);
    ASSERT(show_hbp_open(buf, 16, NULL, err, sizeof(err)) == -1);
    // not HBP3
    ASSERT(show_hbp_open(buf, 16, &out, err, sizeof(err)) == -1);
    // HBP3 magic but truncated header
    buf[0]='H'; buf[1]='B'; buf[2]='P'; buf[3]=0x03;
    ASSERT(show_hbp_open(buf, 5, &out, err, sizeof(err)) == -1);   // truncated header (<16)
    ASSERT(show_hbp_open(buf, 16, &out, err, sizeof(err)) == -1);  // version/fields/etc
    // null error buffers
    ASSERT(show_hbp_open(NULL, 16, &out, NULL, 0) == -1);
    return 0;
}
static int reg_cov_hbp = add_test("cov hbp parse", test_cov_hbp_parse);

/* ------------------------------------------------------------------ */
/*  Node fault paths: underrun, join failure, chunk limit             */
/* ------------------------------------------------------------------ */

static mc_sync_t mk_sync(int64_t t_us, uint16_t dt_us, uint8_t n,
                         uint8_t seq) {
    mc_sync_t s;
    s.t_us_low = (uint32_t)t_us;
    s.dt_us = dt_us;
    s.n = n;
    s.seq = seq;
    return s;
}

static int axis0_map(show_node_t *node) {
    show_node_init(node);
    mc_posmap_t map;
    map.position[0] = 0;
    map.position[1] = MC_POS_UNASSIGNED;
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    return show_node_set_posmap(node, &map);
}

/* A window is announced but its frame never arrives: activate reports an
 * UNDERRUN fault instead of starting with a hole. */
static int test_node_underrun_on_activate(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    const int64_t T = 1000000;
    mc_sync_t s = mk_sync(T, 2000, 10, 1);
    ASSERT(show_node_sync(&node, &s, T - SHOW_SYNC_LEAD_US) == 0);
    show_chunk_t out;
    ASSERT(show_node_tick(&node, T, &out) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  Phase B — the node's join rule and the tracking-loop correction     */
/* ------------------------------------------------------------------ */

/* The panel is a dumb feeder (todo/20 §0): it streams frames and syncs and
 * knows nothing about the axes' convergence.  Its feed-ahead is 5 s (Phase D
 * sets show_player's kLookaheadUs accordingly).  The driver below mirrors
 * that feed: each window's frame 5 s and its sync 20 ms ahead
 * (send-ahead order), ticking the node every 2 ms. */
const int64_t kFeedAheadUs = 5000000;
const int kStreamMax = 1024;

struct stream_sample_t {
    int64_t t;
    bool taken;
    int32_t p;        /* mc_eval(0, t) at the sample */
    int32_t end_p;    /* mc_axis_end at the sample */
    int32_t end_v;
    int known;
};

struct stream_t {
    show_node_t *node;
    int64_t t0;              /* master time of window 0 */
    int64_t win_us;          /* window cadence */
    int n_windows;
    int seq0;
    mc_segment_t seg[kStreamMax];
    int fires;               /* 0 -> nonzero transitions of transition_end */
    int64_t fire_end;        /* planned landing at the first fire */
    int64_t fire_safety;     /* stuck-correction deadline at the first fire */
    int64_t fault_t;         /* master time of the first fault, else -1 */
    bool clobber_at_fire;    /* B6: simulate a stuck correction */
    int64_t clobber_end, clobber_safety;
    stream_sample_t samples[4];
    int n_samples;
};

static void stream_init(stream_t *st, show_node_t *node, int64_t t0,
                        int64_t win_us, int n_windows, int seq0) {
    memset(st, 0, sizeof(*st));
    st->node = node;
    st->t0 = t0;
    st->win_us = win_us;
    st->n_windows = n_windows;
    st->seq0 = seq0;
    st->fault_t = -1;
}

static void stream_sample(stream_t *st, int64_t t) {
    st->samples[st->n_samples].t = t;
    st->samples[st->n_samples].taken = false;
    ++st->n_samples;
}

/* Run the stream until t_end (master time) or the node faults; st->fault_t
 * then records when.  Returns the last master time reached. */
static int64_t stream_run(stream_t *st, int64_t t_end) {
    show_chunk_t out;
    int64_t prev_end = st->node->corr_end_us[0];
    int next_frame = 0, next_sync = 0;
    for (int64_t t = st->t0 - kFeedAheadUs - 100000; t <= t_end; t += 2000) {
        /* The panel streams windows in order: each frame kFeedAheadUs and
         * each sync SHOW_SYNC_LEAD_US before its window's T. */
        while (next_frame < st->n_windows &&
               t >= st->t0 + (int64_t)next_frame * st->win_us -
                       kFeedAheadUs) {
            ASSERT(show_node_motion_motor(
                       st->node, 0, (uint8_t)((st->seq0 + next_frame) & 7),
                       &st->seg[next_frame], t) == 0);
            ++next_frame;
        }
        while (next_sync < st->n_windows &&
               t >= st->t0 + (int64_t)next_sync * st->win_us -
                       SHOW_SYNC_LEAD_US) {
            const mc_sync_t s =
                mk_sync(st->t0 + (int64_t)next_sync * st->win_us, 1000,
                        (uint8_t)(st->win_us / 1000),
                        (uint8_t)(st->seq0 + next_sync));
            ASSERT(show_node_sync(st->node, &s, t) == 0);
            ++next_sync;
        }
        const int rc = show_node_tick(st->node, t, &out);
        const int64_t end = st->node->corr_end_us[0];
        if (end > 0 && prev_end == 0) {
            ++st->fires;
            if (st->fires == 1) {
                st->fire_end = end;
                st->fire_safety = st->node->corr_safety_us[0];
                if (st->clobber_at_fire) {
                    st->node->corr_end_us[0] = st->clobber_end;
                    st->node->corr_safety_us[0] = st->clobber_safety;
                }
            }
        }
        prev_end = end;
        for (int i = 0; i < st->n_samples; ++i) {
            if (!st->samples[i].taken && t >= st->samples[i].t) {
                st->samples[i].taken = true;
                st->samples[i].p = mc_eval(0, st->samples[i].t);
                st->samples[i].known = 0;
                (void)mc_axis_end(0, &st->samples[i].end_p,
                                  &st->samples[i].end_v,
                                  &st->samples[i].known);
            }
        }
        if (rc < 0 && st->fault_t < 0) {
            st->fault_t = t;
            return t;
        }
    }
    return t_end;
}

static int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }

/* B1 — the setpoint evaluator: the covering window's frame at t − T_window,
 * the first frame's start before the first window, and the end-hold (the
 * last frame's end) after the last buffered window (todo/20 B1). */
static int test_s_setpoint_across_windows(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    const int64_t T = 1000000;
    mc_segment_t sp;
    int64_t tau = -1;

    /* Not synced: the setpoint is undefined. */
    ASSERT(show_setpoint_at(&node, 0, T, &sp, &tau) == -1);

    mc_sync_t s = mk_sync(T, 1000, 3, 1);   /* 3 ms windows */
    ASSERT(show_node_sync(&node, &s, T - SHOW_SYNC_LEAD_US) == 0);
    ASSERT(show_setpoint_at(&node, 0, T, &sp, &tau) == -1);  /* empty ring */

    mc_segment_t f0 = seg_um(1000000, 100000);
    mc_segment_t f1 = seg_um(1100000, 50000);
    mc_segment_t f2 = seg_um(1200000, 200000);
    ASSERT(show_node_motion_motor(&node, 0, 1, &f0, T - 4000000) == 0);
    ASSERT(show_node_motion_motor(&node, 0, 2, &f1, T - 4000000) == 0);
    ASSERT(show_node_motion_motor(&node, 0, 3, &f2, T - 4000000) == 0);

    /* Before the first window: hold the first frame's start. */
    ASSERT(show_setpoint_at(&node, 0, T - 1000, &sp, &tau) == 0);
    ASSERT(tau == 0);
    ASSERT(mc_segment_eval_um(&sp, tau) == mc_code_to_um(f0.p0));
    ASSERT(mc_segment_speed_um_s(&sp, tau) == 100000);

    /* Inside window 0: the covering frame at t − T. */
    ASSERT(show_setpoint_at(&node, 0, T + 1000, &sp, &tau) == 0);
    ASSERT(tau == 1000);
    ASSERT(mc_segment_eval_um(&sp, tau) == mc_code_to_um(f0.p0) + 100);

    /* Inside window 1. */
    ASSERT(show_setpoint_at(&node, 0, T + 3000 + 500, &sp, &tau) == 0);
    ASSERT(tau == 500);
    ASSERT(mc_segment_eval_um(&sp, tau) == mc_code_to_um(f1.p0) + 25);
    ASSERT(mc_segment_speed_um_s(&sp, tau) == 50000);

    /* Inside window 2. */
    ASSERT(show_setpoint_at(&node, 0, T + 6000 + 1000, &sp, &tau) == 0);
    ASSERT(tau == 1000);
    ASSERT(mc_segment_eval_um(&sp, tau) == mc_code_to_um(f2.p0) + 200);

    /* Past the last buffered window: the end-hold at the last frame's end. */
    ASSERT(show_setpoint_at(&node, 0, T + 9000 + 5000, &sp, &tau) == 0);
    ASSERT(tau == 3000);
    ASSERT(mc_segment_eval_um(&sp, tau) == mc_code_to_um(f2.p0) + 600);
    ASSERT(mc_segment_speed_um_s(&sp, tau) == 200000);
    return 0;
}

/* B2 — the old corruption case now readjusts: a frame that
 * does not join the animation end, arriving with its sync, starts a
 * correction that rides the animation instead of faulting; a frame that
 * joins still activates immediately. */
static int test_node_readjusts_on_any_gap(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = 40000;            /* the 40 ms house cadence */
    stream_t st;
    stream_init(&st, &node, T0, win, 112, 1);
    st.seg[0] = seg_um(1000000, 100000);  /* joins: the idle axis accepts it */
    for (int k = 1; k < 112; ++k)
        st.seg[k] = seg_um(1100000 + (k - 1) * 4000, 100000);
    /* Window 0 plays immediately (the zero-gap identity).  1 s after the
     * fire the axis must be off the animation's path; 2 ms before the
     * landing the axis end is the planned landing state. */
    stream_sample(&st, T0 + 20000);
    stream_sample(&st, T0 + win + 1000000);
    stream_sample(&st, T0 + win + MC_TRANSITION_D_US - 2000);

    stream_run(&st, T0 + 112 * win);

    /* One correction at window 1 — no FOLLOWING, no JOIN (the old
     * MC_FAULT_JOIN path for gapped frames is gone). */
    ASSERT(st.fires == 1);
    ASSERT(st.fault_t < 0);
    ASSERT(node.fault == 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) == 0);
    ASSERT(st.fire_end == T0 + win + MC_TRANSITION_D_US);
    ASSERT(st.fire_safety ==
           T0 + win + MC_TRANSITION_D_MAX_US + SHOW_SYNC_TIMEOUT_US);

    /* Window 0 activated immediately: 20 ms in, the axis is exactly on its
     * frame (the rule zeros out). */
    ASSERT(st.samples[0].p == mc_segment_eval_um(&st.seg[0], 20000));

    /* 1 s after the fire the correction rides: the axis is animation +
     * correction (≈81 mm off the frame path for this 96 mm gap), never a
     * chord that left the animation. */
    ASSERT(abs_i32(st.samples[1].p - 1200000) > 33);

    /* The landing is on the animation: at t_f + D the axis end is the
     * covering window's state. */
    ASSERT(st.samples[2].known);
    ASSERT(abs_i32(st.samples[2].end_p - mc_um_to_code(1500000)) <= 1);
    ASSERT(abs_i32(st.samples[2].end_v - mc_speed_encode(100000)) <= 1);

    /* After the landing the window covering it (101) joined without
     * re-firing, and playback continued to the end of the stream. */
    ASSERT(abs_i32(mc_eval(0, T0 + 111 * win + 2000) -
                   mc_segment_eval_um(&st.seg[111], 2000)) <= 3 * 33);
    return 0;
}

/* B3 — the correction lands on the animation at t_f + D, not on the
 * stale arriving frame.  The axis is seeded 60000 µm below
 * the first frame (the D5 arbitrary-start case); 4 s later it must sit
 * exactly on the animation's state at t_f + D — 400000 µm past the frame
 * it fired from — and the window covering t_f + D must join without
 * re-firing. */
static int test_s_lands_on_setpoint_not_stale_frame(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    ASSERT(mc_axis_seed(0, 1000000) == 0);   /* D5: homed, at rest */
    const int64_t T0 = 1000000;
    const int64_t win = 40000;               /* D is exactly 100 windows */
    stream_t st;
    stream_init(&st, &node, T0, win, 112, 1);
    for (int k = 0; k < 112; ++k)
        st.seg[k] = seg_um(1060000 + k * 4000, 100000);
    /* 2 ms before the landing: the planned landing state.  2 ms after it:
     * the resumed window plays. */
    stream_sample(&st, T0 + MC_TRANSITION_D_US - 2000);
    stream_sample(&st, T0 + MC_TRANSITION_D_US + 2000);

    stream_run(&st, T0 + 112 * win);

    ASSERT(st.fires == 1);
    ASSERT(st.fault_t < 0);
    ASSERT(node.fault == 0);
    ASSERT(st.fire_end == T0 + MC_TRANSITION_D_US);

    /* The landing state is the animation at t_f + D: 1460000 µm, 400000 µm
     * (≈12285 codes) past the frame it fired from — landing on the stale
     * frame would have been 1060000. */
    ASSERT(st.samples[0].known);
    ASSERT(abs_i32(st.samples[0].end_p - mc_um_to_code(1460000)) <= 1);
    ASSERT(abs_i32(st.samples[0].end_v - mc_speed_encode(100000)) <= 1);
    ASSERT(abs_i32(st.samples[0].end_p - mc_um_to_code(1060000)) > 10000);

    /* The window covering the landing (100) activated and plays — not
     * window 0, not a re-fire. */
    ASSERT(abs_i32(st.samples[1].p -
                   mc_segment_eval_um(&st.seg[100], 2000)) <= 3 * 33);
    return 0;
}

/* B4 — a 4 s correction over 30 ms windows rides the animation across
 * ~133 windows and resumes on time (replacing the old window
 * absorption): no fault, the axis runs every window — frame + correction,
 * the landing is the policy duration itself (not window-rounded), and the
 * window covering the landing plays after it. */
static int test_s_correction_rides_windows(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    ASSERT(mc_axis_seed(0, 1000000) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = 30000;               /* 4 s = 133.33 windows */
    stream_t st;
    stream_init(&st, &node, T0, win, 145, 1);
    for (int k = 0; k < 145; ++k)
        st.seg[k] = seg_um(1060000 + k * 3000, 100000);

    /* The correction for the seed gap: −60 mm position, −0.1 m/s speed,
     * the policy duration.  The expected trajectory is animation +
     * correction — the frame is never dropped. */
    int32_t dur = 0;
    ASSERT(mc_correction_duration(-60000, -100000, &dur) == 0);
    ASSERT(dur == MC_TRANSITION_D_US);
    mc_transition_t corr;
    ASSERT(mc_correction_plan(-60000, -100000, dur, &corr) == 0);

    /* Windows 10, 50 and 90 inside the correction, and the window
     * covering the landing time (133), just past the landing. */
    stream_sample(&st, T0 + 10 * win);
    stream_sample(&st, T0 + 50 * win);
    stream_sample(&st, T0 + 90 * win);
    stream_sample(&st, T0 + 133 * win + 10000);

    stream_run(&st, T0 + 145 * win);

    ASSERT(st.fires == 1);
    ASSERT(st.fault_t < 0);
    ASSERT(node.fault == 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) == 0);
    /* The landing is the policy duration itself — the correction rides the
     * animation continuously, so there is no window-grid rounding (the
     * 30 ms cadence gives 133.33 windows over 4 s). */
    ASSERT(st.fire_end == T0 + MC_TRANSITION_D_US);
    ASSERT(st.fire_safety ==
           T0 + MC_TRANSITION_D_MAX_US + SHOW_SYNC_TIMEOUT_US);

    /* The correction rides: at every sample the axis is exactly animation
     * + correction — no window of the span was dropped or absorbed. */
    for (int i = 0; i < 4; ++i) {
        const int64_t t = st.samples[i].t;
        const int64_t k = (t - T0) / win;
        const int64_t tau = t - (T0 + k * win);
        const int32_t p_anim = mc_segment_eval_um(&st.seg[k], tau);
        const int32_t c = mc_transition_eval_um(&corr, (int32_t)(t - T0));
        ASSERT(abs_i32(st.samples[i].p - (p_anim + c)) <= 33);
    }

    /* After the landing the axis sits on the animation: window 133 (the
     * window covering the landing time) plays, and at the end of the run
     * the axis plays the last window — its position is ≈390 mm past
     * window 0's frame. */
    ASSERT(st.samples[3].known);
    ASSERT(abs_i32(st.samples[3].end_p - mc_um_to_code(1462000)) <= 1);
    const int32_t p_last = mc_eval(0, T0 + 144 * win + 2000);
    ASSERT(abs_i32(p_last - mc_segment_eval_um(&st.seg[144], 2000)) <= 3 * 33);
    ASSERT(abs_i32(p_last - 1060000) > 300000);
    return 0;
}

/* B5 — playlist concatenation: animation 2's first frame
 * carries a position and a velocity delta; exactly one correction fires
 * at the boundary, it rides the animation and lands at the policy
 * duration D, animation 2 plays from there with no further faults, and
 * the timeline is continuous (no STOP between the two — the syncs keep
 * flowing and the node never resets). */
static int test_s_playlist_boundary_readjusts_once(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = 40000;
    stream_t st;
    stream_init(&st, &node, T0, win, 220, 1);
    for (int k = 0; k < 100; ++k)          /* animation 1: 0.1 m/s */
        st.seg[k] = seg_um(1000000 + k * 4000, 100000);
    for (int k = 100; k < 220; ++k)        /* animation 2: +60 mm, 0.11 m/s */
        st.seg[k] = seg_um(1460000 + (k - 100) * 4400, 110000);
    /* 1 s after the boundary fire the correction runs; 2 ms before the
     * landing the axis end is the planned state; 2 ms after, animation 2
     * plays. */
    stream_sample(&st, T0 + 100 * win + 1000000);
    stream_sample(&st, T0 + 200 * win - 2000);
    stream_sample(&st, T0 + 205 * win + 2000);

    stream_run(&st, T0 + 220 * win);

    /* Exactly one correction — at the boundary, not inside either
     * animation and not again after the landing. */
    ASSERT(st.fires == 1);
    ASSERT(st.fire_end == T0 + 100 * win + MC_TRANSITION_D_US);
    ASSERT(st.fault_t < 0);
    ASSERT(node.fault == 0);
    ASSERT(node.synced == 1);

    /* 1 s after the fire the axis is off animation 2's path (≈56250 µm). */
    ASSERT(abs_i32(st.samples[0].p - 1570000) > 1000);

    /* The landing is on the animation: animation 2's window-200 state,
     * position and velocity. */
    ASSERT(st.samples[1].known);
    ASSERT(abs_i32(st.samples[1].end_p - mc_um_to_code(1900000)) <= 1);
    ASSERT(abs_i32(st.samples[1].end_v - mc_speed_encode(110000)) <= 1);

    /* Animation 2 plays from there, and the timeline stayed continuous. */
    ASSERT(abs_i32(st.samples[2].p -
                   mc_segment_eval_um(&st.seg[205], 2000)) <= 3 * 33);
    return 0;
}

/* B6 — a stuck correction faults after the cap instead of hanging the show
 * simulate an aborted/ignored correction by pushing the
 * bookkeeping past any real landing; the precaution deadline (production: the
 * fire + D_MAX + the sync timeout, asserted in B2/B4) then faults the axis. */
static int test_s_stuck_correction_faults(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    ASSERT(mc_axis_seed(0, 1000000) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = 40000;
    stream_t st;
    stream_init(&st, &node, T0, win, 10, 1);
    for (int k = 0; k < 10; ++k)
        st.seg[k] = seg_um(1060000 + k * 4000, 100000);
    st.clobber_at_fire = true;
    st.clobber_end = T0 + 60000000;        /* "never lands" */
    st.clobber_safety = T0 + 100000;       /* short cap for the test */

    stream_run(&st, T0 + 400000);

    /* The fire happened with the real deadline, then the bookkeeping was
     * clobbered; window 3's activation (t_f + 120 ms) is past the cap. */
    ASSERT(st.fires == 1);
    ASSERT(st.fire_end == T0 + MC_TRANSITION_D_US);
    ASSERT(st.fault_t >= T0 + 100000 && st.fault_t <= T0 + 140000);
    ASSERT((node.fault & MC_STATUS_FAULT_FOLLOWING) != 0);
    ASSERT(node.corr_end_us[0] == 0);
    ASSERT(node.corr_safety_us[0] == 0);
    ASSERT(node.active[0] == 0);
    return 0;
}

/* B8 — the boundary correction rides the animation: the
 * whitepaper's tracking loop.  A repeating take that does not end where it
 * starts crosses the loop boundary with the axis staying on the animation:
 * position = animation path + a decaying correction that lands at zero on
 * the policy duration, and the axis never leaves the animation's motion.
 * This fails against the old rule, which left the animation for D seconds
 * and rode a chord to the setpoint D ahead: for an accelerating take the
 * chord and the composite differ by millimetres mid-correction, and the old
 * landing is window-rounded (D + 20 ms at a 30 ms cadence) instead of the
 * policy duration.  A constant-speed take cannot show this — there the two
 * are the same cubic — so the take is a baked sine (20/7 periods: every
 * wrap is a position and speed gap).  The expected correction is computed
 * here from the Hermite basis, so the test needs no new API to run against
 * the old code. */
static int test_s_boundary_correction_rides_animation(void) {
    const char *json =
        "{\"version\":1,\"grid\":[10,12],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":19980,\"tier\":\"ordinary\","
        "\"layers\":[{\"op\":\"sine\",\"amplitude_um\":50000,"
        "\"period_ms\":7000,\"wavelength_cols\":10,\"phase_deg\":0,"
        "\"direction\":1,\"axis\":\"col\"}],\"base_um\":500000}";
    pc::AnimFile f;
    std::string err;
    ASSERT(pc::parse_anim_json(json, &f, &err));
    pc::Trajectory traj = pc::bake(f);
    std::vector<mc_segment_t> frames;
    int wms = 0;
    ASSERT(pc::make_wire_frames(f, traj, &frames, &wms, &err));
    const int balls = f.cols * f.rows;
    const int take_w = (int)(frames.size() / (size_t)balls);
    ASSERT(wms == 30 && take_w == 666);

    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = (int64_t)wms * 1000;
    const int tail = 250;                    /* past the wrap: D + margin */
    const int n = take_w + tail;
    stream_t st;
    stream_init(&st, &node, T0, win, n, 1);
    for (int k = 0; k < n; ++k)
        st.seg[k] = frames[(size_t)(k % take_w) * balls];   /* ball 0 */

    /* The axis is seeded at the take's start and plays loop 1 cleanly; the
     * wrap gap is the take end minus the take start, position and speed. */
    const int32_t p_start = mc_code_to_um(frames[0].p0);
    ASSERT(mc_axis_seed(0, p_start) == 0);
    const int64_t tf = T0 + (int64_t)take_w * win;
    const mc_segment_t &lastf = st.seg[take_w - 1];
    const int32_t p_end = mc_segment_eval_um(&lastf, win);
    const int32_t v_end = mc_segment_speed_um_s(&lastf, win);
    const int32_t a_end = mc_segment_accel_um_s2(&lastf, win);
    const int32_t a_start = mc_segment_accel_um_s2(&frames[0], 0);
    const int32_t dp = p_end - p_start;
    const int32_t dv = v_end - mc_speed_decode(frames[0].v0);
    const int32_t da = a_end - a_start;
    ASSERT(abs_i32(dp) > 10000);             /* the wrap is a real gap */

    /* The expected correction, straight from the quintic basis: the
     * profile carries (dp, dv, da) to (0, 0, 0), so position, speed and
     * acceleration all join the animation without a step. */
    int32_t D_us = 0;
    ASSERT(mc_correction_duration_ex(dp, dv, da, &D_us) == 0);
    ASSERT(D_us >= MC_TRANSITION_D_US);
    const double Dd = (double)D_us;
    auto corr_at = [&](int64_t tau) -> double {
        if (tau <= 0 || tau >= D_us) return 0.0;
        const double s = (double)tau / Dd;
        const double h00 = 1 - 10 * s * s * s + 15 * s * s * s * s -
                           6 * s * s * s * s * s;
        const double h10 = s - 6 * s * s * s + 8 * s * s * s * s -
                           3 * s * s * s * s * s;
        const double h20 = 0.5 * s * s - 1.5 * s * s * s +
                           1.5 * s * s * s * s - 0.5 * s * s * s * s * s;
        const double T = Dd / 1000000.0;
        return (double)dp * h00 + (double)dv * T * h10 +
               (double)da * T * T * h20;
    };

    stream_sample(&st, T0 + 10 * win);          /* mid-take: no correction */
    stream_sample(&st, tf + 1000000);           /* 1 s into the correction */
    stream_sample(&st, tf + D_us - 2000);       /* pre-landing */
    stream_sample(&st, tf + D_us + 100000);     /* after */
    stream_run(&st, T0 + (int64_t)n * win);

    ASSERT(st.fires == 1);                /* one per wrap, none inside it */
    ASSERT(st.fault_t < 0);
    ASSERT(node.fault == 0);
    ASSERT(st.fire_end == tf + D_us);
    ASSERT(st.fire_safety ==
           tf + MC_TRANSITION_D_MAX_US + SHOW_SYNC_TIMEOUT_US);

    /* The axis is exactly animation + correction at every sample. */
    for (int s = 0; s < 4; ++s) {
        const int64_t t = st.samples[s].t;
        const int64_t k = (t - T0) / win;            /* covering window */
        const int64_t tau = t - (T0 + k * win);
        const int32_t p_anim = mc_segment_eval_um(&st.seg[k], tau);
        const int64_t c = (t >= tf && t < tf + D_us)
                              ? (int64_t)corr_at(t - tf) : 0;
        ASSERT(abs_i32(st.samples[s].p - (int32_t)(p_anim + c)) <= 33);
    }

    /* The correction is real: 1 s in, the offset is millimetres (the sample
     * sits inside the correction), and after the landing the axis is back
     * on the animation path. */
    const int64_t t1 = tf + 1000000;
    const int64_t k1 = (t1 - T0) / win;
    ASSERT(abs_i32((int32_t)corr_at(1000000)) > 1000);
    ASSERT(abs_i32(st.samples[1].p -
                   mc_segment_eval_um(&st.seg[k1],
                                      t1 - (T0 + k1 * win))) > 1000);
    const int64_t t3 = tf + D_us + 100000;
    ASSERT(abs_i32(st.samples[3].p -
                   mc_segment_eval_um(&st.seg[(t3 - T0) / win],
                                      t3 - (T0 + ((t3 - T0) / win) * win)))
           <= 33);
    return 0;
}

/* A segment so fast for the calibrated spindle that a 2 ms chunk exceeds
 * MC_MAX_STEPS_PER_CHUNK: chunk generation faults and clears the axis. */
static int test_node_chunk_limit(void) {
    show_node_t node;
    ASSERT(axis0_map(&node) == 0);
    ASSERT(mc_set_axis_steps_per_mm_q16(0, MC_STEPS_PER_MM_Q16_MAX) == 0);
    const int64_t T = 1000000;
    mc_sync_t s = mk_sync(T, 1000, 40, 1);
    ASSERT(show_node_sync(&node, &s, T - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t seg = seg_um(1000000, 1300000);  // 1300 mm/s
    ASSERT(show_node_motion_motor(&node, 0, 1, &seg, T) == 0);
    show_chunk_t out;
    ASSERT(show_node_tick(&node, T, &out) == -1);
    ASSERT((node.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    ASSERT(node.active[0] == 0);
    return 0;
}

static int reg_node_underrun = add_test("S node underrun", test_node_underrun_on_activate);
static int reg_node_chunk = add_test("S node chunk limit", test_node_chunk_limit);
static int reg_b1 = add_test("S setpoint across windows and ends", test_s_setpoint_across_windows);
static int reg_b2 = add_test("S node readjusts on any gap", test_node_readjusts_on_any_gap);
static int reg_b3 = add_test("S correction lands on the animation, not the stale frame", test_s_lands_on_setpoint_not_stale_frame);
static int reg_b4 = add_test("S correction rides the windows and resumes on time", test_s_correction_rides_windows);
static int reg_b5 = add_test("S playlist boundary readjusts once", test_s_playlist_boundary_readjusts_once);
static int reg_b6 = add_test("S stuck correction faults after the cap", test_s_stuck_correction_faults);
static int reg_b8 = add_test("S boundary correction rides the animation", test_s_boundary_correction_rides_animation);

/* Null/bounds guards on the node API. */
static int test_node_guards(void) {
    show_node_init(NULL);
    show_node_reset(NULL);

    mc_posmap_t map;
    for (int i = 0; i < 4; ++i) map.position[i] = MC_POS_UNASSIGNED;
    map.seq = 0;
    ASSERT(show_node_set_posmap(NULL, &map) == -1);

    show_node_t n;
    show_node_init(&n);
    ASSERT(show_node_set_posmap(&n, NULL) == -1);

    mc_posmap_t bad;
    bad.position[0] = 1;
    bad.position[1] = 1;
    bad.position[2] = MC_POS_UNASSIGNED;
    bad.position[3] = MC_POS_UNASSIGNED;
    bad.seq = 0;
    ASSERT(show_node_set_posmap(&n, &bad) == -1);

    ASSERT(show_node_master_us(NULL, 0) == 0);
    ASSERT(show_node_master_us(&n, 0) == 0);

    mc_sync_t s = mk_sync(1000, 1000, 1, 0);
    ASSERT(show_node_sync(NULL, &s, 0) == -1);
    ASSERT(show_node_sync(&n, NULL, 0) == -1);
    mc_sync_t z = mk_sync(1000, 0, 1, 0);
    ASSERT(show_node_sync(&n, &z, 0) == -1);
    z = mk_sync(1000, 1000, 0, 0);
    ASSERT(show_node_sync(&n, &z, 0) == -1);

    mc_segment_t seg = seg_um(1000000, 0);
    ASSERT(show_node_motion_motor(NULL, 0, 0, &seg, 0) == -1);
    ASSERT(show_node_motion_motor(&n, 0, 0, NULL, 0) == -1);
    ASSERT(show_node_motion_motor(&n, -1, 0, &seg, 0) == 0);
    ASSERT(show_node_motion_motor(&n, 4, 0, &seg, 0) == 0);
    ASSERT(show_node_motion(NULL, 0, 0, &seg, 0) == -1);

    show_chunk_t out;
    ASSERT(show_node_tick(NULL, 0, &out) == -1);
    ASSERT(show_node_tick(&n, 0, NULL) == -1);
    return 0;
}

/* The activation scan must skip an older tag, and cap its search at
 * SHOW_WINDOW_TAGS even when more frames are pending. */
static int test_node_tag_scan(void) {
    show_node_t n;
    ASSERT(axis0_map(&n) == 0);
    const int64_t T = 1000000;
    mc_sync_t s = mk_sync(T, 1000, 3, 1);  // 3 ms window, tag 1
    ASSERT(show_node_sync(&n, &s, T - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t seg = seg_um(1000000, 0);
    ASSERT(show_node_motion_motor(&n, 0, 2, &seg, T) == 0);  // older tag
    ASSERT(show_node_motion_motor(&n, 0, 1, &seg, T) == 0);  // matching tag
    show_chunk_t out;
    ASSERT(show_node_tick(&n, T, &out) == 1);         // tag 2 skipped, tag 1 used
    ASSERT(show_node_tick(&n, T + 2000, &out) == 1);  // partial 1 ms chunk
    ASSERT(show_node_tick(&n, T + 3000, &out) == 0);  // window already consumed
    return 0;
}

static int test_node_tag_overflow(void) {
    show_node_t n;
    ASSERT(axis0_map(&n) == 0);
    const int64_t T = 1000000;
    mc_sync_t s = mk_sync(T, 1000, 10, 1);
    ASSERT(show_node_sync(&n, &s, T - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t seg = seg_um(1000000, 0);
    for (int i = 0; i < 9; ++i) {
        ASSERT(show_node_motion_motor(&n, 0, 2, &seg, T) == 0);
    }
    show_chunk_t out;
    ASSERT(show_node_tick(&n, T, &out) == -1);
    ASSERT((n.fault & MC_STATUS_FAULT_UNDERRUN) != 0);
    return 0;
}

/* Sync drift correction: the large step is capped and the small step is used
 * as-is, so both sides of the correction ternary are exercised. */
static int test_node_drift(void) {
    show_node_t n;
    show_node_init(&n);
    const int64_t T = 1000000;
    mc_sync_t s1 = mk_sync(T, 1000, 40, 1);
    ASSERT(show_node_sync(&n, &s1, T - SHOW_SYNC_LEAD_US) == 0);

    const int64_t T2 = T + 40000;
    mc_sync_t s2 = mk_sync(T2, 1000, 40, 2);
    ASSERT(show_node_sync(&n, &s2, T2 - 23000) == 0);  // drift -3000

    const int64_t T3 = T2 + 40000;
    mc_sync_t s3 = mk_sync(T3, 1000, 40, 3);
    ASSERT(show_node_sync(&n, &s3, T3 - 23000) == 0);  // drift -1000
    return 0;
}

static int reg_node_guards = add_test("S node guards", test_node_guards);
static int reg_node_tag = add_test("S node tag scan", test_node_tag_scan);
static int reg_node_tag_overflow = add_test("S node tag overflow", test_node_tag_overflow);
static int reg_node_drift = add_test("S node drift", test_node_drift);

/* A tick at or past the active window end returns 0 (nothing left to queue). */
static int test_node_end_le_last_tick(void) {
    show_node_t n;
    ASSERT(axis0_map(&n) == 0);
    const int64_t T = 1000000;
    mc_sync_t s = mk_sync(T, 1000, 3, 1);
    ASSERT(show_node_sync(&n, &s, T - SHOW_SYNC_LEAD_US) == 0);
    mc_segment_t seg = seg_um(1000000, 0);
    ASSERT(show_node_motion_motor(&n, 0, 1, &seg, T) == 0);
    show_chunk_t out;
    ASSERT(show_node_tick(&n, T, &out) == 1);
    n.last_tick_us = n.window_start_us + n.tseg_us;
    ASSERT(show_node_tick(&n, n.last_tick_us, &out) == 0);
    return 0;
}
static int reg_node_end_le = add_test("S node end<=last", test_node_end_le_last_tick);

/* A late or skipped sync must not strand the node.  The bench stalled after
 * the pending ring filled to 256 in on_motion: window_start jumped ahead of
 * last_tick while no axis was active, so tick never advanced last_tick and
 * activation never ran again. */
static int test_node_late_sync_recovers(void) {
    show_node_t n;
    ASSERT(axis0_map(&n) == 0);
    const int64_t T0 = 1000000;
    const int64_t win = 30000;
    const int64_t tseg = 30000;
    mc_segment_t seg = seg_um(0, 0);

    /* 11 windows of frames are ahead in the ring, as show_player sends. */
    for (int w = 0; w < 11; ++w) {
        ASSERT(show_node_motion_motor(&n, 0, (uint8_t)(w & 7), &seg,
                                      T0 - 5000000) == 0);
    }
    mc_sync_t s = mk_sync(T0, 10000, (uint8_t)(tseg / 10000), 0);
    ASSERT(show_node_sync(&n, &s, T0 - SHOW_SYNC_LEAD_US) == 0);

    show_chunk_t out;
    int chunks = 0;
    /* Run window 0 through to its end, then jump straight to window 2's
     * sync: window 1's sync was lost / delayed past its start. */
    for (int64_t t = T0 - SHOW_SYNC_LEAD_US; t <= T0 + 40000; t += 2000) {
        const int rc = show_node_tick(&n, t, &out);
        ASSERT(rc >= 0);
        if (rc > 0) ++chunks;
    }
    ASSERT(n.pending_count[0] == 10);   /* window 0 consumed */
    ASSERT(n.last_tick_us == T0 + win); /* last_tick stopped at the burst end */

    s = mk_sync(T0 + 2 * win, 10000, (uint8_t)(tseg / 10000), 2);
    ASSERT(show_node_sync(&n, &s, T0 + 2 * win - SHOW_SYNC_LEAD_US) == 0);
    const int rc = show_node_tick(&n, T0 + 2 * win, &out);
    ASSERT(rc >= 0);
    ASSERT(n.last_tick_us >= T0 + 2 * win);
    /* The stale window-1 frame and window 2 are both consumed on activation;
     * the node re-anchors and keeps playing. */
    ASSERT(n.pending_count[0] == 8);
    ASSERT(n.fault == 0);

    /* Follow the rest of the queued windows; the node must keep producing. */
    int more = 0;
    for (int w = 3; w < 11; ++w) {
        s = mk_sync(T0 + (int64_t)w * win, 10000,
                    (uint8_t)(tseg / 10000), (uint8_t)w);
        ASSERT(show_node_sync(&n, &s,
                              T0 + (int64_t)w * win - SHOW_SYNC_LEAD_US) == 0);
        for (int64_t t = T0 + (int64_t)w * win - SHOW_SYNC_LEAD_US;
             t < T0 + (int64_t)(w + 1) * win; t += 2000) {
            ASSERT(show_node_tick(&n, t, &out) >= 0);
            if (out.mask != 0) ++more;
        }
    }
    ASSERT(more > 0);
    ASSERT(n.fault == 0);
    return 0;
}
static int reg_node_late_sync =
    add_test("S node late sync recovers", test_node_late_sync_recovers);

/* ------------------------------------------------------------------ */
/*  S5 — HBP3 parser rejects every malformed header/table field.     */
/*  One mutation per rule so the 100 % branch gate is real.           */
/* ------------------------------------------------------------------ */

namespace {

std::string repl(std::string s, const std::string &from, const std::string &to) {
    const size_t p = s.find(from);
    if (p == std::string::npos) return std::string();
    s.replace(p, from.size(), to);
    return s;
}

std::vector<uint8_t> rebuild_hbp(const std::string &header,
                                 const std::vector<uint8_t> &body,
                                 uint32_t wc, uint32_t byte_count,
                                 uint32_t crc) {
    std::vector<uint8_t> out;
    out.push_back('H'); out.push_back('B'); out.push_back('P'); out.push_back((char)0x03);
    put16(out, 3);
    put16(out, (unsigned)header.size());
    out.insert(out.end(), header.begin(), header.end());
    put32(out, 1);
    const size_t body_start = out.size() + 24;
    put32(out, 0);
    put32(out, wc);
    put32(out, byte_count);
    put32(out, crc);
    put32(out, (unsigned)body_start);
    put32(out, 0);
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

struct HbpFixture {
    std::string header;
    std::vector<uint8_t> body;
    int windows = 0;
    int balls = 0;
    std::vector<uint8_t> file;
};

HbpFixture make_fixture(int cols, int rows, int dt, int n, int windows) {
    HbpFixture f;
    f.windows = windows;
    f.balls = cols * rows;
    std::vector<mc_segment_t> frames;
    for (int w = 0; w < windows; ++w)
        for (int b = 0; b < cols * rows; ++b)
            frames.push_back(seg_um(500000 + b * 1000 + w * 50, 0));
    f.file = build_hbp(cols, rows, dt, n, windows, frames);
    const unsigned hlen = (unsigned)(f.file[6] | (f.file[7] << 8));
    f.header.assign((const char *)f.file.data() + 8, hlen);
    const size_t body_start = 8 + hlen + 4 + 24;
    f.body.assign(f.file.begin() + (long)body_start, f.file.end());
    return f;
}

int try_parse(const std::vector<uint8_t> &file) {
    show_hbp_t hbp;
    char err[64];
    return show_hbp_open(file.data(), file.size(), &hbp, err, sizeof(err));
}

std::vector<uint8_t> with_header(const HbpFixture &f,
                                 const std::string &header) {
    return rebuild_hbp(header, f.body, (uint32_t)f.windows,
                       (uint32_t)f.body.size(),
                       show_crc32(f.body.data(), f.body.size()));
}

void set32(std::vector<uint8_t> &v, size_t p, uint32_t x) {
    for (int i = 0; i < 4; ++i) v[p + (size_t)i] = (uint8_t)(x >> (8 * i));
}

}  // namespace

static int test_s5_header_rejects(void) {
    const HbpFixture f = make_fixture(2, 2, 10, 3, 2);
    char err[64];
    show_hbp_t hbp;
    ASSERT(show_hbp_open(f.file.data(), f.file.size(), &hbp, err,
                          sizeof(err)) == 0);
    ASSERT(try_parse(with_header(f, f.header)) == 0);

    /* Tolerated spacing around the colon (both skip loops once). */
    ASSERT(try_parse(with_header(
               f, repl(f.header, "\"version\":3", "\"version\" : 3"))) == 0);
    /* Spaces inside the grid array are skipped too. */
    ASSERT(try_parse(with_header(
               f, repl(f.header, "\"grid\":[2,2]", "\"grid\":[2 ,2]"))) == 0);
    ASSERT(try_parse(with_header(
               f, repl(f.header, "\"grid\":[2,2]", "\"grid\":[2, 2]"))) == 0);

    struct Mut { const char *from; const char *to; };
    const Mut muts[] = {
        {"\"version\":3", "\"version\":2"},
        {"\"version\":3", "\"version\":4"},
        {"\"version\":3,", ""},
        {"\"dt_ms\":10", "\"dt_ms\":0"},
        {"\"dt_ms\":10", "\"dt_ms\":xy"},
        {"\"n\":3", "\"n\":0"},
        {"\"n\":3", "\"n\":256"},
        {"\"n\":3", "\"n\":x"},
        {"\"window_ms\":30", "\"window_ms\":x"},
        {"\"window_count\":2", "\"window_count\":x"},
        {"\"block_windows\":64", "\"block_windows\":x"},
        {"\"window_ms\":30", "\"window_ms\":0"},
        {"\"window_count\":2", "\"window_count\":0"},
        {"\"frame_count\":8", "\"frame_count\":x"},
        {"\"duration_ms\":60,", ""},
        {"\"block_windows\":64", "\"block_windows\":0"},
        {"\"window_count\":2", "\"window_count\":2147483648"},
        {"\"frame_count\":8", "\"frame_count\":2147483648"},
        {"\"codec\":\"none\"", "\"codec\":\"lz4!\""},
        {"\"codec\":\"none\",", ""},
        {"\"codec\":\"none\"", "\"codec\":none"},
        {"\"codec\":\"none\"", "\"codec\":\"aaaaaaaaaaaaaaaaaaaa\""},
        {"\"grid\":[2,2],", ""},
        {"\"grid\":[2,2]", "\"grid\":x2,2]"},
        {"\"grid\":[2,2]", "\"grid\":[x,2]"},
        {"\"grid\":[2,2]", "\"grid\":[2;2]"},
        {"\"grid\":[2,2]", "\"grid\":[2,x]"},
        {"\"grid\":[2,2]", "\"grid\":[0,2]"},
        {"\"grid\":[2,2]", "\"grid\":[2,0]"},
        {"\"grid\":[2,2]", "\"grid\":[11,12]"},
        {"\"version\":3", "\"version\"=2"},
        {"\"n\":3", "\"n\":4"},
        {"\"frame_count\":8", "\"frame_count\":9"},
        {"\"dt_ms\":10", "\"dt_ms\":66"},
    };
    for (const Mut &m : muts) {
        const std::string header = repl(f.header, m.from, m.to);
        ASSERT(!header.empty());
        ASSERT(try_parse(with_header(f, header)) == -1);
    }

    /* codec opening quote with no closing quote anywhere after it */
    const std::string open_codec =
        "{\"version\":3,\"grid\":[2,2],\"dt_ms\":10,\"n\":3,"
        "\"window_ms\":30,\"window_count\":2,\"frame_count\":8,"
        "\"duration_ms\":30,\"block_windows\":64,\"codec\":\"none";
    ASSERT(try_parse(with_header(f, open_codec)) == -1);

    /* window too short for the CAN budget (1 ms < ceil(5·130/600) = 2 ms) */
    std::vector<mc_segment_t> short_frames;
    for (int b = 0; b < 4; ++b)
        short_frames.push_back(seg_um(500000 + b * 1000, 0));
    ASSERT(try_parse(build_hbp(2, 2, 1, 1, 1, short_frames)) == -1);

    /* capped / zero error buffer */
    std::vector<uint8_t> not_hbp = {'X', 'B', 'P', 0x03, 3, 0, 0, 0};
    show_hbp_t out;
    ASSERT(show_hbp_open(not_hbp.data(), not_hbp.size(), &out, err, 0) == -1);
    ASSERT(show_hbp_open(not_hbp.data(), not_hbp.size(), &out, err, 4) == -1);
    ASSERT(show_hbp_open(not_hbp.data(), not_hbp.size(), &out, 0, sizeof(err)) == -1);
    return 0;
}

static int test_s5_table_rejects(void) {
    const HbpFixture f = make_fixture(2, 2, 10, 3, 2);
    const unsigned hlen = (unsigned)(f.file[6] | (f.file[7] << 8));
    const size_t count_pos = 8 + hlen;
    const size_t table_pos = count_pos + 4;
    const size_t body_start = table_pos + 24;
    const uint32_t body_size = (uint32_t)f.body.size();
    const uint32_t crc = show_crc32(f.body.data(), f.body.size());

    auto mutated = [&](uint32_t wc, uint32_t byte_count, uint32_t block_crc) {
        return rebuild_hbp(f.header, f.body, wc, byte_count, block_crc);
    };

    /* hlen == 0 / hlen > 2048 / header runs past the file */
    {
        std::vector<uint8_t> v = f.file; v[6] = 0; v[7] = 0;
        ASSERT(try_parse(v) == -1);
        v = f.file; v[6] = 0x01; v[7] = 0x08;
        ASSERT(try_parse(v) == -1);
        v = f.file; v[6] = 0xD0; v[7] = 0x07;  /* 2000 */
        ASSERT(try_parse(v) == -1);
    }

    /* block_count == 0 and a table that runs past the file */
    {
        std::vector<uint8_t> v = f.file;
        set32(v, count_pos, 0);
        ASSERT(try_parse(v) == -1);
        v = f.file;
        set32(v, count_pos, 5);
        ASSERT(try_parse(v) == -1);
    }

    /* block size rules */
    ASSERT(try_parse(mutated(0, body_size, crc)) == -1);
    ASSERT(try_parse(mutated(0x8000000u, body_size, crc)) == -1);
    ASSERT(try_parse(mutated(2, body_size - 8,
                             show_crc32(f.body.data(), f.body.size() - 8))) == -1);
    ASSERT(try_parse(mutated(1, body_size, crc)) == -1);

    /* order, offset equality, and an offset that passes the table but not
     * the body (truncated file) */
    {
        std::vector<uint8_t> v = f.file;
        set32(v, table_pos + 0, 1);           /* w0 != 0 */
        ASSERT(try_parse(v) == -1);
        v = f.file;
        set32(v, table_pos + 16, (uint32_t)(body_start + 8));
        ASSERT(try_parse(v) == -1);
        v = f.file;
        v.resize(body_start + 10);            /* offset ok, raw past size */
        ASSERT(try_parse(v) == -1);
    }

    /* window count not covered by the block (wc=1 of 2) */
    {
        std::vector<uint8_t> v = rebuild_hbp(f.header, f.body, 1,
                                             (uint32_t)f.balls * 8u,
                                             show_crc32(f.body.data(),
                                                        (size_t)f.balls * 8u));
        ASSERT(try_parse(v) == -1);
    }
    return 0;
}

static int test_s5_accessors(void) {
    ASSERT(show_hbp_window_ms(0) == 0);
    ASSERT(show_hbp_frame_count(0) == 0);
    {
        const HbpFixture g = make_fixture(2, 2, 10, 3, 2);
        show_hbp_t v;
        char e[8];
        ASSERT(show_hbp_open(g.file.data(), g.file.size(), &v, e,
                              sizeof(e)) == 0);
        ASSERT(show_hbp_window_ms(&v) == v.window_ms);
        ASSERT(show_hbp_frame_count(&v) == v.frame_count);
    }

    const HbpFixture f = make_fixture(2, 2, 10, 3, 2);
    show_hbp_t hbp;
    char err[64];
    ASSERT(show_hbp_open(f.file.data(), f.file.size(), &hbp, err,
                          sizeof(err)) == 0);

    mc_segment_t seg;
    ASSERT(show_hbp_segment(0, 0, 0, &seg) == -1);
    ASSERT(show_hbp_segment(&hbp, 0, 0, 0) == -1);
    ASSERT(show_hbp_segment(&hbp, -1, 0, &seg) == -1);
    ASSERT(show_hbp_segment(&hbp, 0, -1, &seg) == -1);
    ASSERT(show_hbp_segment(&hbp, hbp.window_count, 0, &seg) == -1);
    ASSERT(show_hbp_segment(&hbp, 0, hbp.balls, &seg) == -1);

    /* idx+1 past the body */
    show_hbp_t tight = hbp;
    tight.frame_bytes = 8;
    ASSERT(show_hbp_segment(&tight, 1, hbp.balls - 1, &seg) == -1);

    int32_t lo = 0, hi = 0;
    ASSERT(show_hbp_position_range(0, &lo, &hi) == -1);
    ASSERT(show_hbp_position_range(&hbp, 0, &hi) == -1);
    ASSERT(show_hbp_position_range(&hbp, &lo, 0) == -1);
    show_hbp_t empty = hbp;
    empty.balls = 0;
    ASSERT(show_hbp_position_range(&empty, &lo, &hi) == -1);
    empty = hbp;
    empty.window_count = 0;
    ASSERT(show_hbp_position_range(&empty, &lo, &hi) == -1);
    ASSERT(show_hbp_position_range(&tight, &lo, &hi) == -1);

    ASSERT(show_hbp_fits_span(0, 0, 1000) == -1);
    ASSERT(show_hbp_fits_span(&hbp, -1, 1000) == -1);
    ASSERT(show_hbp_fits_span(&hbp, 0, 0) == -1);
    ASSERT(show_hbp_fits_span(&empty, 0, 1000) == -1);
    ASSERT(show_hbp_fits_span(&hbp, 0, 2000000) == 1);
    ASSERT(show_hbp_fits_span(&hbp, 1900000, 1000) == 0);

    ASSERT(show_hbp_loopable(0, 0, 0) == 0);
    ASSERT(show_hbp_loopable(&empty, 0, 0) == 0);
    empty = hbp;
    empty.window_count = 0;
    ASSERT(show_hbp_loopable(&empty, 0, 0) == 0);
    empty = hbp;
    empty.balls = 0;
    ASSERT(show_hbp_loopable(&empty, 0, 0) == 0);
    ASSERT(show_hbp_loopable(&tight, -1, -1) == 0);   /* last segment fail */
    show_hbp_t narrow = hbp;
    narrow.frame_bytes = 0;
    ASSERT(show_hbp_loopable(&narrow, 0, 0) == 0);    /* first segment fail */
    ASSERT(show_hbp_loopable(&hbp, 0, 0) == 0);       /* dp out of tolerance */

    /* dp == 0 but the end velocity differs: speed tolerance is the decider. */
    std::vector<mc_segment_t> loop_frames;
    loop_frames.push_back(seg_um(1000000, 0));
    loop_frames.push_back(seg_um(999100, 30000));
    show_hbp_t loop_hbp;
    std::vector<uint8_t> loop_file = build_hbp(1, 1, 10, 3, 2, loop_frames);
    ASSERT(show_hbp_open(loop_file.data(), loop_file.size(), &loop_hbp, err,
                          sizeof(err)) == 0);
    ASSERT(show_hbp_loopable(&loop_hbp, 1000, 0) == 0);       /* dv out */
    ASSERT(show_hbp_loopable(&loop_hbp, 1000, 100000) == 1);  /* within */

    /* dp negative beyond tolerance */
    std::vector<mc_segment_t> down_frames;
    down_frames.push_back(seg_um(1000000, 0));
    down_frames.push_back(seg_um(999000, 0));
    show_hbp_t down_hbp;
    std::vector<uint8_t> down_file = build_hbp(1, 1, 10, 3, 2, down_frames);
    ASSERT(show_hbp_open(down_file.data(), down_file.size(), &down_hbp, err,
                          sizeof(err)) == 0);
    ASSERT(show_hbp_loopable(&down_hbp, 0, 0) == 0);

    /* dv negative beyond tolerance */
    std::vector<mc_segment_t> back_frames;
    back_frames.push_back(seg_um(1000000, 0));
    back_frames.push_back(seg_um(1000900, -30000));
    show_hbp_t back_hbp;
    std::vector<uint8_t> back_file = build_hbp(1, 1, 10, 3, 2, back_frames);
    ASSERT(show_hbp_open(back_file.data(), back_file.size(), &back_hbp, err,
                          sizeof(err)) == 0);
    ASSERT(show_hbp_loopable(&back_hbp, 1000, 0) == 0);

    show_frame_t plan[SHOW_MAX_WINDOW_FRAMES];
    ASSERT(show_plan_window(0, 0, 0, 0, plan, SHOW_MAX_WINDOW_FRAMES) == -1);
    ASSERT(show_plan_window(&hbp, 0, 0, 0, 0, SHOW_MAX_WINDOW_FRAMES) == -1);
    ASSERT(show_plan_window(&hbp, -1, 0, 0, plan, SHOW_MAX_WINDOW_FRAMES) == -1);
    ASSERT(show_plan_window(&hbp, hbp.window_count, 0, 0, plan,
                            SHOW_MAX_WINDOW_FRAMES) == -1);
    ASSERT(show_plan_window(&hbp, 0, 0, 0, plan, 1) == -1);
    ASSERT(show_plan_window(&tight, 0, 0, 0, plan, SHOW_MAX_WINDOW_FRAMES) == -1);
    return 0;
}

static int reg_s5_header = add_test("S5 header rejects", test_s5_header_rejects);
static int reg_s5_table = add_test("S5 table rejects", test_s5_table_rejects);
static int reg_s5_access = add_test("S5 accessors", test_s5_accessors);

/* B7 — a large initial gap on a moving (sine) take must stay inside the
 * panel's 5 s streamed horizon and converge.  The old fire_adjustment
 * fixed-point loop oscillated and looked past the buffered ring (stale
 * end-hold), leaving axis0 past the take max (endstop) and axis1 far
 * behind; the real sine_1p45m counters after homing were reproduced by
 * that model.  This runs the real pattern bake and streaming cadence. */
static int test_s_moving_take_horizon_converges(void) {
    const char *json =
        "{\"version\":1,\"grid\":[10,12],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":36000,\"tier\":\"ordinary\","
        "\"layers\":[{\"op\":\"sine\",\"amplitude_um\":725000,"
        "\"period_ms\":18000,\"wavelength_cols\":10,\"phase_deg\":0,"
        "\"direction\":1,\"axis\":\"col\"}],\"base_um\":735000}";
    pc::AnimFile f;
    std::string err;
    ASSERT(pc::parse_anim_json(json, &f, &err));
    pc::Trajectory traj = pc::bake(f);
    std::vector<mc_segment_t> frames;
    int wms = 0;
    ASSERT(pc::make_wire_frames(f, traj, &frames, &wms, &err));
    const int balls = f.cols * f.rows;
    const int windows = (int)(frames.size() / (size_t)balls);
    ASSERT(windows == 1200 && wms == 30);
    const int fields[4] = {0, 22, 44, 66};

    show_node_t node;
    show_node_init(&node);
    for (int a = 0; a < 4; ++a)
        ASSERT(mc_set_axis_steps_per_mm_q16((uint8_t)a,
                                            MC_STEPS_PER_MM_Q16) == 0);
    mc_posmap_t map = {};
    for (int a = 0; a < 4; ++a) map.position[a] = (uint8_t)fields[a];
    map.seq = 1;
    ASSERT(show_node_set_posmap(&node, &map) == 0);
    for (int a = 0; a < 4; ++a) {
        ASSERT(mc_set_axis_floor_um(a, 0) == 0);
        ASSERT(mc_set_axis_span_um(a, 20000 * 100) == 0);
    }
    long long step[4];
    for (int a = 0; a < 4; ++a) step[a] = mc_um_to_steps_axis((uint8_t)a, 60000);

    const int64_t LOOK = 5000000, LEAD = SHOW_SYNC_LEAD_US, WU = 30000;
    const int64_t t_end = 36000000 + 30000;
    int nextf = 0, nextw = 0, seeded = 0;
    int64_t local = -(LOOK + 100000);
    while (local < t_end) {
        while (nextf < windows && local >= (int64_t)nextf * WU - LOOK) {
            for (int a = 0; a < 4; ++a) {
                const mc_segment_t &seg =
                    frames[(size_t)nextf * balls + fields[a]];
                ASSERT(show_node_motion_motor(&node, (uint8_t)a,
                                              (uint8_t)(nextf & 7), &seg,
                                              local) == 0);
            }
            ++nextf;
        }
        while (nextw < windows && local >= (int64_t)nextw * WU - LEAD) {
            if (!seeded) {
                for (int a = 0; a < 4; ++a)
                    ASSERT(mc_axis_seed((uint8_t)a, 60000) == 0);
                seeded = 1;
            }
            mc_sync_t sync = {};
            sync.t_us_low = (uint32_t)((int64_t)nextw * WU);
            sync.dt_us = 10000;
            sync.n = 3;
            sync.seq = (uint8_t)nextw;
            ASSERT(show_node_sync(&node, &sync, local) == 0);
            ++nextw;
        }
        for (int k = 0; k < 4; ++k) {
            show_chunk_t ch;
            const int r = show_node_tick(&node, local, &ch);
            ASSERT(r >= 0);
            if (r > 0) {
                for (int a = 0; a < 4; ++a) step[a] += ch.steps[a];
            }
            local += 500;
        }
    }
    ASSERT(node.fault == 0);
    for (int a = 0; a < 4; ++a) {
        ASSERT(mc_axis_fault_flags((uint8_t)a) == 0);
        const mc_segment_t &last =
            frames[(size_t)(windows - 1) * balls + fields[a]];
        const int32_t end_um = mc_segment_eval_um(&last, (int64_t)wms * 1000);
        const int32_t want = mc_um_to_steps_axis((uint8_t)a, end_um);
        const long long diff = step[a] - want;
        ASSERT(diff > -500 && diff < 500);
    }
    return 0;
}

static int reg_b7 = add_test(
    "S moving take converges inside the streamed horizon",
    test_s_moving_take_horizon_converges);
