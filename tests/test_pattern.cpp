/* test_pattern.cpp — §10 items A1–A10 of motion_streaming_tdd.md.
 *
 * Pattern parse, deterministic bake, limits, report and .hbp export.
 * Headless: no browser, no WebGL, no hardware.  The checks call the
 * shared pattern_core library; the test does not reimplement the bake.
 */

#include "assert.h"
#include "motion_core.h"
#include "pattern_core/pattern_core.h"
#include "show_core/show_core.h"
#include "test_list.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <fstream>
#include <string>
#include <vector>

static int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }

static bool contains(const std::string &s, const char *needle) {
    return s.find(needle) != std::string::npos;
}

static std::string read_text(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

static std::vector<unsigned char> read_bytes(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    return std::vector<unsigned char>((std::istreambuf_iterator<char>(f)),
                                      std::istreambuf_iterator<char>());
}

static pc::AnimFile base_file(pc::Tier tier = pc::TIER_ORDINARY) {
    pc::AnimFile f;
    f.version = 1;
    f.cols = 10;
    f.rows = 10;
    f.dt_ms = 10;
    f.n = 3;
    f.duration_ms = 4000;
    f.tier = tier;
    f.base_um = 1000000;
    return f;
}

static pc::Layer slow_layer(pc::Op op) {
    pc::Layer l;
    l.op = op;
    l.amplitude_um = 50000;
    l.period_ms = 4000;
    l.wavelength_cols = 10;
    l.axis = 0;
    l.direction = 1;
    l.phase_deg = 0;
    l.seed = 12345;
    l.group.center_col = 5;
    l.group.center_row = 5;
    return l;
}

static pc::Trajectory constant_trajectory(const pc::AnimFile &f, int frames,
                                          int32_t pos_um) {
    pc::Trajectory t;
    t.cols = f.cols;
    t.rows = f.rows;
    t.dt_ms = f.dt_ms;
    t.n = f.n;
    t.duration_ms = (frames - 1) * f.dt_ms;
    t.tier = f.tier;
    t.frame_count = frames;
    t.samples.assign((size_t)frames * f.cols * f.rows, pos_um);
    return t;
}

static bool has_limit(const pc::CheckResult &r, const char *name) {
    for (const auto &v : r.violations)
        if (v.limit == name)
            return true;
    return false;
}

/* ------------------------------------------------------------------ */
/*  A1 — version-1 schema                                             */
/* ------------------------------------------------------------------ */

static int test_a1_schema(void) {
    pc::AnimFile f;
    std::string err;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, &err));
    ASSERT(f.version == 1);
    ASSERT(f.cols == 10 && f.rows == 12);
    ASSERT(f.dt_ms == 10 && f.n == 3 && f.duration_ms == 1000);
    ASSERT(f.tier == pc::TIER_ORDINARY);
    ASSERT(f.layers.size() == 1);
    ASSERT(f.layers[0].op == pc::OP_SINE);
    ASSERT(f.layers[0].amplitude_um == 50000);
    ASSERT(f.layers[0].period_ms == 5000);
    ASSERT(f.layers[0].wavelength_cols == 10);
    ASSERT(f.layers[0].axis == 0);

    const char *ok10 =
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\",\"layers\":[]}";
    const char *ok12 =
        "{\"version\":1,\"grid\":[10,12],\"dt_ms\":15,\"n\":4,"
        "\"duration_ms\":1000,\"tier\":\"optional\",\"layers\":[]}";
    ASSERT(pc::parse_anim_json(ok10, &f, &err));
    ASSERT(f.cols == 10 && f.rows == 10);
    ASSERT(pc::parse_anim_json(ok12, &f, &err));
    ASSERT(f.cols == 10 && f.rows == 12 && f.tier == pc::TIER_OPTIONAL);

    const char *bad[] = {
        "{\"grid\":[10,10],\"dt_ms\":10,\"n\":3,\"duration_ms\":1000,"
        "\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"dt_ms\":10,\"n\":3,\"duration_ms\":1000,"
        "\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"n\":3,\"duration_ms\":1000,"
        "\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"duration_ms\":1000,"
        "\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"n\":3,"
        "\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\"}",
        "{\"version\":1,\"grid\":[8,8],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10.5,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\",\"layers\":[]}",
        "{\"version\":1,\"grid\":[10,10],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\",\"layers\":"
        "[{\"op\":\"sine\",\"amplitude_um\":5.5,\"period_ms\":5000,"
        "\"wavelength_cols\":10,\"axis\":\"col\"}]}",
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
        ASSERT(!pc::parse_anim_json(bad[i], &f, &err));

    ASSERT(!pc::parse_anim_file("tests/fixtures/write_sine.py", &f, &err));
    ASSERT(contains(err, "Python"));
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A2 — deterministic bake                                            */
/* ------------------------------------------------------------------ */

static int test_a2_deterministic(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    pc::Trajectory a = pc::bake(f);
    pc::Trajectory b = pc::bake(f);
    ASSERT(a.samples.size() == b.samples.size());
    ASSERT(a.samples == b.samples);
    for (int fr = 0; fr < a.frame_count; ++fr)
        for (int ball = 0; ball < f.cols * f.rows; ++ball)
            ASSERT(pc::evaluate(f, ball, (int64_t)fr * f.dt_ms) ==
                   a.at(fr, ball));

    pc::AnimFile changed = f;
    changed.layers[0].amplitude_um ^= 1;
    pc::Trajectory c = pc::bake(changed);
    ASSERT(c.samples.size() == a.samples.size());
    bool different = false;
    for (size_t i = 0; i < a.samples.size(); ++i)
        if (a.samples[i] != c.samples[i])
            different = true;
    ASSERT(different);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A3 — every procedural layer bakes and passes a slow take           */
/* ------------------------------------------------------------------ */

static int test_a3_layers(void) {
    const pc::Op ops[] = {
        pc::OP_KEYFRAMES, pc::OP_SINE, pc::OP_TRAVELLING_WAVE,
        pc::OP_INTERFERENCE, pc::OP_SPIRAL, pc::OP_RIPPLE,
        pc::OP_CASCADE, pc::OP_RANDOM_WALK,
    };
    for (pc::Op op : ops) {
        pc::AnimFile f = base_file();
        pc::Layer l = slow_layer(op);
        if (op == pc::OP_KEYFRAMES) {
            l.keys.push_back({0, 0});
            l.keys.push_back({4000, 50000});
        } else if (op == pc::OP_INTERFERENCE) {
            l.amplitude_um = 25000;
            l.amplitude2_um = 25000;
            l.period2_ms = 5000;
            l.wavelength2_cols = 6;
            l.phase2_deg = 90;
        } else if (op == pc::OP_RANDOM_WALK) {
            l.period_ms = 1000;
        } else if (op == pc::OP_CASCADE) {
            l.phase_deg = 100;
        }
        f.layers.push_back(l);
        pc::Trajectory t = pc::bake(f);
        pc::CheckResult r = pc::check(f, t);
        ASSERT(r.ok());
        for (int32_t s : t.samples)
            ASSERT(s >= 0 && s <= 2000000);
        std::vector<mc_segment_t> frames;
        int window_ms = 0;
        std::string err;
        if (!pc::make_wire_frames(f, t, &frames, &window_ms, &err)) {
            fprintf(stderr, "layer op %d: %s\n", (int)op, err.c_str());
            ASSERT(false);
        }
        ASSERT(window_ms == f.n * f.dt_ms);
        ASSERT(!frames.empty());
    }

    /* The seeded walk repeats exactly and changes with the seed. */
    pc::AnimFile w = base_file();
    pc::Layer walk = slow_layer(pc::OP_RANDOM_WALK);
    walk.period_ms = 1000;
    walk.seed = 4242;
    w.layers.push_back(walk);
    pc::Trajectory w1 = pc::bake(w);
    pc::Trajectory w2 = pc::bake(w);
    ASSERT(w1.samples == w2.samples);
    w.layers[0].seed = 4243;
    pc::Trajectory w3 = pc::bake(w);
    bool different = false;
    for (size_t i = 0; i < w1.samples.size(); ++i)
        if (w1.samples[i] != w3.samples[i])
            different = true;
    ASSERT(different);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A4 — groups affect only their balls                                */
/* ------------------------------------------------------------------ */

static bool group_member(pc::GroupKind kind, int ball, int cols, int rows) {
    int col = ball % cols;
    int row = ball / cols;
    (void)rows;
    switch (kind) {
    case pc::GROUP_ROW: return row == 2;
    case pc::GROUP_COLUMN: return col == 3;
    case pc::GROUP_CHECKERBOARD: return ((col + row) & 1) == 0;
    case pc::GROUP_MASK: return ball == 0 || ball == 7 || ball == 42;
    case pc::GROUP_RING: {
        int dc = col - 5, dr = row - 5;
        if (dc < 0) dc = -dc;
        if (dr < 0) dr = -dr;
        return (dc > dr ? dc : dr) == 2;
    }
    case pc::GROUP_ALL: return true;
    }
    return false;
}

static int test_a4_groups(void) {
    const pc::GroupKind kinds[] = {
        pc::GROUP_ROW, pc::GROUP_COLUMN, pc::GROUP_RING,
        pc::GROUP_CHECKERBOARD, pc::GROUP_MASK,
    };
    for (pc::GroupKind kind : kinds) {
        pc::AnimFile f = base_file();
        pc::Layer l = slow_layer(pc::OP_SINE);
        l.amplitude_um = 100000;
        l.period_ms = 4000;
        l.wavelength_cols = 1000000;
        l.group.kind = kind;
        l.group.index = kind == pc::GROUP_ROW ? 2 : 3;
        l.group.parity = 0;
        l.group.radius = 2;
        l.group.center_col = 5;
        l.group.center_row = 5;
        l.group.balls = {0, 7, 42};
        f.layers.push_back(l);

        pc::Trajectory t = pc::bake(f);
        const int frame = 100;   /* t = 1000 ms, temporal phase = π/2 */
        for (int b = 0; b < f.cols * f.rows; ++b) {
            int32_t p = t.at(frame, b);
            if (group_member(kind, b, f.cols, f.rows))
                ASSERT(p > 1050000);
            else
                ASSERT(p == 1000000);
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A5 — limit checker and report                                      */
/* ------------------------------------------------------------------ */

static int test_a5_limits_and_report(void) {
    pc::AnimFile f = base_file();

    /* Position outside the travel: a violation, not a clamp. */
    pc::Trajectory t = constant_trajectory(f, 10, 1000000);
    t.samples[3 * 100 + 5] = -100;
    pc::CheckResult r = pc::check(f, t);
    ASSERT(has_limit(r, "position"));
    ASSERT(t.at(3, 5) == -100);

    /* Ordinary take above 0.3 m/s. */
    t = constant_trajectory(f, 10, 1000000);
    for (int fr = 0; fr < 10; ++fr)
        for (int b = 0; b < 100; ++b)
            t.samples[fr * 100 + b] = 1000000 + fr * 3500;
    r = pc::check(f, t);
    ASSERT(has_limit(r, "peak_speed"));

    /* Nominal tier inside 0.44–0.59 m/s and 1.0–1.5 m/s² is clean. */
    pc::AnimFile nf = base_file(pc::TIER_NOMINAL);
    pc::Trajectory nt = constant_trajectory(nf, 12, 1000000);
    const int64_t v0 = 440000, acc = 1200000;
    for (int fr = 0; fr < 12; ++fr) {
        int64_t us = (int64_t)fr * 10000;
        int64_t p = 1000000 + v0 * us / 1000000 +
                    (600000LL * us / 1000000) * us / 1000000;
        for (int b = 0; b < 100; ++b)
            nt.samples[fr * 100 + b] = (int32_t)p;
    }
    r = pc::check(nf, nt);
    ASSERT(r.ok());

    /* Optional tier inside 0.8–1.3 m/s and 2–4 m/s² is clean. */
    pc::AnimFile of = base_file(pc::TIER_OPTIONAL);
    pc::Trajectory ot = constant_trajectory(of, 20, 1000000);
    const int64_t ov0 = 800000, oa = 2500000;
    for (int fr = 0; fr < 20; ++fr) {
        int64_t us = (int64_t)fr * 10000;
        int64_t p = 1000000 + ov0 * us / 1000000 +
                    (oa / 2 * us / 1000000) * us / 1000000;
        for (int b = 0; b < 100; ++b)
            ot.samples[fr * 100 + b] = (int32_t)p;
    }
    r = pc::check(of, ot);
    ASSERT(r.ok());

    /* Downward acceleration at or above g (FR-MOT-012). */
    pc::Trajectory dt = constant_trajectory(f, 8, 1200000);
    for (int fr = 0; fr < 8; ++fr) {
        int64_t p = 1200000;
        int64_t v = -(int64_t)fr * 100000;
        if (fr >= 2) {
            int64_t prev2 = dt.samples[(fr - 2) * 100];
            p = prev2 + v * 20 / 1000;
        }
        for (int b = 0; b < 100; ++b)
            dt.samples[fr * 100 + b] = (int32_t)p;
    }
    r = pc::check(f, dt);
    ASSERT(has_limit(r, "downward_accel"));

    /* Two positions at the same time (FR-PAT-008). */
    t = constant_trajectory(f, 4, 1000000);
    t.times_ms = {0, 0, 20, 30};
    t.samples[100 + 0] = 1001000;
    r = pc::check(f, t);
    ASSERT(has_limit(r, "duplicate_time"));

    /* A 1 s blend between two continuous takes is clean. */
    t = constant_trajectory(f, 101, 1000000);
    for (int fr = 0; fr < 101; ++fr)
        for (int b = 0; b < 100; ++b)
            t.samples[fr * 100 + b] = 1000000 + fr * 2000;
    r = pc::check(f, t);
    ASSERT(r.ok());

    /* Δt/N above the 60 % bus budget. */
    pc::AnimFile bf = base_file();
    bf.n = 2;
    bf.dt_ms = 10;
    pc::Trajectory bt = constant_trajectory(bf, 10, 1000000);
    r = pc::check(bf, bt);
    ASSERT(has_limit(r, "bus_load"));

    /* A 2 ms chunk above 128 steps (S4). */
    pc::AnimFile cf = base_file(pc::TIER_OPTIONAL);
    pc::Trajectory ct = constant_trajectory(cf, 8, 900000);
    for (int fr = 0; fr < 8; ++fr)
        for (int b = 0; b < 100; ++b)
            ct.samples[fr * 100 + b] = 900000 + fr * 30000;
    r = pc::check(cf, ct);
    ASSERT(has_limit(r, "chunk_steps"));

    /* The report JSON names ball, time, limit, measured and allowed. */
    pc::CheckResult one;
    one.violations.push_back({5, 30, "position", -100, 0});
    std::string json = pc::report_json(one);
    ASSERT(contains(json, "\"violations\":["));
    ASSERT(contains(json, "\"ball\":5"));
    ASSERT(contains(json, "\"time_ms\":30"));
    ASSERT(contains(json, "\"limit\":\"position\""));
    ASSERT(contains(json, "\"measured\":-100"));
    ASSERT(contains(json, "\"allowed\":0"));

    const std::string path = "/tmp/suspended_spheres.report.json";
    ASSERT(pc::write_report_file(path, one));
    ASSERT(read_text(path) == json + "\n");
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A6 — .hbp only from a clean report                                  */
/* ------------------------------------------------------------------ */

static int test_a6_hbp(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    pc::Trajectory t = pc::bake(f);
    pc::CheckResult clean = pc::check(f, t);
    ASSERT(clean.ok());

    const std::string path = "/tmp/suspended_spheres_pattern.hbp";
    std::remove(path.c_str());
    std::string err;
    ASSERT(pc::write_hbp(path, f, t, &err));

    std::vector<unsigned char> raw = read_bytes(path);
    ASSERT(raw.size() > 16);
    ASSERT(raw[0] == 'H' && raw[1] == 'B' && raw[2] == 'P' && raw[3] == 0x03);
    ASSERT((raw[4] | (raw[5] << 8)) == 3);   /* version field */
    std::string raw_text((const char *)raw.data(), raw.size());
    ASSERT(contains(raw_text, "\"wire\":\"p0u16_v0s16_a0s16_js16\""));
    ASSERT(contains(raw_text, "\"codec\":\"none\""));
    ASSERT(contains(raw_text, "\"layout\":\"window-major\""));

    pc::Playback pb;
    ASSERT(pc::read_hbp(path, &pb, &err));
    ASSERT(pb.file.cols == f.cols && pb.file.rows == f.rows);
    ASSERT(pb.file.dt_ms == f.dt_ms && pb.file.n == f.n);
    ASSERT(pb.window_ms == f.n * f.dt_ms);
    ASSERT(pb.window_count > 0);
    ASSERT(pb.frames.size() ==
           (size_t)pb.window_count * f.cols * f.rows);
    ASSERT(pb.codec == "none");

    /* A corrupted block is rejected before the show can use it. */
    std::vector<unsigned char> corrupt = raw;
    corrupt.back() ^= 0xFF;
    const std::string bad_path = "/tmp/suspended_spheres_corrupt.hbp";
    {
        std::ofstream out(bad_path, std::ios::binary);
        out.write((const char *)corrupt.data(), (std::streamsize)corrupt.size());
    }
    pc::Playback bad;
    ASSERT(!pc::read_hbp(bad_path, &bad, &err));
    std::remove(bad_path.c_str());

    /* A dirty take must not replace the previous export. */
    pc::AnimFile dirty = f;
    dirty.layers[0].amplitude_um = 1500000;
    pc::Trajectory dtraj = pc::bake(dirty);
    ASSERT(!pc::check(dirty, dtraj).ok());
    std::vector<unsigned char> before = read_bytes(path);
    ASSERT(!pc::write_hbp(path, dirty, dtraj, &err));
    ASSERT(read_bytes(path) == before);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A7 — HBP3 frames join and replay through the core                   */
/* ------------------------------------------------------------------ */

static int test_a7_hbp_replay(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    pc::Trajectory t = pc::bake(f);
    const std::string path = "/tmp/suspended_spheres_pattern.hbp";
    std::string err;
    ASSERT(pc::write_hbp(path, f, t, &err));

    pc::Playback pb;
    ASSERT(pc::read_hbp(path, &pb, &err));
    ASSERT(pb.window_ms == f.n * f.dt_ms);

    const int balls = f.cols * f.rows;
    const int64_t T = (int64_t)pb.window_ms * 1000;
    for (int b = 0; b < balls; ++b) {
        for (int w = 0; w < pb.window_count; ++w) {
            const mc_segment_t &fr = pb.frames[(size_t)w * balls + b];

            uint8_t wire[8];
            ASSERT(mc_pack_frame(0, &fr, wire) == 0);
            mc_segment_t back;
            ASSERT(mc_unpack_frame(wire, 8, 0, &back) == 0);
            ASSERT(back.p0 == fr.p0 && back.v0 == fr.v0);
            ASSERT(back.a0 == fr.a0 && back.j == fr.j);

            ASSERT(mc_code_to_um(fr.p0) >= 0);
            ASSERT(mc_code_to_um(fr.p0) <= 2000000);

            if (w > 0) {
                const mc_segment_t &prev = pb.frames[(size_t)(w - 1) * balls + b];
                const int32_t prev_end = mc_segment_eval_um(&prev, T);
                const int32_t prev_speed = mc_segment_speed_um_s(&prev, T);
                ASSERT(abs_i32((int32_t)fr.p0 -
                               mc_um_to_code(prev_end)) <= 1);
                ASSERT(abs_i32((int32_t)fr.v0 -
                               mc_speed_encode(prev_speed)) <= 1);
            }

            const int end_frame = std::min((w + 1) * f.n, t.frame_count - 1);
            const int32_t end_um = mc_segment_eval_um(&fr, T);
            ASSERT(abs_i32(end_um - t.at(end_frame, b)) <= 30500);

            const int32_t a0 = (int32_t)fr.a0 * 1000;
            const int32_t a_end = a0 + (int32_t)fr.j * (int32_t)T;
            ASSERT(a0 >= -9810000);
            ASSERT(a_end >= -9810000);
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A8 — the Python generator is not an input                          */
/* ------------------------------------------------------------------ */

static int test_a8_python_fixture(void) {
    const std::string path = "/tmp/suspended_spheres_sine.anim.json";
    std::remove(path.c_str());
    std::string cmd =
        "python3 tests/fixtures/write_sine.py " + path + " >/dev/null 2>&1";
    ASSERT(system(cmd.c_str()) == 0);

    pc::AnimFile f;
    std::string err;
    ASSERT(pc::parse_anim_file(path, &f, &err));
    ASSERT(f.version == 1 && f.cols == 10 && f.rows == 12);
    ASSERT(f.layers.size() == 1 && f.layers[0].op == pc::OP_SINE);

    ASSERT(!pc::parse_anim_file("tests/fixtures/write_sine.py", &f, &err));
    ASSERT(!err.empty());
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A9 — 120-ball sine inside the ordinary tier                        */
/* ------------------------------------------------------------------ */

static int test_a9_120_ball(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    ASSERT(f.cols * f.rows == 120);
    pc::Trajectory t = pc::bake(f);
    pc::CheckResult r = pc::check(f, t);
    ASSERT(r.ok());
    for (int32_t s : t.samples)
        ASSERT(s >= 0 && s <= 2000000);
    ASSERT(mc_bus_load_percent_with_overhead(f.n, f.dt_ms) < 60);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A10 — wire and microstep fidelity                                  */
/* ------------------------------------------------------------------ */

static int test_a10_fidelity(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    pc::Trajectory t = pc::bake(f);

    int max_wire = 0;
    int max_step = 0;
    int step_changes = 0;
    for (int32_t s : t.samples) {
        int32_t wire = pc::wire_sample_um(s);
        ASSERT(wire == mc_code_to_um(mc_um_to_code(s)));
        int e = abs_i32(s - wire);
        if (e > max_wire) max_wire = e;

        int32_t step = pc::step_sample_um(s);
        ASSERT(step == mc_steps_to_um(mc_um_to_steps(step)));
        int es = abs_i32(s - step);
        if (es > max_step) max_step = es;
        if (step != s) ++step_changes;
    }
    ASSERT(max_wire <= 15300);   /* half a 30.5 µm wire code */
    ASSERT(max_step <= 20000);   /* half a 39.3 µm microstep */
    ASSERT(step_changes > 0);
    return 0;
}

/* ------------------------------------------------------------------ */
/*  A11 — the HBP3 runtime contract (doc/hbp3_design.md)               */
/*                                                                     */
/*  The panel performs exactly two runtime checks: magic and header    */
/*  size.  Everything else — block CRCs, body SHA-256, geometry — is   */
/*  validated at bake time.  These tests pin both sides of that line.  */
/* ------------------------------------------------------------------ */

static int test_a11_runtime_contract(void) {
    pc::AnimFile f;
    ASSERT(pc::parse_anim_file("patterns/golden_sine.anim.json", &f, nullptr));
    pc::Trajectory t = pc::bake(f);
    const std::string path = "/tmp/suspended_spheres_contract.hbp";
    std::string err;
    ASSERT(pc::write_hbp(path, f, t, &err));
    std::vector<unsigned char> raw = read_bytes(path);

    /* Runtime check 1: magic 0x48 0x42 0x50 0x03. */
    ASSERT(raw[0] == 0x48 && raw[1] == 0x42 && raw[2] == 0x50 && raw[3] == 0x03);
    ASSERT((raw[4] | (raw[5] << 8)) == 3);
    const size_t header_len = (size_t)(raw[6] | (raw[7] << 8));

    /* Runtime check 2: header_size fits inside the file. */
    ASSERT(header_len > 0 && 8 + header_len + 4 <= raw.size());

    /* The streaming reader performs exactly these checks, caches the
     * metadata and hands out the body pointer.  Two passes over the same
     * file return identical bytes — the loopable-take loopback contract. */
    pc::HbpPlayback s1, s2;
    ASSERT(pc::read_hbp_stream(path, &s1, &err) == 0);
    ASSERT(s1.window_ms == f.n * f.dt_ms);
    ASSERT(s1.balls == f.cols * f.rows);
    ASSERT(s1.window_count > 0);
    ASSERT(s1.body_size == (size_t)s1.window_count * (size_t)s1.balls * 8);
    ASSERT(pc::read_hbp_stream(path, &s2, &err) == 0);
    ASSERT(s2.window_count == s1.window_count);
    ASSERT(memcmp(s1.body, s2.body, s1.body_size) == 0);

    /* Body integrity: the streamed body is the wire frames, byte for byte,
     * window-major, 8 bytes per ball. */
    pc::Playback pb;
    ASSERT(pc::read_hbp(path, &pb, &err));
    for (int w = 0; w < pb.window_count; ++w) {
        for (int b = 0; b < s1.balls; ++b) {
            const mc_segment_t &fr = pb.frames[(size_t)w * s1.balls + b];
            uint8_t wire[8];
            ASSERT(mc_pack_frame(0, &fr, wire) == 0);
            const uint8_t *p = s1.body + ((size_t)w * s1.balls + (size_t)b) * 8;
            ASSERT(memcmp(p, wire, 8) == 0);
        }
    }

    /* Block table: every entry's CRC32 matches its body bytes, blocks are
     * sequential, and together they cover the body exactly. */
    const size_t count_pos = 8 + header_len;
    const uint32_t block_count = (uint32_t)raw[count_pos] |
        ((uint32_t)raw[count_pos + 1] << 8) |
        ((uint32_t)raw[count_pos + 2] << 16) |
        ((uint32_t)raw[count_pos + 3] << 24);
    ASSERT(block_count == ((uint32_t)s1.window_count + 63) / 64);
    uint32_t covered_windows = 0;
    uint32_t covered_bytes = 0;
    for (uint32_t i = 0; i < block_count; ++i) {
        const uint8_t *e = raw.data() + count_pos + 4 + (size_t)i * 24;
        const uint32_t w0 = (uint32_t)e[0] | ((uint32_t)e[1] << 8) |
            ((uint32_t)e[2] << 16) | ((uint32_t)e[3] << 24);
        const uint32_t wc = (uint32_t)e[4] | ((uint32_t)e[5] << 8) |
            ((uint32_t)e[6] << 16) | ((uint32_t)e[7] << 24);
        const uint32_t byte_count = (uint32_t)e[8] | ((uint32_t)e[9] << 8) |
            ((uint32_t)e[10] << 16) | ((uint32_t)e[11] << 24);
        const uint32_t crc = (uint32_t)e[12] | ((uint32_t)e[13] << 8) |
            ((uint32_t)e[14] << 16) | ((uint32_t)e[15] << 24);
        ASSERT(w0 == covered_windows);
        ASSERT(wc > 0 && wc <= 64);
        ASSERT(byte_count == wc * (uint32_t)s1.balls * 8);
        ASSERT(show_crc32(s1.body + covered_bytes, byte_count) == crc);
        covered_windows += wc;
        covered_bytes += byte_count;
    }
    ASSERT(covered_windows == (uint32_t)s1.window_count);
    ASSERT(covered_bytes == (uint32_t)s1.body_size);

    /* A wrong magic is refused by the streaming reader. */
    std::vector<unsigned char> bad_magic = raw;
    bad_magic[3] = '2';
    const std::string bad_path = "/tmp/suspended_spheres_badmagic.hbp";
    {
        std::ofstream out(bad_path, std::ios::binary);
        out.write((const char *)bad_magic.data(), (std::streamsize)bad_magic.size());
    }
    pc::HbpPlayback bad;
    ASSERT(pc::read_hbp_stream(bad_path, &bad, &err) == -1);
    std::remove(bad_path.c_str());

    /* A header_size field that does not fit the file is refused. */
    std::vector<unsigned char> truncated(raw.begin(),
                                         raw.begin() + (long)(8 + header_len));
    const std::string trunc_path = "/tmp/suspended_spheres_trunc.hbp";
    {
        std::ofstream out(trunc_path, std::ios::binary);
        out.write((const char *)truncated.data(),
                  (std::streamsize)truncated.size());
    }
    pc::HbpPlayback trunc;
    ASSERT(pc::read_hbp_stream(trunc_path, &trunc, &err) == -1);
    std::remove(trunc_path.c_str());

    std::remove(path.c_str());
    return 0;
}

static int reg_a1 = add_test("A1", test_a1_schema);
static int reg_a2 = add_test("A2", test_a2_deterministic);
static int reg_a3 = add_test("A3", test_a3_layers);
static int reg_a4 = add_test("A4", test_a4_groups);
static int reg_a5 = add_test("A5", test_a5_limits_and_report);
static int reg_a6 = add_test("A6", test_a6_hbp);
static int reg_a7 = add_test("A7", test_a7_hbp_replay);
static int reg_a8 = add_test("A8", test_a8_python_fixture);
static int reg_a9 = add_test("A9", test_a9_120_ball);
static int reg_a10 = add_test("A10", test_a10_fidelity);
static int reg_a11 = add_test("A11", test_a11_runtime_contract);

/* A12 — a missing optional integer must keep its default, not inherit the
 * previous parsed key's value.  get_int/get_string used to return true for
 * an absent optional key without writing *out, so phase_deg absorbed
 * wavelength_cols (10) and direction absorbed it again. */
static int test_a12_optional_defaults(void) {
    const char *json =
        "{\"version\":1,\"grid\":[10,12],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":36000,\"tier\":\"ordinary\","
        "\"layers\":[{\"op\":\"sine\",\"amplitude_um\":725000,"
        "\"period_ms\":18000,\"wavelength_cols\":10,\"axis\":\"col\"}],"
        "\"base_um\":735000}";
    pc::AnimFile f;
    std::string err;
    ASSERT(pc::parse_anim_json(json, &f, &err));
    ASSERT(f.layers.size() == 1);
    const pc::Layer &l = f.layers[0];
    ASSERT(l.amplitude_um == 725000);
    ASSERT(l.wavelength_cols == 10);
    ASSERT(l.phase_deg == 0);
    ASSERT(l.direction == 1);
    ASSERT(l.seed == 0);
    ASSERT(l.amplitude2_um == 0);
    ASSERT(l.period2_ms == 0);
    ASSERT(l.wavelength2_cols == 0);
    ASSERT(l.phase2_deg == 0);
    /* Ball 0 (col 0) at t=0: zero spatial and time phase -> base. */
    ASSERT(pc::evaluate(f, 0, 0) == 735000);
    return 0;
}

static int reg_a12 = add_test("A12 optional missing keys keep defaults",
                              test_a12_optional_defaults);

/* A13 — static pose fields (todo 43 amendment): hand-checked millimetre
 * values over a 10 x 12 grid, plane equation, peak and one-period sine. */
static int test_a13_pose_fields(void) {
    const int cols = 10, rows = 12;
    /* ALL ZERO / MID / END on the 2000 mm authoring scale. */
    for (int b = 0; b < cols * rows; ++b) {
        ASSERT(pc::pose_value_um(pc::POSE_ALL_ZERO, b % cols, b / cols,
                                 cols, rows, 200000, 512) == 0);
        ASSERT(pc::pose_value_um(pc::POSE_ALL_MID, b % cols, b / cols,
                                 cols, rows, 200000, 512) == 1000000);
        ASSERT(pc::pose_value_um(pc::POSE_ALL_END, b % cols, b / cols,
                                 cols, rows, 200000, 512) == 2000000);
    }

    /* Tilted plane: (0,0) at the end, (9,11) at 0, every value on the plane
     * z/2000mm + c/(2*(cols-1)) + r/(2*(rows-1)) = 1. */
    ASSERT(pc::pose_value_um(pc::POSE_TILTED_PLANE, 0, 0, cols, rows,
                             200000, 512) == 2000000);
    ASSERT(pc::pose_value_um(pc::POSE_TILTED_PLANE, 9, 11, cols, rows,
                             200000, 512) == 0);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int32_t z = pc::pose_value_um(pc::POSE_TILTED_PLANE, c, r,
                                                cols, rows, 200000, 512);
            const int64_t den = 2LL * (cols - 1) * (rows - 1);
            const int64_t num = 2000000LL *
                (2LL * (cols - 1) * (rows - 1) -
                 (int64_t)c * (rows - 1) - (int64_t)r * (cols - 1));
            const int64_t expected = num / den;
            ASSERT(abs_i32((int32_t)(z - expected)) <= 1);
        }
    }
    const int32_t mid = pc::pose_value_um(pc::POSE_TILTED_PLANE, 4, 5,
                                          cols, rows, 200000, 512);
    ASSERT(mid > 0 && mid < 2000000);

    /* Centre peak: A = 0.20 m, sigma = 2 cells, zero at the corners. */
    const int32_t near = pc::pose_value_um(pc::POSE_CENTRE_PEAK, 4, 5,
                                           cols, rows, 200000, 512);
    const int32_t near2 = pc::pose_value_um(pc::POSE_CENTRE_PEAK, 5, 5,
                                            cols, rows, 200000, 512);
    ASSERT(near > 180000 && near <= 200000);
    ASSERT(near2 > 150000 && near2 <= 200000);
    ASSERT(pc::pose_value_um(pc::POSE_CENTRE_PEAK, 0, 0, cols, rows,
                             200000, 512) == 0);
    ASSERT(pc::pose_value_um(pc::POSE_CENTRE_PEAK, 9, 11, cols, rows,
                             200000, 512) == 0);
    const int32_t close = pc::pose_value_um(pc::POSE_CENTRE_PEAK, 4, 5,
                                            cols, rows, 200000, 1024);
    ASSERT(close > near);  /* wider sigma raises the same off-centre point */
    ASSERT(pc::pose_value_um(pc::POSE_CENTRE_PEAK, 0, 0, cols, rows,
                             200000, 512) == 0);

    /* SINE XY: one period across x and y, diagonal ridges, A = 0.20 m. */
    const int32_t s00 = pc::pose_value_um(pc::POSE_SINE_XY, 0, 0, cols,
                                          rows, 200000, 512);
    const int32_t s20 = pc::pose_value_um(pc::POSE_SINE_XY, 2, 0, cols,
                                          rows, 200000, 512);
    const int32_t s03 = pc::pose_value_um(pc::POSE_SINE_XY, 0, 3, cols,
                                          rows, 200000, 512);
    ASSERT(s00 == 1000000);
    ASSERT(abs_i32(s20 - 1190211) < 1000);   /* 1.0m + 0.2m*sin(72 deg) */
    ASSERT(abs_i32(s03 - 1200000) < 1000);   /* quarter period in y */
    int peaks = 0, troughs = 0;
    int32_t prev = s00;
    for (int c = 1; c < cols; ++c) {
        const int32_t v = pc::pose_value_um(pc::POSE_SINE_XY, c, 0, cols,
                                            rows, 200000, 512);
        if (v > prev && v > 1000000) ++peaks;
        if (v < 1000000) ++troughs;
        prev = v;
    }
    ASSERT(peaks > 0 && troughs > 0);
    ASSERT(abs_i32(pc::pose_value_um(pc::POSE_SINE_XY, 10 % cols, 0, cols,
                                     rows, 200000, 512) - s00) == 0);

    /* A baked pose is clean in pattern_check, and the JSON op parses. */
    pc::AnimFile f = base_file();
    f.rows = 12;
    f.base_um = 0;
    f.layers.clear();
    pc::Layer l;
    l.op = pc::OP_POSE;
    l.pose = pc::POSE_TILTED_PLANE;
    f.layers.push_back(l);
    pc::Trajectory traj;
    ASSERT(pc::bake_and_check(f, &traj).ok());
    ASSERT(traj.at(0, 0) == 2000000);
    ASSERT(traj.at(0, 119) == 0);

    const char *json =
        "{\"version\":1,\"grid\":[10,12],\"dt_ms\":10,\"n\":3,"
        "\"duration_ms\":1000,\"tier\":\"ordinary\",\"base_um\":0,"
        "\"layers\":[{\"op\":\"pose\",\"pose\":\"centre_peak\","
        "\"amplitude_um\":200000,\"sigma_q8\":512}]}";
    pc::AnimFile parsed;
    std::string err;
    ASSERT(pc::parse_anim_json(json, &parsed, &err));
    ASSERT(parsed.layers.size() == 1);
    ASSERT(parsed.layers[0].op == pc::OP_POSE);
    ASSERT(parsed.layers[0].pose == pc::POSE_CENTRE_PEAK);
    ASSERT(pc::evaluate(parsed, 0, 0) == 0);
    ASSERT(pc::evaluate(parsed, 5 * 12 + 5, 0) > 150000);
    return 0;
}

static int reg_a13 = add_test("A13 pose fields (plane, peak, sine)",
                              test_a13_pose_fields);
