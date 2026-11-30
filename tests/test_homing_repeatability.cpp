/* test_homing_repeatability.cpp — 30 recorded homes (10 per axis) as a host
 * regression for the homing decision logic.
 *
 * The trace rows are `traveled,sg,thr` at 20 ms.  The DIAG trigger itself is
 * NOT in the rows: the firmware accepts on the ISR-latched DIAG between two
 * 20 ms samples (the last row is 4..116 steps before the accept).  So the
 * test injects the recorded accept travel as the synthetic DIAG edge and
 * checks:
 *   1. the host threshold rule reproduces the recorded thr from the free
 *      calibration window;
 *   2. no row before the injected edge accepts; the edge accepts;
 *   3. the settle/accel-blank/decel gates reject a DIAG where the firmware
 *      would ignore it;
 *   4. N = accept + backoff - pre_down matches the recorded N, and the
 *      run-on rows are still run-on.
 *
 * Fixtures: tests/fixtures/homing/repeatability/ (raw traces and manifest.csv).
 * Raw evidence: doc/bench/homing_repeatability/20261122/.
 */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

struct Row {
    int32_t traveled;
    int32_t sg;
    int32_t thr;
};

struct Case {
    std::string name;
    int axis;
    int circ;
    int span;
    int dir;
    int32_t accept;
    std::string src;
    int thr;
    std::string flag;
    double expected_n;
};

static const int kRunMa[3] = {300, 600, 300};
/* In-family means of the 30 records (run-on rows excluded).  A clean home
 * must stay within 0.25 turn of its axis mean; a run-on must exceed it by
 * 0.5 turn. */
static const double kCleanMean[3] = {98.7675125, 36.0952222, 28.7437};
static const char* kManifest =
    "tests/fixtures/homing/repeatability/manifest.csv";
static const char* kTraceDir = "tests/fixtures/homing/repeatability/";

static bool read_manifest(std::vector<Case>* out) {
    std::ifstream f(kManifest);
    if (!f) {
        printf("  manifest missing: %s\n", kManifest);
        return false;
    }
    std::string line;
    if (!std::getline(f, line)) return false;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::istringstream is(line);
        std::string field[10];
        for (int i = 0; i < 10; ++i) {
            if (!std::getline(is, field[i], ',')) return false;
        }
        Case c;
        c.name = field[0];
        c.axis = std::stoi(field[1]);
        c.circ = std::stoi(field[2]);
        c.span = std::stoi(field[3]);
        c.dir = std::stoi(field[4]);
        c.accept = (int32_t)std::stol(field[5]);
        c.src = field[6];
        c.thr = std::stoi(field[7]);
        c.flag = field[8];
        c.expected_n = std::stod(field[9]);
        out->push_back(c);
    }
    return true;
}

static bool read_trace(const std::string& path, std::vector<Row>* out) {
    std::ifstream f(path);
    if (!f) {
        printf("  trace missing: %s\n", path.c_str());
        return false;
    }
    std::string line;
    if (!std::getline(f, line)) return false;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::istringstream is(line);
        std::string a, b, c;
        if (!std::getline(is, a, ',') || !std::getline(is, b, ',') ||
            !std::getline(is, c, ',')) {
            return false;
        }
        out->push_back({(int32_t)std::stol(a), (int32_t)std::stol(b),
                        (int32_t)std::stol(c)});
    }
    return out->size() > 10;
}

static homing_core::Params params_for(const Case& c) {
    const int32_t cal_end = (40 * 3200 + c.circ / 2) / c.circ;
    homing_core::Params p{};
    p.max_travel_steps = (c.span + 1) * 3200;
    p.timeout_ms = 1000000;
    p.accel_blank_ms = 2000u * 1000u / 64000u + 20u;  // 51 ms
    p.progress_timeout_ms = 2000;
    p.settle_steps = cal_end + 40;  // 20 ms at 2000 step/s
    p.decel_zone_steps = 2000 * 2000 / (2 * 64000) + 1000;
    return p;
}

static int test_repeatability(void) {
    std::vector<Case> cases;
    if (!read_manifest(&cases)) {
        ASSERT(false);
    }
    if (cases.size() != 30) {
        printf("  expected 30 cases, got %zu\n", cases.size());
        ASSERT(false);
    }

    for (const Case& c : cases) {
        std::vector<Row> rows;
        if (!read_trace(std::string(kTraceDir) + c.name + ".csv", &rows)) {
            printf("  %s: bad trace\n", c.name.c_str());
            ASSERT(false);
        }

        const int32_t cal_start = (30 * 3200 + c.circ / 2) / c.circ;
        const int32_t cal_end = (40 * 3200 + c.circ / 2) / c.circ;
        uint32_t sum = 0;
        int count = 0;
        for (const Row& r : rows) {
            if (r.traveled >= cal_start && r.traveled <= cal_end) {
                sum += (uint32_t)r.sg;
                ++count;
            }
        }
        if (count == 0) {
            printf("  %s: empty calibration window\n", c.name.c_str());
            ASSERT(false);
        }
        const uint16_t free_mean = (uint16_t)(sum / (uint32_t)count);
        const int thr_host =
            2 * homing_core::adaptive_sgthrs_free_mean(free_mean);
        if (thr_host != c.thr) {
            printf("  %s: thr host=%d recorded=%d free_mean=%u\n",
                   c.name.c_str(), thr_host, c.thr, free_mean);
            ASSERT(false);
        }

        const homing_core::Params p = params_for(c);
        const uint16_t ma = (uint16_t)kRunMa[c.axis];
        homing_core::State s;

        /* No row before the recorded stop may accept. */
        homing_core::reset(&s, 0);
        for (const Row& r : rows) {
            if (r.traveled >= c.accept) break;
            const uint32_t t = (uint32_t)(r.traveled / 2);
            const homing_core::Action a = homing_core::evaluate(
                p, &s, t, t, r.traveled, false, ma, ma);
            if (a != homing_core::Action::Continue) {
                printf("  %s: early action %d at travel=%d\n",
                       c.name.c_str(), (int)a, r.traveled);
                ASSERT(false);
            }
        }

        /* Injected DIAG at the recorded accept travel. */
        const uint32_t t_accept = (uint32_t)(c.accept / 2);
        homing_core::Action a = homing_core::evaluate(
            p, &s, t_accept, t_accept, c.accept, true, ma, ma);
        if (a != homing_core::Action::Accept) {
            printf("  %s: injected DIAG action %d (expected Accept)\n",
                   c.name.c_str(), (int)a);
            ASSERT(false);
        }

        /* N from the recorded stop. */
        const int32_t backoff = (30 * 6400) / c.circ;
        const int32_t pre_down = (30 * 3200 + c.circ / 2) / c.circ;
        const double n =
            (double)(c.accept + backoff - pre_down) / 3200.0;
        if (std::fabs(n - c.expected_n) > 0.0002) {
            printf("  %s: N=%.4f expected=%.4f\n", c.name.c_str(), n,
                   c.expected_n);
            ASSERT(false);
        }

        /* Classification of the mechanical record. */
        const double mean = kCleanMean[c.axis];
        if (c.flag == "run_on") {
            if (n - mean <= 0.5) {
                printf("  %s: flagged run_on but N=%.4f mean=%.4f\n",
                       c.name.c_str(), n, mean);
                ASSERT(false);
            }
        } else if (std::fabs(n - mean) >= 0.25) {
            printf("  %s: clean but N=%.4f mean=%.4f\n", c.name.c_str(), n,
                   mean);
            ASSERT(false);
        }

        /* A DIAG inside the settle window, the acceleration blank, or the
         * deceleration zone is ignored. */
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(p, &s, t_accept, t_accept, p.settle_steps - 1,
                              true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside settle accepted\n", c.name.c_str());
            ASSERT(false);
        }
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(p, &s, 0, 0, c.accept, true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside accel blank accepted\n",
                   c.name.c_str());
            ASSERT(false);
        }
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(
            p, &s, t_accept, t_accept,
            p.max_travel_steps - p.decel_zone_steps + 1, true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside decel zone accepted\n",
                   c.name.c_str());
            ASSERT(false);
        }
    }

    printf("  TRACE-10X: %zu traces, threshold+DIAG+N+class+blanking ok\n",
           cases.size());
    return 0;
}

static int reg_trace_10x = add_test("TRACE-10X", test_repeatability);
