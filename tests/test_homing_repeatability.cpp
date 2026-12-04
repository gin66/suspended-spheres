/* test_homing_repeatability.cpp — 30 recorded homes (10 per axis) kept as a
 * recording of the rig, plus the invariants the live path still claims.
 *
 * The trace rows are `traveled,sg,thr` at 20 ms.  The `thr` column is the
 * DIAG level the rig ran (2*SGTHRS).  Each row's `sg` is fed through the
 * production trip comparator (`sg_trip(sg, thr/2)`) and the production
 * search evaluator (`evaluate`); a row-level trip is an accept at that
 * travel.  When no row crosses, the accept is the ISR-latched edge between
 * two samples (the last row is 0..116 steps before the recorded accept), and
 * the gap is checked.  Then:
 *   1. the accept travel is inside the cap and after the acceleration blank;
 *   2. no row accepts before the accept; a row-level trip is the accept;
 *   3. the settle/accel-blank/decel gates reject a DIAG where the firmware
 *      would ignore it;
 *   4. N = accept + backoff - pre_down matches the recorded N, and the
 *      run-on rows are still run-on.
 *
 * The threshold value itself is not graded: `thr` is recorded evidence of
 * what the rig ran, and the live accept rule is the DIAG latch.  The trip
 * decision and the search gating are the production functions.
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
/* A 20 ms sample is 40 steps at 2000 step/s; the recorded accept is at most
 * 116 steps past the last row. 200 steps bounds the inter-sample latch and
 * also the one-row disagreement a row-level trip may have with it. */
static const int32_t kSampleGapSteps = 200;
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

        // The thr column records the level the rig drove. It is not the live
        // accept rule and is not asserted; the live claims are the cap and the
        // acceleration blank.
        printf("  %s: recorded thr=%d, accept=%d\n", c.name.c_str(), c.thr,
               c.accept);

        const homing_core::Params p = params_for(c);
        const uint16_t ma = (uint16_t)kRunMa[c.axis];
        homing_core::State s;

        /* Invariants the live path still claims on the recorded record. */
        if (c.accept <= 0 || c.accept >= p.max_travel_steps) {
            printf("  %s: recorded accept %d not inside the cap %d\n",
                   c.name.c_str(), c.accept, p.max_travel_steps);
            ASSERT(false);
        }
        // The pseudo-elapsed of a sample is travel/2 (2000 step/s). The
        // recorded DIAG must fall after the accel blank, or the firmware
        // would have discarded it.
        const uint32_t accept_elapsed = (uint32_t)(c.accept / 2);
        if (accept_elapsed <= p.accel_blank_ms) {
            printf("  %s: recorded DIAG (elapsed %u ms) not after the blank %u\n",
                   c.name.c_str(), accept_elapsed, p.accel_blank_ms);
            ASSERT(false);
        }

        /* Feed each row's SG through the production threshold and the
         * production search evaluator. A row-level trip is the accept; when
         * no row crosses, the recorded accept is the ISR edge between two
         * samples, and it must sit within one sample of the last row. */
        homing_core::reset(&s, 0);
        int32_t accept = -1;
        for (const Row& r : rows) {
            const uint32_t t = (uint32_t)(r.traveled / 2);
            /* `thr` is the recorded DIAG level (2*SGTHRS): the production
             * comparator must assert exactly on the samples at or below it. */
            const bool diag =
                homing_core::sg_trip((uint16_t)r.sg, (uint8_t)(r.thr / 2));
            if (diag != (r.sg <= r.thr)) {
                printf("  %s: sg_trip(sg=%d, thr=%d) = %d\n",
                       c.name.c_str(), r.sg, r.thr, diag ? 1 : 0);
                ASSERT(false);
            }
            const homing_core::Action a = homing_core::evaluate(
                p, &s, t, t, r.traveled, diag, ma, ma);
            if (a == homing_core::Action::Accept) {
                accept = r.traveled;
                break;
            }
            if (a != homing_core::Action::Continue) {
                printf("  %s: row action %d at travel=%d\n",
                       c.name.c_str(), (int)a, r.traveled);
                ASSERT(false);
            }
        }
        if (accept < 0) {
            const int32_t gap = c.accept - rows.back().traveled;
            if (gap < 0 || gap > kSampleGapSteps) {
                printf("  %s: no row trip and recorded accept gap %d\n",
                       c.name.c_str(), gap);
                ASSERT(false);
            }
            accept = c.accept;
        } else if (accept < c.accept - kSampleGapSteps ||
                   accept > c.accept + kSampleGapSteps) {
            printf("  %s: row accept %d vs recorded %d\n", c.name.c_str(),
                   accept, c.accept);
            ASSERT(false);
        }

        /* N from the accepted stop. */
        const int32_t backoff = (30 * 6400) / c.circ;
        const int32_t pre_down = (30 * 3200 + c.circ / 2) / c.circ;
        const double n = (double)(accept + backoff - pre_down) / 3200.0;
        /* A row-level accept may differ from the recorded edge by under one
         * sample (kSampleGapSteps), so N inherits that bound. run_on needs
         * 0.5 turn, far above it. */
        const double n_tol = (double)kSampleGapSteps / 3200.0;
        if (std::fabs(n - c.expected_n) > n_tol) {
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
        homing_core::Action a;
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(p, &s, accept_elapsed, accept_elapsed,
                                  p.settle_steps - 1, true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside settle accepted\n", c.name.c_str());
            ASSERT(false);
        }
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(p, &s, 0, 0, accept, true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside accel blank accepted\n",
                   c.name.c_str());
            ASSERT(false);
        }
        homing_core::reset(&s, 0);
        a = homing_core::evaluate(
            p, &s, accept_elapsed, accept_elapsed,
            p.max_travel_steps - p.decel_zone_steps + 1, true, ma, ma);
        if (a != homing_core::Action::Continue) {
            printf("  %s: DIAG inside decel zone accepted\n",
                   c.name.c_str());
            ASSERT(false);
        }
    }

    printf("  TRACE-10X: %zu traces, cap+blank+DIAG+N+class+blanking ok\n",
           cases.size());
    return 0;
}

static int reg_trace_10x = add_test("TRACE-10X", test_repeatability);
