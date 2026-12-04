/* test_homing_replay.cpp — drive the real min-based adjust over captured
 * SG_RESULT(travel) traces on the PC.
 *
 * The fixtures are raw SG_RESULT samples per commanded travel (one per 20 ms),
 * independent of SGTHRS, so DIAG asserts when SG_RESULT <= 2*SGTHRS. This runs
 * the same adjust_sgthrs() the firmware uses, so a formula change is checked
 * against real rig data without flashing. It prints each axis' loop and the
 * final homing trip point, and guards the mechanics (level only decreases, the
 * loop terminates).
 */

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

struct Sample {
    int32_t travel;
    int32_t sg;
};

static bool load(const char* path, std::vector<Sample>* out) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    std::getline(f, line);  // traveled,sg,thr
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t c1 = line.find(',');
        const size_t c2 = line.find(',', c1 + 1);
        if (c1 == std::string::npos || c2 == std::string::npos) continue;
        const long t = std::stol(line.substr(0, c1));
        const long sg = std::stol(line.substr(c1 + 1, c2 - c1 - 1));
        if (t > 0 && sg > 0) out->push_back({(int32_t)t, (int32_t)sg});
    }
    return out->size() > 100;
}

// The measurement/up-run window: pre-down length, starting after the blind ramp.
static constexpr int32_t kStart = 1040;
static constexpr int32_t kCap = 5333;
static constexpr int32_t kDecel = 2000;  // blanked decel tail (speed^2/2accel + 1000)
static constexpr int kMaxAdjust = 8;

static int test_replay_min_based_loop(void) {
    const char* files[] = {
        "tests/fixtures/homing/repeatability/ax0_run01.csv",
        "tests/fixtures/homing/repeatability/ax1_run01.csv",
        "tests/fixtures/homing/repeatability/ax2_run01.csv",
        // Fresh captures from the current rig (v0.1.58): the free band stays
        // high, so the bootstrap level validates with no adjustment.
        "tests/fixtures/homing/current/ax0_search.csv",
        "tests/fixtures/homing/current/ax1_search.csv",
        "tests/fixtures/homing/current/ax2_search.csv",
    };
    for (const char* p : files) {
        std::vector<Sample> s;
        // A missing fixture fails the test; a skipped file is a false pass.
        if (!load(p, &s)) {
            printf("  missing or unreadable fixture: %s\n", p);
            ASSERT(false);
        }
        const int32_t last = s.back().travel;

        uint8_t reg = 90;          // bootstrap SGTHRS; DIAG level = 2*reg
        int32_t mn = 0, mx = 0;
        bool seen = false;
        bool clean = false;
        int it = 0;
        for (; it < kMaxAdjust; ++it) {
            int32_t trip = -1;
            for (const Sample& x : s) {
                if (x.travel < kStart || x.travel > kCap - kDecel) continue;
                if (!seen) {
                    mn = mx = x.sg;
                    seen = true;
                } else {
                    if (x.sg < mn) mn = x.sg;
                    if (x.sg > mx) mx = x.sg;
                }
                // The trip decision is the production function, not a restated
                // doubling in the test.
                if (homing_core::sg_trip((uint16_t)x.sg, reg)) {
                    trip = x.travel;
                    break;
                }
            }
            if (trip < 0) {
                clean = true;
                break;
            }
            const uint8_t next =
                homing_core::adjust_sgthrs(reg, seen, (int16_t)mn, (int16_t)mx);
            printf("  %s it%d: trip@%d reg %u(L%u) band %d..%d -> %u\n", p, it,
                   trip, reg, 2u * reg, mn, mx, next);
            // next <= reg is the only assertion about the level itself: the
            // recorded thr is not graded, and the level shape is a property of
            // adjust_sgthrs, not of the rig.
            ASSERT(next <= reg);   // min-based, level only decreases
            ASSERT(next >= 1);
            reg = next;
        }

        // Homing run over the rest of the travel at the settled level.
        int32_t hit = -1;
        for (const Sample& x : s) {
            if (x.travel > kCap && homing_core::sg_trip((uint16_t)x.sg, reg)) {
                hit = x.travel;
                break;
            }
        }
        const double pct = hit >= 0 ? 100.0 * (double)hit / (double)last : -1.0;
        printf("  %s: settled reg=%u (L%u) clean=%d loops=%d homing_trip=%.1f%%\n",
               p, reg, 2u * reg, clean, it, pct);
        ASSERT(reg <= 90);
        ASSERT(clean || it == kMaxAdjust);  // terminates
    }
    return 0;
}

static int reg_replay1 =
    add_test("captured SG(travel) replay: min-based adjust loop",
             test_replay_min_based_loop);

/* The current-rig files hold two runs back to back: the bounded Measure
 * (travel 0..pre-down) and the Search from the bottom (travel resets to 0).
 * The raw rows, including sg==0, are needed here: the low SG at the ramp and
 * in the deceleration tail is the evidence for the blanking. */
struct RawSample {
    int32_t travel;
    int32_t sg;
    int32_t thr;
};

static bool load_raw(const char* path, std::vector<RawSample>* out) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    std::getline(f, line);  // traveled,sg,thr
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t c1 = line.find(',');
        const size_t c2 = line.find(',', c1 + 1);
        if (c1 == std::string::npos || c2 == std::string::npos) continue;
        out->push_back({(int32_t)std::stol(line.substr(0, c1)),
                        (int32_t)std::stol(line.substr(c1 + 1, c2 - c1 - 1)),
                        (int32_t)std::stol(line.substr(c2 + 1))});
    }
    return !out->empty();
}

// Split at a travel reset (the next run starts near 0).
static std::vector<std::vector<RawSample>> split_runs(
    const std::vector<RawSample>& rows) {
    std::vector<std::vector<RawSample>> out;
    std::vector<RawSample> run;
    int32_t last = -1;
    for (const RawSample& x : rows) {
        if (!run.empty() && x.travel < last) {
            out.push_back(run);
            run.clear();
        }
        run.push_back(x);
        last = x.travel;
    }
    if (!run.empty()) out.push_back(run);
    return out;
}

// Verify the blanking windows against the measured SG_RESULT:
//  - below the accel blank the ramp SG is at/below the trip level;
//  - the armed constant-speed window stays above it (a clean band);
//  - in the Measure's deceleration/slow-speed tail SG collapses to 0..8, so
//    the decel blank must keep those samples out of both the trip and the band.
static int test_replay_blank_windows(void) {
    const char* files[] = {
        "tests/fixtures/homing/current/ax0_search.csv",
        "tests/fixtures/homing/current/ax1_search.csv",
        "tests/fixtures/homing/current/ax2_search.csv",
    };
    // travelAt(1020 ms, 2000 step/s, 2000 step/s^2) and
    // speed^2/(2*accel) + 1000, matching homing_core::makeParams.
    constexpr int32_t kAccelTravel = 1040;
    constexpr int32_t kDecelZone = 2000;
    int checked = 0;
    for (const char* p : files) {
        std::vector<RawSample> raw;
        if (!load_raw(p, &raw)) {
            printf("  missing or unreadable fixture: %s\n", p);
            ASSERT(false);
        }
        auto runs = split_runs(raw);
        for (size_t i = 0; i < runs.size(); ++i) {
            const auto& r = runs[i];
            const int32_t cap = r.back().travel;
            const int32_t thr = r.front().thr;
            int accel_below = 0;
            int decel_below = 0;
            int32_t armed_min = 32767;
            int32_t armed_max = -1;
            int armed_n = 0;
            for (const RawSample& x : r) {
                if (x.travel < kAccelTravel) {
                    if (x.sg > 0 && x.sg <= thr) ++accel_below;
                    continue;
                }
                if (x.travel > cap - kDecelZone) {
                    if (x.sg <= thr) ++decel_below;
                    continue;
                }
                if (x.sg > 0) {
                    if (x.sg < armed_min) armed_min = x.sg;
                    if (x.sg > armed_max) armed_max = x.sg;
                    ++armed_n;
                }
            }
            printf("  %s run%zu: cap=%d thr=%d | ramp_below=%d | armed %d..%d (%d) | decel_below=%d\n",
                   p, i, cap, thr, accel_below, armed_min, armed_max, armed_n,
                   decel_below);
            ASSERT(accel_below > 0);   // the ramp needs the accel blank
            ASSERT(armed_n > 10);
            ASSERT(armed_min > thr);   // the armed band is free
            if (i == 0) {
                // Measure run: the decel/slow-speed tail collapses.
                ASSERT(decel_below > 0);
            }
            ++checked;
        }
    }
    printf("  blanking windows checked on %d recorded runs\n", checked);
    ASSERT(checked >= 6);  // 3 axes x (Measure + Search)
    return 0;
}

static int reg_replay2 =
    add_test("captured SG phases: accel/armed/decel blanking",
             test_replay_blank_windows);
