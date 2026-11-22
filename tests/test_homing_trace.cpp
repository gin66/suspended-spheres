/* test_homing_trace.cpp — data-driven homing regression from recorded runs.
 *
 * Two recorded sets under tests/fixtures/homing/:
 *   post_fix/  the free-mean threshold reaches the second endstop on all axes
 *   pre_fix/   the old free_min - 20 % span threshold: AX0 happened to pass,
 *              AX1/AX2 stop early (AX1 home 1 false-accepts, AX1/AX2 home 2
 *              stop at the bottom). These are kept as the known-bad baseline.
 *
 * The home-2 trace is the full endstop-to-endstop excursion, so
 *     N = (last_travel + backoff - pre_down) / 3200
 * must match the known span for that rig.
 */

#include <fstream>
#include <string>

#include "assert.h"
#include "test_list.h"

static bool read_trace(const char* path, int32_t* last, int32_t* count) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    if (!std::getline(f, line)) return false;  // header
    int32_t n = 0;
    int32_t t = 0;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t comma = line.find(',');
        if (comma == std::string::npos) return false;
        t = (int32_t)std::stol(line.substr(0, comma));
        ++n;
    }
    if (last) *last = t;
    if (count) *count = n;
    return n > 1;
}

struct TraceCase {
    const char* name;
    const char* file;
    int circ;
    double known_n;
};

static bool measure_n(const TraceCase& c, double* n_turns, int32_t* count) {
    int32_t last = 0;
    if (!read_trace(c.file, &last, count) || *count <= 100) {
        printf("  %s: trace missing or too short (%s)\n", c.name, c.file);
        return false;
    }
    const int32_t backoff = (30 * 6400) / c.circ;
    const int32_t pre_down = (30 * 3200 + c.circ / 2) / c.circ;
    *n_turns = (double)(last + backoff - pre_down) / 3200.0;
    return true;
}

static bool within_tolerance(double n, double known) {
    return n > known - 2.0 && n < known + 2.0;
}

static bool check_post(const TraceCase& c) {
    double n = 0.0;
    int32_t count = 0;
    if (!measure_n(c, &n, &count)) return false;
    const bool ok = within_tolerance(n, c.known_n);
    printf("  POST %s: samples=%d N=%.2f known=%.2f %s\n", c.name, count, n,
           c.known_n, ok ? "ok" : "FAIL");
    return ok;
}

static bool check_pre(const TraceCase& c, bool expect_bad) {
    double n = 0.0;
    int32_t count = 0;
    if (!measure_n(c, &n, &count)) return false;
    const bool within = within_tolerance(n, c.known_n);
    const bool ok = expect_bad ? !within : within;
    printf("  PRE  %s: samples=%d N=%.2f known=%.2f expected_%s %s\n", c.name,
           count, n, c.known_n, expect_bad ? "bad" : "good",
           ok ? "ok" : "FAIL");
    return ok;
}

static int test_trace_post(void) {
    bool ok = true;
    ok = check_post({"AX0", "tests/fixtures/homing/post_fix/ax0_home2_sg.csv", 30,
                     98.55}) && ok;
    ok = check_post({"AX1", "tests/fixtures/homing/post_fix/ax1_home2_sg.csv", 100,
                     36.30}) && ok;
    ok = check_post({"AX2", "tests/fixtures/homing/post_fix/ax2_home2_sg.csv", 126,
                     28.70}) && ok;
    ASSERT(ok);
    return 0;
}

static int test_trace_pre(void) {
    bool ok = true;
    ok = check_pre({"AX0", "tests/fixtures/homing/pre_fix/ax0_home2_sg.csv", 30,
                    98.55}, false) && ok;
    ok = check_pre({"AX1", "tests/fixtures/homing/pre_fix/ax1_home2_sg.csv", 100,
                    36.30}, true) && ok;
    ok = check_pre({"AX2", "tests/fixtures/homing/pre_fix/ax2_home2_sg.csv", 126,
                    28.70}, true) && ok;
    ASSERT(ok);
    return 0;
}

static int reg_trace_post = add_test("TRACE", test_trace_post);
static int reg_trace_pre = add_test("TRACE-PRE", test_trace_pre);
