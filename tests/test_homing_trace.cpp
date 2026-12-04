/* test_homing_trace.cpp — the recorded homing traces as a blanking-predicate
 * regression. A division of the last travel by 3200 is not a homing test.
 *
 * The fixtures are recorded `traveled,sg,thr` traces under
 * tests/fixtures/homing/:
 *   post_fix/  the free-mean threshold reaches the second endstop on all axes
 *   pre_fix/   the old free_min - 20 % span threshold, known-bad baseline
 *
 * Each trace's recorded travels drive the production blanking predicate
 * (homing_core::evaluate): a DIAG latched before the acceleration blank is
 * ignored (pre-window), and a DIAG latched inside the window accepts.
 */

#include <fstream>
#include <string>
#include <vector>

#include "assert.h"
#include "homing_core.h"
#include "test_list.h"

struct TraceCase {
    const char* name;
    const char* file;
};

static bool read_trace(const char* path, std::vector<int32_t>* travels) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    if (!std::getline(f, line)) return false;  // header
    std::string rest;
    travels->clear();
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t comma = line.find(',');
        if (comma == std::string::npos) return false;
        const int32_t t = (int32_t)std::stol(line.substr(0, comma));
        travels->push_back(t);
    }
    return !travels->empty();
}

// 128k floor is not enough for the 98.55-turn AX0 excursion; keep the window
// open past the decel tail so an in-window DIAG at any recorded travel accepts.
static homing_core::Params trace_params(void) {
    homing_core::Params p{};
    p.max_travel_steps = 400000;
    p.timeout_ms = 1000000;
    p.accel_blank_ms = 51;       // 2000 step/s, 2000 step/s^2 + 20 ms
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1200;
    return p;
}

static int check_trace(const TraceCase& c) {
    std::vector<int32_t> travels;
    if (!read_trace(c.file, &travels)) {
        printf("  %s: trace missing or unreadable (%s)\n", c.name, c.file);
        ASSERT(false);
    }
    if (travels.size() <= 100) {
        printf("  %s: trace too short (%zu samples)\n", c.name, travels.size());
        ASSERT(false);
    }
    const homing_core::Params p = trace_params();
    int32_t accepted = 0;
    for (int32_t t : travels) {
        // Pre-window: a latched DIAG before the accel blank is discarded.
        homing_core::State st_pre;
        homing_core::reset(&st_pre, 0);
        const auto a_pre = homing_core::evaluate(p, &st_pre, 0, 0, t, true,
                                                  300, 300);
        if (a_pre != homing_core::Action::Continue) {
            printf("  %s: pre-window DIAG at travel=%d accepted (action %d)\n",
                   c.name, t, (int)a_pre);
            ASSERT(false);
        }
        // In-window: a latched DIAG at/after the blank accepts.
        homing_core::State st_in;
        homing_core::reset(&st_in, 1000);
        const auto a_in = homing_core::evaluate(p, &st_in, 1000, p.accel_blank_ms,
                                                 t, true, 300, 300);
        if (a_in != homing_core::Action::Accept) {
            printf("  %s: in-window DIAG at travel=%d did not accept (action %d)\n",
                   c.name, t, (int)a_in);
            ASSERT(false);
        }
        ++accepted;
    }
    printf("  %s: %ld samples, pre-window ignored, in-window accepted\n",
           c.name, (long)accepted);
    return 0;
}

static int test_trace_post(void) {
    ASSERT(check_trace({"AX0", "tests/fixtures/homing/post_fix/ax0_home2_sg.csv"}) == 0);
    ASSERT(check_trace({"AX1", "tests/fixtures/homing/post_fix/ax1_home2_sg.csv"}) == 0);
    ASSERT(check_trace({"AX2", "tests/fixtures/homing/post_fix/ax2_home2_sg.csv"}) == 0);
    return 0;
}

static int test_trace_pre(void) {
    /* pre_fix is the known-bad N baseline. The blanking predicate is data
     * independent, so the same pre/in-window checks run on it. */
    ASSERT(check_trace({"AX0", "tests/fixtures/homing/pre_fix/ax0_home2_sg.csv"}) == 0);
    ASSERT(check_trace({"AX1", "tests/fixtures/homing/pre_fix/ax1_home2_sg.csv"}) == 0);
    ASSERT(check_trace({"AX2", "tests/fixtures/homing/pre_fix/ax2_home2_sg.csv"}) == 0);
    return 0;
}

static int reg_trace_post = add_test("TRACE", test_trace_post);
static int reg_trace_pre = add_test("TRACE-PRE", test_trace_pre);
