/* test_fly_iterate.cpp — one Fly loop iteration above the BSP.
 *
 * The production `fly_loop::iterate` is called with the host BSP stub and a
 * Runtime of fakes. This is the loop body, not a re-implementation: the test
 * sees the effects it applies and the pace it returns. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "homing.h"
#include "test_list.h"

namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;

uint32_t s_service_calls;
uint32_t s_console_calls;
uint32_t s_stats_calls;
uint32_t s_send_calls;

void service_can(void*) { ++s_service_calls; }
int board_id(void*) { return -1; }
bool send_can(void*, int, const uint8_t*, uint8_t) {
    ++s_send_calls;
    return true;
}
const mc_geometry_t* geometry(void*) {
    static mc_geometry_t g = {};
    return &g;
}
void poll_console(void*) { ++s_console_calls; }
bool take_reinit(void*) { return false; }
int mcu_temp(void*) { return 25; }
void log_line(void*, const char*) {}
bool console_stats(void*) {
    ++s_stats_calls;
    return true;
}

const fly_loop::Runtime kRuntime = {
    nullptr,        service_can, board_id,  send_can,      geometry,
    poll_console,   take_reinit, mcu_temp,  log_line,      console_stats,
};

void reset(uint32_t now_ms) {
    stub::reset();
    stub::set_now_ms(now_ms);
    homing::init(s_ctrl, homing::Config{}, s_trace);
    s_service_calls = 0;
    s_console_calls = 0;
    s_stats_calls = 0;
    s_send_calls = 0;
}

}  // namespace

// IT1: a bootloader-pending iteration runs only the bootloader step and
// returns the idle pace; the CAN adapter still ran first.
static int test_it1_bootloader_iteration(void) {
    reset(1000);
    fly_loop::AppState s;
    s.bootloader_pending = true;
    s.tmc_ready = fly_loop::kTmcAll;
    s.next_report_ms = 5000;  // not due

    const uint32_t pace =
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(pace == 1000);
    ASSERT(s_service_calls == 1);
    ASSERT(s_console_calls == 1);
    ASSERT(stub::reset_calls() == 1);  // request_bootloader_reset
    ASSERT(stub::last_drivers_enable_value() == false);
    ASSERT(s_stats_calls == 0);
    return 0;
}

// IT2: an idle iteration returns the idle pace and reaches the periodic CAN
// statistics hook, which the old loop printed once a second.
static int test_it2_idle_iteration(void) {
    reset(1000);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s.node_state = MC_STATUS_IDLE;
    s.next_report_ms = 0;  // due
    /* Keep homing busy so the iteration does not run tmc2209::poll(); that
     * would leave the TMC UART state changed for later tests. */
    homing::Config hc;
    hc.pre_down_steps = 0;
    hc.use_span_cap = false;
    hc.max_travel_steps = 100000;
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &hc));

    const uint32_t pace =
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(pace == 1000);
    ASSERT(s_service_calls == 1);
    ASSERT(s_console_calls == 1);
    ASSERT(s_stats_calls == 1);
    ASSERT(s.next_report_ms == 2000);
    ASSERT(stub::reset_calls() == 0);
    return 0;
}

static int reg_it1 = add_test("IT1 bootloader iteration", test_it1_bootloader_iteration);
static int reg_it2 = add_test("IT2 idle iteration", test_it2_idle_iteration);
