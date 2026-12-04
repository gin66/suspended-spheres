/* test_homing_controller.cpp — the homing policy (lib/homing) driven over the
 * host BSP.
 *
 * This is the layer that used to live in rp2040/src/hw_untested/homing.cpp and
 * that no host test could reach: which axis runs next, when the SG ring rolls
 * and the SGTHRS is rewritten, what the accept records, and what a cancel does
 * to the pending queue. Every call below is the production function; the chip
 * is tests/fly_bsp_stub.cpp and the state is a Controller the test owns.
 */

#include <fstream>
#include <sstream>
#include <string.h>
#include <string>
#include <vector>

#include "assert.h"
#include "fly_bsp_stub.h"
#include "homing.h"
#include "homing_core.h"
#include "test_list.h"

using homing::Config;
using homing::Controller;
namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
Controller s_ctrl;

/* The driver's normal settings, one set for every axis. */
bool driver_config(void*, uint8_t, homing_core::RestoreState* out) {
    out->run_ma = 300;
    out->hold_ma = 150;
    out->sgthrs = 90;
    out->tcoolthrs = homing_core::kTcoolthrsOpen;
    return true;
}

int32_t steps_per_mm(void*, uint8_t) { return 1668861; /* 25.4 steps/mm */ }

bool s_room = false;
uint32_t s_lines = 0;

void log_sink(const char*, void*) { ++s_lines; }
bool log_has_room(void*) { return s_room; }

/* A quiet controller: the log callbacks are present but the sink has no room,
 * so no line is emitted. */
void reset(bool with_log_room = false, bool with_driver = true) {
    stub::reset();
    homing::init(s_ctrl, Config{}, s_trace);
    s_ctrl.driver_config = with_driver ? driver_config : nullptr;
    s_ctrl.steps_per_mm_q16 = steps_per_mm;
    s_room = with_log_room;
    s_ctrl.log_line = log_sink;
    s_ctrl.log_room = log_has_room;
    s_ctrl.log_ctx = nullptr;
}

Config bench_config() {
    Config c;
    c.speed_hz = 2000;
    c.accel_hz2 = 2000;
    c.start_ma = 100;
    c.sgthrs = 90;
    c.pre_down_steps = 200;   /* explicit: no steps/mm derivation in the cap */
    c.backoff_steps = 50;
    c.settle_steps = 0;
    c.timeout_ms = 60000;
    c.use_span_cap = false;
    c.max_travel_steps = 4000;
    return c;
}

}  // namespace

// 1. A queued mask homes one axis at a time, lowest axis first.
static int test_hc_ctrl1_queue_starts_lowest_axis(void) {
    reset();

    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x05u, &c));
    ASSERT(homing::busy(s_ctrl));
    ASSERT(homing::activeAxis(s_ctrl) == 0);
    /* The pre-down of axis 0 is the first move. */
    ASSERT(stub::stepper_start_calls(0) == 1);
    /* -up_sign * pre_down: axis 0 is wired to raise on negative steps. */
    ASSERT(stub::last_start_steps(0) == 200);
    ASSERT(stub::stepper_start_calls(2) == 0);
    return 0;
}

// 2. An axis that is not ready or is still moving refuses the whole queue: no
//    move is started and the machine stays idle.
static int test_hc_ctrl2_rejects_busy_or_unready_axis(void) {
    reset();
    stub::set_driver_ready(1, false);
    Config c = bench_config();
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(stub::stepper_start_calls(1) == 0);

    reset();
    stub::set_driver_ready(1, true);
    stub::set_stopped(1, false);   /* a move is running */
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(stub::stepper_start_calls(1) == 0);

    reset();
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x00u, &c));
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x10u, &c));
    return 0;
}

// 3. A running search accepts no second queue; a faulted one does.
static int test_hc_ctrl3_busy_and_fault_gate(void) {
    reset();
    stub::set_driver_ready(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    homing::cancel(s_ctrl, stub::ops());
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::CancelWait);
    /* The stub leaves a stopped axis in motion until the test says the move
     * ended; the restore then runs and the machine is usable again. */
    stub::set_stopped(0, true);
    for (uint32_t t = 1; t <= 20 && homing::busy(s_ctrl); ++t) {
        homing::poll(s_ctrl, stub::ops(), t);
    }
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    return 0;
}

// 4. The pre-down runs down by the configured steps and the search then starts
//    with the derived band-calibrated Measure length.
static int test_hc_ctrl4_predown_then_measure(void) {
    reset();
    stub::set_driver_ready(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::PreDown);
    ASSERT(stub::last_start_steps(0) == 200);

    /* The stub reports a started move as running; the pre-down is over. */
    stub::set_stopped(0, true);
    stub::advance_ms(200);
    homing::poll(s_ctrl, stub::ops(), stub::now_ms());
    /* The Measure is the pre-down less a 5 mm clearance at this steps/mm, and
     * it runs up (up_sign * measure_steps) while the pre-down ran down. */
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Measure);
    const int32_t margin =
        homing_core::steps_for_mm(homing_core::kMeasureMarginMm, 1668861);
    ASSERT(s_ctrl.phase.cfg.measure_steps == 200 - margin);
    /* up_sign is -1 on this wiring (measured): the Measure runs up. */
    ASSERT(homing::upSign(s_ctrl, 0) == -1);
    ASSERT(stub::last_start_steps(0) == -(200 - margin));
    return 0;
}

// 5. The restore state comes from the driver's normal settings; without a
//    driver table nothing is saved and no register write is invented.
static int test_hc_ctrl5_restore_state_from_driver(void) {
    reset();
    stub::set_driver_ready(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_ctrl.phase.restore.saved);
    ASSERT(s_ctrl.phase.restore.run_ma == 300);
    ASSERT(s_ctrl.phase.restore.hold_ma == 150);
    ASSERT(s_ctrl.phase.restore.sgthrs == 90);
    /* The pre-down needs no register write: the current is written when the
     * search starts, after the pre-down move. */
    ASSERT(stub::set_currents_calls() == 0);
    stub::set_stopped(0, true);
    stub::advance_ms(200);
    homing::poll(s_ctrl, stub::ops(), stub::now_ms());
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Measure);
    ASSERT(stub::set_currents_calls() >= 1);
    ASSERT(stub::set_stall_guard_calls() >= 1);

    /* No driver table: no saved settings, and the home still runs. */
    reset(false, false);
    stub::set_driver_ready(0, true);
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(!s_ctrl.phase.restore.saved);
    ASSERT(stub::set_currents_calls() == 0);
    return 0;
}

// 6. cancel() stops the pending queue and leaves the machine able to start a
//    new home; abort() drops the home references without touching the drivers.
static int test_hc_ctrl6_cancel_and_abort(void) {
    reset();
    stub::set_driver_ready(0, true);
    stub::set_stopped(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x03u, &c));
    homing::cancel(s_ctrl, stub::ops());
    ASSERT(s_ctrl.pending_mask == 0);
    /* The stop was issued for the axis that was running. */
    ASSERT(stub::stepper_stop_calls(0) + stub::stepper_stop_now_calls(0) >= 1);

    reset();
    stub::set_driver_ready(0, true);
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    /* Force a home reference so abort() has something to drop. */
    s_ctrl.homed_mask = 0x01;
    homing::abort(s_ctrl);
    ASSERT(homing::homedMask(s_ctrl) == 0);
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(homing::activeAxis(s_ctrl) == 0xFF);
    return 0;
}

// 7. invalidate() drops only the axes it names.
static int test_hc_ctrl7_invalidate_mask(void) {
    reset();
    s_ctrl.homed_mask = 0x0F;
    homing::invalidate(s_ctrl, 0x0Au);
    ASSERT(homing::homedMask(s_ctrl) == 0x05);
    return 0;
}

// 8. The span store is per axis and bounds-checked; 0 is "no measured span".
static int test_hc_ctrl8_span_store(void) {
    reset();
    ASSERT(homing::spanTurns(s_ctrl, 0) == 0);
    ASSERT(homing::setSpanTurns(s_ctrl, 1, 176));
    ASSERT(homing::spanTurns(s_ctrl, 1) == 176);
    ASSERT(!homing::setSpanTurns(s_ctrl, 4, 10));
    return 0;
}

// 9. upSign is the mechanical wiring, not the direction of the last search.
static int test_hc_ctrl9_up_sign_is_wiring(void) {
    reset();
    stub::set_driver_ready(0, true);
    Config c = bench_config();
    c.up_sign = 1;  /* a per-home override must not change the report */
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(homing::upSign(s_ctrl, 0) == -1);
    ASSERT(homing::upSign(s_ctrl, 1) == 1);
    ASSERT(homing::upSign(s_ctrl, 9) == -1);
    return 0;
}

// 10. format_state names the phase and the axis; an idle machine says idle.
static int test_hc_ctrl10_format_state(void) {
    reset();
    char line[256];
    ASSERT(homing::format_state(s_ctrl, line, sizeof(line)) > 0);
    ASSERT(strstr(line, "state=idle") != nullptr);
    ASSERT(strstr(line, "axis=-") != nullptr);

    stub::set_driver_ready(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(homing::format_state(s_ctrl, line, sizeof(line)) > 0);
    ASSERT(strstr(line, "state=search") != nullptr);
    ASSERT(strstr(line, "axis=0") != nullptr);
    return 0;
}

// 11. The trace is cleared with each home and its rows are the samples that
//     were actually read over the BSP.
static int test_hc_ctrl11_trace_rows(void) {
    reset();
    stub::set_driver_ready(0, true);
    stub::set_sg(0, 200);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    /* The trace starts with the Measure: pre-down finished, then one sample
     * per kSgSampleMs of the bounded run. */
    stub::set_stopped(0, true);
    stub::set_now_ms(200);
    homing::poll(s_ctrl, stub::ops(), 200);
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Measure);
    for (uint32_t t = 220; t < 600 && homing::busy(s_ctrl);
         t += homing_core::kSgSampleMs) {
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
    }
    ASSERT(homing::logSamples(s_ctrl) > 0);
    char row[32];
    ASSERT(homing::formatLogRow(s_ctrl, 0, row, sizeof(row)) > 0);
    /* One past the newest entry is not readable. */
    ASSERT(homing::formatLogRow(s_ctrl, homing::logKept(s_ctrl), row,
                                sizeof(row)) == 0);
    homing::logClear(s_ctrl);
    ASSERT(homing::logSamples(s_ctrl) == 0);
    ASSERT(homing::logKept(s_ctrl) == 0);
    return 0;
}

// 12. The log callbacks are the caller's: with room, lines are emitted; with
//     no room, none is, and the search still runs.
static int test_hc_ctrl12_log_room_gates_lines(void) {
    reset(false);
    stub::set_driver_ready(0, true);
    stub::set_sg(0, 200);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_lines == 0);  /* no room: the line is dropped, not blocked on */
    for (uint32_t t = 0; t < 600; t += homing_core::kSgSampleMs) {
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
        if (!homing::busy(s_ctrl)) break;
    }
    ASSERT(s_lines == 0);

    reset(true);
    stub::set_driver_ready(0, true);
    stub::set_sg(0, 200);
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_lines > 0);  /* the start line reached the sink */
    return 0;
}

/* A config that enters Search at once: no pre-down, so no Measure/Retract.
 * speed/accel 2000 gives the 1020 ms acceleration blank. */
Config search_config() {
    Config c = bench_config();
    c.pre_down_steps = 0;
    return c;
}

// 13. A held DIAG level inside the open window is a stop: the first poll past
//     the acceleration blank aborts, with no edge and sg_read returning Ok.
//     The search does not run the rest of the 1200 ms.
static int test_hc_ctrl13_level_inside_window_aborts(void) {
    reset();
    stub::set_driver_ready(0, true);
    stub::set_stopped(0, true);
    stub::set_sg(0, 200);
    Config c = search_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Search);

    uint32_t abort_at = 0;
    for (uint32_t t = 0; t <= 1200; t += 20) {
        if (t == 1020) stub::set_diag_level(0, true);
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
        if (abort_at == 0 && stub::stepper_stop_now_calls(0) > 0) {
            abort_at = t;
            /* The accept stop is the abort; the reference is zeroed. */
            ASSERT(s_ctrl.phase.phase == homing_core::Phase::StopWait);
            ASSERT(stub::position(0) == 0);
        }
    }
    ASSERT(abort_at == 1020);
    ASSERT(stub::stepper_stop_now_calls(0) == 1);
    /* The 1200 ms input did not keep searching to a later accept. */
    ASSERT(s_ctrl.phase.phase != homing_core::Phase::Search);
    return 0;
}

// 14. The same 1200 ms with the level low and no edge keeps searching.
static int test_hc_ctrl14_level_low_keeps_searching(void) {
    reset();
    stub::set_driver_ready(0, true);
    stub::set_stopped(0, true);
    stub::set_sg(0, 200);
    Config c = search_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    for (uint32_t t = 0; t <= 1200; t += 20) {
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
    }
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Search);
    ASSERT(stub::stepper_stop_now_calls(0) == 0);
    ASSERT(homing::busy(s_ctrl));
    return 0;
}

// 15. A level that is high only before the window opens is discarded; the
//     window-open clear is not a new edge, so the search must not abort.
static int test_hc_ctrl15_pre_window_level_discarded(void) {
    reset();
    stub::set_driver_ready(0, true);
    stub::set_stopped(0, true);
    stub::set_sg(0, 200);
    Config c = search_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    for (uint32_t t = 0; t <= 1200; t += 20) {
        stub::set_diag_level(0, t < 1020);
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
    }
    ASSERT(stub::stepper_stop_now_calls(0) == 0);
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Search);
    return 0;
}

/* The commanded travel the search model reaches at `elapsed_ms`. Inverted here
 * with the production `travelAt` so a poll lands exactly on a trace travel. */
static uint32_t time_for_travel(int32_t target, const Config& c, int32_t cap) {
    uint32_t lo = 0, hi = 200000;
    while (lo < hi) {
        const uint32_t mid = lo + (hi - lo) / 2;
        if (homing_core::travelAt(mid, c.speed_hz, c.accel_hz2, cap) >= target) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    return lo;
}

static bool load_travels(const char* path, std::vector<int32_t>* out) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    std::getline(f, line);  // traveled,sg,thr
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t c1 = line.find(',');
        if (c1 == std::string::npos) continue;
        out->push_back((int32_t)std::stol(line.substr(0, c1)));
    }
    return out->size() > 100;
}

// 16. The accept path through the production poll is an ordered sequence:
//     stop-now, set position 0, then the backoff start once restore finishes.
//     No stepper position read while the search move is active, no second
//     abort. The trace supplies the accept travel: the level is raised at the
//     last recorded sample, and the abort position is that sample, not later.
static int test_hc_ctrl16_accept_order_and_backoff(void) {
    reset();
    stub::set_driver_ready(2, true);
    stub::set_stopped(2, true);
    stub::set_sg(2, 200);
    Config c = search_config();
    c.settle_ms = 0;
    c.max_travel_steps = 100000;
    c.backoff_steps = 50;
    c.use_span_cap = false;
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x04u, &c));  // axis 2, up_sign +1

    std::vector<int32_t> travels;
    ASSERT(load_travels("tests/fixtures/homing/repeatability/ax2_run01.csv",
                        &travels));
    const int32_t collapse = travels.back();  // last row: SG 58 at the stop
    for (const int32_t travel : travels) {
        stub::set_diag_level(2, travel >= collapse);
        stub::set_now_ms(time_for_travel(travel, c, c.max_travel_steps));
        homing::poll(s_ctrl, stub::ops(), stub::now_ms());
    }
    // A few polls finish StopWait (restore) and issue the backoff start.
    for (uint32_t i = 0; i < 5; ++i) {
        stub::advance_ms(1);
        homing::poll(s_ctrl, stub::ops(), stub::now_ms());
    }

    ASSERT(homing::lastAcceptPositionSteps(s_ctrl) == collapse);
    ASSERT(stub::stepper_stop_now_calls(2) == 1);
    ASSERT(stub::step_call_count(stub::StepCall::Position) == 0);

    int32_t i_abort = -1, i_set = -1, i_resume = -1, i_start = -1;
    for (uint32_t i = 0; i < stub::step_call_count(); ++i) {
        const stub::StepCallEntry e = stub::step_call_at(i);
        if (e.call == stub::StepCall::StopNow && i_abort < 0) i_abort = (int32_t)i;
        if (e.call == stub::StepCall::SetPosition && e.value == 0)
            i_set = (int32_t)i;
        if (e.call == stub::StepCall::Resume && i_resume < 0)
            i_resume = (int32_t)i;
        if (e.call == stub::StepCall::Start && e.value == -50)
            i_start = (int32_t)i;
        if (e.call == stub::StepCall::Position && i_abort < 0) {
            ASSERT(false);  // position read during the search move
        }
    }
    ASSERT(i_abort >= 0);
    ASSERT(i_set > i_abort);
    ASSERT(i_resume > i_set);
    ASSERT(i_start > i_resume);
    return 0;
}

static int reg1 = add_test("HC1", test_hc_ctrl1_queue_starts_lowest_axis);
static int reg2 = add_test("HC2", test_hc_ctrl2_rejects_busy_or_unready_axis);
static int reg3 = add_test("HC3", test_hc_ctrl3_busy_and_fault_gate);
static int reg4 = add_test("HC4", test_hc_ctrl4_predown_then_measure);
static int reg5 = add_test("HC5", test_hc_ctrl5_restore_state_from_driver);
static int reg6 = add_test("HC6", test_hc_ctrl6_cancel_and_abort);
static int reg7 = add_test("HC7", test_hc_ctrl7_invalidate_mask);
static int reg8 = add_test("HC8", test_hc_ctrl8_span_store);
static int reg9 = add_test("HC9", test_hc_ctrl9_up_sign_is_wiring);
static int reg10 = add_test("HC10", test_hc_ctrl10_format_state);
static int reg11 = add_test("HC11", test_hc_ctrl11_trace_rows);
static int reg12 = add_test("HC12", test_hc_ctrl12_log_room_gates_lines);
static int reg13 = add_test("HC13", test_hc_ctrl13_level_inside_window_aborts);
static int reg14 = add_test("HC14", test_hc_ctrl14_level_low_keeps_searching);
static int reg15 = add_test("HC15", test_hc_ctrl15_pre_window_level_discarded);
static int reg16 = add_test("HC16", test_hc_ctrl16_accept_order_and_backoff);
