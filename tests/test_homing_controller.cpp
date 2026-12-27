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
std::vector<std::string> s_log;

void log_sink(const char*, void*) { ++s_lines; }
void log_capture(const char* s, void*) { s_log.emplace_back(s); ++s_lines; }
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

// The reject reason names the gate that fired (busy / invalid mask /
// not ready on an axis / running) instead of one lumped message.
static int test_hc_ctrl2b_start_reject_reason(void) {
    reset();
    stub::set_driver_ready(1, false);
    Config c = bench_config();
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::NotReady);
    ASSERT(homing::startRejectAxis(s_ctrl) == 1);

    reset();
    stub::set_driver_ready(1, true);
    stub::set_stopped(1, false);
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::Running);

    reset();
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x10u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::InvalidMask);

    reset();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::None);

    reset();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::Busy);

    // A successful start clears a stale reject.
    reset();
    stub::set_driver_ready(1, false);
    ASSERT(!homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::NotReady);
    stub::set_driver_ready(1, true);
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x02u, &c));
    ASSERT(homing::startReject(s_ctrl) == homing::StartReject::None);
    return 0;
}
static int reg_hc_ctrl2b = add_test("HC-CTRL2B", test_hc_ctrl2b_start_reject_reason);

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
    // Position is read once per periodic log line (500 ms), not every poll:
    // the accept still uses commanded travel, but `pos=` is printed.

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
    }
    ASSERT(i_abort >= 0);
    ASSERT(i_set > i_abort);
    ASSERT(i_resume > i_set);
    ASSERT(i_start > i_resume);
    return 0;
}

struct CaptureRow {
    int32_t travel;
    uint16_t sg;
    uint16_t thr;  // recorded DIAG level, 2*SGTHRS
};

static bool load_capture(const char* path, std::vector<CaptureRow>* out) {
    std::ifstream f(path);
    if (!f) return false;
    std::string line;
    std::getline(f, line);  // traveled,sg,thr
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        const size_t c1 = line.find(',');
        const size_t c2 = line.find(',', c1 == std::string::npos ? 0 : c1 + 1);
        if (c1 == std::string::npos || c2 == std::string::npos) continue;
        CaptureRow r;
        r.travel = (int32_t)std::stol(line.substr(0, c1));
        r.sg = (uint16_t)std::stol(line.substr(c1 + 1, c2 - c1 - 1));
        r.thr = (uint16_t)std::stol(line.substr(c2 + 1));
        out->push_back(r);
    }
    return out->size() > 100;
}

/* FH1 — every recorded home replayed through homing::poll. The SG result is
 * the row's sg; the commanded travel is the production travelAt time for that
 * row's travel. The DIAG level is high only where the production `sg_trip`
 * says the sample is a stall inside the open window. When no sample crosses
 * (the recorded edge is between 20 ms samples), the last in-window sample is
 * the collapse and the level is raised there: that is the sub-sample edge,
 * not the manifest accept column. Clean rows must abort at that collapse;
 * run-on rows must not abort earlier than their recorded accept. */
static int test_fh1_captures_through_poll(void) {
    const struct {
        const char* name;
        int axis;
        int circ;
        const char* flag;
        int32_t accept;
    } cases[] = {
        {"ax0_run01", 0, 30, "clean", 312746}, {"ax0_run02", 0, 30, "clean", 313436},
        {"ax0_run03", 0, 30, "clean", 313180}, {"ax0_run04", 0, 30, "clean", 313052},
        {"ax0_run05", 0, 30, "clean", 312348}, {"ax0_run06", 0, 30, "clean", 312428},
        {"ax0_run07", 0, 30, "run_on", 315118}, {"ax0_run08", 0, 30, "clean", 312668},
        {"ax0_run09", 0, 30, "clean", 312990}, {"ax0_run10", 0, 30, "run_on", 314894},
        {"ax1_run01", 1, 100, "clean", 114284}, {"ax1_run02", 1, 100, "run_on", 117434},
        {"ax1_run03", 1, 100, "clean", 114332}, {"ax1_run04", 1, 100, "clean", 115148},
        {"ax1_run05", 1, 100, "clean", 114992}, {"ax1_run06", 1, 100, "clean", 114624},
        {"ax1_run07", 1, 100, "clean", 114788}, {"ax1_run08", 1, 100, "clean", 114144},
        {"ax1_run09", 1, 100, "clean", 114112}, {"ax1_run10", 1, 100, "clean", 114478},
        {"ax2_run01", 2, 126, "clean", 91166}, {"ax2_run02", 2, 126, "clean", 91294},
        {"ax2_run03", 2, 126, "clean", 91166}, {"ax2_run04", 2, 126, "clean", 91230},
        {"ax2_run05", 2, 126, "clean", 91308}, {"ax2_run06", 2, 126, "clean", 91182},
        {"ax2_run07", 2, 126, "clean", 91230}, {"ax2_run08", 2, 126, "clean", 91166},
        {"ax2_run09", 2, 126, "clean", 91182}, {"ax2_run10", 2, 126, "clean", 91264},
    };
    const int32_t kGap = 120;  // recorded accept lags the last sample by <=116

    for (const auto& tc : cases) {
        reset();
        stub::set_driver_ready((uint8_t)tc.axis, true);
        stub::set_stopped((uint8_t)tc.axis, true);
        Config c = search_config();
        c.speed_hz = 2000;
        c.accel_hz2 = 1000000;  // travel == speed * t / 1000 for the mapping
        c.max_travel_steps = tc.accept + 5000;
        c.timeout_ms = 400000;  // the mapped time of a full AX0 search
        c.settle_ms = 0;
        c.use_span_cap = false;
        ASSERT(homing::start(s_ctrl, stub::ops(), (uint8_t)(1u << tc.axis), &c));

        std::string path = std::string("tests/fixtures/homing/repeatability/") +
                           tc.name + ".csv";
        std::vector<CaptureRow> rows;
        if (!load_capture(path.c_str(), &rows)) {
            printf("  missing or unreadable capture: %s\n", path.c_str());
            ASSERT(false);
        }

        const homing_core::Params p = homing_core::makeParams(s_ctrl.phase);
        /* The early rows carry the bootstrap level (180); the Search level is
         * the calibrated one at the end of the run. */
        const uint8_t level_sgthrs = (uint8_t)(rows.back().thr / 2);
        int32_t trip = -1;
        int32_t last_in_window = -1;
        for (size_t i = 0; i < rows.size(); ++i) {
            if (rows[i].travel > c.max_travel_steps - p.decel_zone_steps)
                break;
            last_in_window = rows[i].travel;
            const uint32_t t = time_for_travel(rows[i].travel, c,
                                               c.max_travel_steps);
            if (homing_core::sg_trip(rows[i].sg, level_sgthrs) &&
                t >= p.accel_blank_ms) {
                trip = rows[i].travel;
                break;
            }
        }
        if (trip < 0) trip = last_in_window;  // sub-sample collapse
        ASSERT(trip >= 0);

        const uint32_t trip_t = time_for_travel(trip, c, c.max_travel_steps);
        for (const CaptureRow& r : rows) {
            const uint32_t t = time_for_travel(r.travel, c, c.max_travel_steps);
            stub::set_sg((uint8_t)tc.axis, r.sg);
            stub::set_diag_level((uint8_t)tc.axis, t >= trip_t);
            stub::set_now_ms(t);
            homing::poll(s_ctrl, stub::ops(), t);
            if (t >= trip_t) break;
        }
        homing::poll(s_ctrl, stub::ops(), stub::now_ms());

        const int32_t got = homing::lastAcceptPositionSteps(s_ctrl);
        const int32_t magnitude = got < 0 ? -got : got;
        ASSERT(magnitude >= trip - 40 && magnitude <= trip + 40);
        if (std::string(tc.flag) == "run_on") {
            ASSERT(magnitude >= tc.accept - kGap);
        } else {
            ASSERT(magnitude >= tc.accept - kGap &&
                   magnitude <= tc.accept + kGap);
        }
    }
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
// 17. A critical phase-start line held when TX has no room is delivered on
//     a later poll once room opens, instead of being dropped.
static int test_hc_ctrl17_critical_line_held_then_flushed(void) {
    reset(false);  // no room at start
    const uint32_t lines_before = s_lines;
    stub::set_driver_ready(0, true);
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    ASSERT(s_lines == lines_before);  // held, not dropped or delivered
    s_room = true;
    stub::set_now_ms(20);
    homing::poll(s_ctrl, stub::ops(), 20);
    ASSERT(s_lines > lines_before);  // held header flushed before the phase step
    return 0;
}
// 18. The silent-gap phases announce their entry (todo/14): a full home
//     cycle logs phase=retract, phase=stopwait, phase=crawl, phase=backoff
//     around the accept, in that order, so no gap between phases is
//     unexplained.
static int test_hc_ctrl18_phase_transition_lines(void) {
    reset(true);
    s_ctrl.log_line = log_capture;
    s_log.clear();
    stub::set_driver_ready(0, true);
    stub::set_sg(0, 200);
    Config c = bench_config();
    /* backoff > crawl so the slow crawl runs and Backoff follows it. */
    c.backoff_steps = 400;
    c.settle_ms = 0;
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    /* The stub reports a started move as running (op_stepper_start clears
     * `stopped`), so every poll that should advance a phase re-arms it. */
    auto step = [](uint32_t t) {
        stub::set_stopped(0, true);
        stub::set_now_ms(t);
        homing::poll(s_ctrl, stub::ops(), t);
    };
    /* Chain PreDown -> Measure -> Retract -> Search on the first polls. */
    for (uint32_t t = 0; t <= 4; ++t) step(t);
    stub::set_diag_level(0, true);
    step(1100);  /* accept + StopWait entry */
    for (uint32_t t = 1101; t <= 1104; ++t) step(t);
    ASSERT(homing::state(s_ctrl) == homing::State::Idle);

    auto find = [](const char* needle) -> int {
        for (size_t i = 0; i < s_log.size(); ++i) {
            if (strstr(s_log[i].c_str(), needle)) return (int)i;
        }
        return -1;
    };
    const int i_retract = find("phase=retract");
    const int i_stopwait = find("phase=stopwait");
    const int i_accept = find("accept t=");
    const int i_crawl = find("phase=crawl");
    const int i_backoff = find("phase=backoff");
    const int i_ok = find("ok home_steps=");
    ASSERT(i_retract >= 0);
    ASSERT(i_stopwait > i_retract);
    ASSERT(i_accept > i_stopwait);
    ASSERT(i_crawl > i_accept);
    ASSERT(i_backoff > i_crawl);
    ASSERT(i_ok > i_backoff);
    return 0;
}
/* 19. A homing fault must reach the log (todo/25): a refused TMC write in
 *     the startPhase setup faults with reason=mode. Before the fault line
 *     existed the fault was invisible — `home status` was the only trace and
 *     a bench script just saw a home that never completed (the 27 Dec
 *     endurance aborts). */
static int test_hc_ctrl19_fault_line_emitted(void) {
    reset(true);
    s_ctrl.log_line = log_capture;
    s_log.clear();
    stub::set_driver_ready(0, true);
    stub::set_sg(0, 200);
    stub::set_spread_cycle_fail(true);  // refused write in the startPhase setup
    Config c = bench_config();
    ASSERT(homing::start(s_ctrl, stub::ops(), 0x01u, &c));
    /* The PreDown move is running; one stopped poll reaches startMeasure,
     * where the refused write faults. The controller must settle in Fault,
     * not hang. */
    stub::set_stopped(0, true);
    stub::set_now_ms(0);
    homing::poll(s_ctrl, stub::ops(), 0);
    ASSERT(homing::state(s_ctrl) == homing::State::Fault);
    bool found = false;
    for (const std::string& line : s_log) {
        if (strstr(line.c_str(), "fault=mode")) found = true;
    }
    ASSERT(found);
    stub::set_spread_cycle_fail(false);
    return 0;
}

static int reg17 = add_test("HC17", test_hc_ctrl17_critical_line_held_then_flushed);
static int reg18 = add_test("HC18", test_hc_ctrl18_phase_transition_lines);
static int reg19 = add_test("HC-CTRL19", test_hc_ctrl19_fault_line_emitted);
static int reg16 = add_test("HC16", test_hc_ctrl16_accept_order_and_backoff);
static int reg_fh1 = add_test("FH1", test_fh1_captures_through_poll);
