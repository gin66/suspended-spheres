/* test_fly_iterate.cpp — one Fly loop iteration above the BSP, and its order.
 *
 * The production `fly_loop::iterate` is called with the host BSP stub and a
 * Runtime of fakes. The module state (playback, sine, span, homing) is the
 * real lib state over its PC BSP; the TMC facts are deterministic fakes so a
 * DIAG/supply condition is an input, not a side effect of another test.
 * Each test names one order claim from doc/todo/hostgate-08. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "homing.h"
#include "motion_core.h"
#include "playback.h"
#include "playback_bsp_pc.h"
#include "show_core/show_core.h"
#include "sine.h"
#include "sine_bsp_pc.h"
#include "span_measure.h"
#include "span_measure_bsp_pc.h"
#include "test_list.h"

namespace {

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;

uint32_t s_service_calls;
uint32_t s_console_calls;
uint32_t s_stats_calls;
uint32_t s_send_calls;
uint8_t s_diag_mask;
uint8_t s_diag_level_mask;
uint8_t s_supply_mask;
uint32_t s_thermal_sample_calls;
uint8_t s_thermal_last_mask;
uint8_t s_thermal_ot;
uint8_t s_thermal_otpw;
uint8_t s_thermal_fault;
uint8_t s_thermal_fresh;
uint8_t s_last_status[8];
bool s_status_seen;
bool s_motion_lock;
uint32_t s_tmc_poll_calls;
uint32_t s_tmc_begin_calls;
uint8_t s_tmc_begin_result = 0x0F;
bool s_reinit_request;
int s_board_id = -1;

constexpr uint32_t kMaxFrames = 4;
fly_loop::RawFrame s_frames[kMaxFrames];
uint32_t s_frame_count;
uint32_t s_frame_at;

void service_can(void*) { ++s_service_calls; }
bool next_frame(void*, fly_loop::RawFrame* out) {
    if (s_frame_at >= s_frame_count) return false;
    *out = s_frames[s_frame_at++];
    return true;
}
int board_id(void*) { return s_board_id; }
bool take_reidentify(void*) { return false; }
bool s_owns_field = true;
bool owns_motion_field(void*, int) { return s_owns_field; }
void axis_input(void*, uint8_t, fly_loop::AxisInput* out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = 1668861;
    out->current_steps = 0;
}
bool send_can(void*, int id, const uint8_t* data, uint8_t dlc) {
    ++s_send_calls;
    if (mc_id_type(id) == MC_TYPE_STATUS && dlc >= 8) {
        for (int i = 0; i < 8; ++i) s_last_status[i] = data[i];
        s_status_seen = true;
    }
    return true;
}
const mc_geometry_t* geometry(void*) {
    static mc_geometry_t g = {};
    return &g;
}
void poll_console(void*) { ++s_console_calls; }
bool take_reinit(void*) { return s_reinit_request; }
uint8_t take_diag(void*) { return s_diag_mask; }
uint8_t diag_level(void*) { return s_diag_level_mask; }
uint8_t thermal_sample(void*, uint8_t mask, uint8_t* ot, uint8_t* otpw,
                       uint8_t* fault) {
    ++s_thermal_sample_calls;
    s_thermal_last_mask = mask;
    *ot = s_thermal_ot;
    *otpw = s_thermal_otpw;
    *fault = s_thermal_fault;
    return s_thermal_fresh;
}
uint32_t s_status_poll_calls;
uint8_t s_status_poll_last;
void status_poll(void*, uint8_t axis) {
    ++s_status_poll_calls;
    s_status_poll_last = axis;
}
void set_motion_lock(void*, bool locked) { s_motion_lock = locked; }
uint8_t supply_lost(void*) { return s_supply_mask; }
void tmc_poll(void*, uint32_t) { ++s_tmc_poll_calls; }
uint8_t tmc_begin(void*) {
    ++s_tmc_begin_calls;
    return s_tmc_begin_result;
}
int mcu_temp(void*) { return 25; }
void log_line(void*, const char*) {}
bool console_stats(void*) {
    ++s_stats_calls;
    return true;
}

const fly_loop::Runtime kRuntime = {
    nullptr,        service_can,   next_frame,     board_id,
    send_can,       geometry,      take_reidentify, owns_motion_field,
    axis_input,     poll_console,  take_reinit,    take_diag,
    supply_lost,    tmc_poll,      tmc_begin,      mcu_temp,
    log_line,       console_stats,
    diag_level,     thermal_sample, status_poll,   set_motion_lock,
};

mc_segment_t zero_seg() {
    mc_segment_t s = {};
    return s;
}

void make_playback_active() {
    playback_fake::reset();
    playback::begin();
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);
    mc_sync_t sync = {};
    sync.t_us_low = 100000;
    sync.dt_us = 2000;
    sync.n = 1;
    playback_fake::now_us = 100000 - SHOW_SYNC_LEAD_US;
    playback::on_sync(sync);
    for (int axis = 0; axis < 4; ++axis) {
        playback::on_motion(axis, 0, zero_seg());
    }
    playback_fake::now_us = 100000;
    playback::poll();  // activate the timeline
}

void make_sine_active() {
    sine_fake::reset();
    /* FR-MOT-017: sine needs a stored range to run. */
    sine_fake::span = 10;
    sine::start(1, 10, 2000, 80, 1);
}

void make_span_busy() {
    span_fake::reset();
    span_measure::start(2, 10);
}

void reset(uint32_t now_ms) {
    stub::reset();
    stub::set_now_ms(now_ms);
    homing::init(s_ctrl, homing::Config{}, s_trace);
    /* motion_core keeps span/floor across mc_core_reset() (persistence
     * semantics); a host scenario must clear them explicitly or a previous
     * test's geometry leaks into the next one. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_set_axis_span_um(i, 0);
        mc_set_axis_floor_um(i, 0);
    }
    playback::stop();
    sine::stop();
    span_measure::cancel();
    s_service_calls = 0;
    s_console_calls = 0;
    s_stats_calls = 0;
    s_send_calls = 0;
    s_diag_mask = 0;
    s_diag_level_mask = 0;
    s_supply_mask = 0;
    s_thermal_sample_calls = 0;
    s_thermal_last_mask = 0;
    s_thermal_ot = 0;
    s_thermal_otpw = 0;
    s_thermal_fresh = 0x0F;
    s_status_seen = false;
    s_motion_lock = false;
    s_status_poll_calls = 0;
    s_status_poll_last = 0xFF;
    s_tmc_poll_calls = 0;
    s_tmc_begin_calls = 0;
    s_tmc_begin_result = 0x0F;
    s_reinit_request = false;
    s_board_id = -1;
    s_owns_field = true;
    s_frame_count = 0;
    s_frame_at = 0;
}

/* A homing search that is busy but not moving the stub: it starts PreDown and
 * the first poll with a stopped stepper advances it to Measure. */
bool start_homing_busy() {
    homing::Config hc;
    hc.pre_down_steps = 200;
    hc.use_span_cap = false;
    hc.max_travel_steps = 100000;
    if (!homing::start(s_ctrl, stub::ops(), 0x01u, &hc)) return false;
    /* The finite pre-down has run out: the next poll may leave PreDown. */
    stub::set_stopped(0, true);
    return s_ctrl.phase.phase == homing_core::Phase::PreDown;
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
    ASSERT(s_tmc_poll_calls == 0);
    return 0;
}

// IT2: an idle iteration returns the idle pace and reaches the periodic CAN
// statistics hook, which the old loop printed once a second.
static int test_it2_idle_iteration(void) {
    reset(1000);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s.next_report_ms = 0;  // due

    const uint32_t pace =
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(pace == 1000);
    ASSERT(s_service_calls == 1);
    ASSERT(s_console_calls == 1);
    ASSERT(s_stats_calls == 1);
    ASSERT(s.next_report_ms == 2000);
    ASSERT(stub::reset_calls() == 0);
    ASSERT(s_tmc_poll_calls == 1);
    return 0;
}

// IT3: a DIAG latch while homing is idle aborts the running axis and stops
// playback, sine, and span before their poll effects run.
static int test_it3_diag_idle_stops_generators(void) {
    reset(1000);
    make_playback_active();
    make_sine_active();
    make_span_busy();
    ASSERT(playback::active());
    ASSERT(sine::active());
    ASSERT(span_measure::busy());

    stub::set_stopped(0, false);  // the axis is running
    s_diag_mask = 0x01;
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(stub::stepper_stop_calls(0) == 1);      // decelerating stop
    ASSERT(stub::stepper_stop_now_calls(0) == 0);
    ASSERT(!playback::active());
    ASSERT(!sine::active());
    ASSERT(!span_measure::busy());
    ASSERT(s.node_state == MC_STATUS_FAULT);
    return 0;
}

// IT4: a DIAG latch while homing is busy does not abort, and homing::poll
// still runs (PreDown -> Measure on the stopped-stepper poll).
static int test_it4_diag_busy_still_homes(void) {
    reset(1000);
    ASSERT(start_homing_busy());
    s_diag_mask = 0x01;
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(stub::stepper_stop_now_calls(0) == 0);
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::Search);
    return 0;
}

// IT5: tmc poll is skipped for the whole search and runs on an idle
// iteration.
static int test_it5_tmc_poll_only_when_idle(void) {
    reset(1000);
    ASSERT(start_homing_busy());
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s_tmc_poll_calls == 0);

    homing::abort(s_ctrl);
    stub::set_now_ms(2000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s_tmc_poll_calls == 1);
    return 0;
}

// IT6: supply loss disables the axes, clears ready and reports wait-driver;
// the next idle iteration retries bring-up; a moving axis does not.
static int test_it6_supply_loss_and_retry(void) {
    reset(1000);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s_supply_mask = 0xFF;
    s_tmc_begin_result = 0;  // the supply is still absent: bring-up fails

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(stub::last_drivers_enable_value() == false);
    ASSERT(s.tmc_ready == 0);
    ASSERT(s.node_state == MC_STATUS_WAIT_DRIVER);

    s_supply_mask = 0;
    s_tmc_begin_result = fly_loop::kTmcAll;
    stub::set_now_ms(2000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s.tmc_ready == fly_loop::kTmcAll);
    ASSERT(s.node_state == MC_STATUS_IDLE);

    reset(3000);
    fly_loop::AppState moving;
    moving.tmc_ready = 0;
    s_supply_mask = 0xFF;
    stub::set_stopped(0, false);  // one axis still moving
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, moving);
    ASSERT(s_tmc_begin_calls == 0);
    return 0;
}

// The VM-loss guard must not disable axes while homing owns them: the
// round-robin DRV_STATUS read can fail transiently during a
// search or the crawl back-down, and disabling mid-home drops it. Same
// exemption as TmcPoll / the DIAG guard.
static int test_it6b_supply_loss_ignored_during_homing(void) {
    reset(1000);
    ASSERT(start_homing_busy());
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    const uint32_t enable_calls_before = stub::drivers_enable_calls();
    s_supply_mask = 0xFF;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(homing::busy(s_ctrl));
    // No drivers_enable(false) was issued for the supply indication.
    ASSERT(stub::drivers_enable_calls() == enable_calls_before);

    // Once homing is over, the same indication disables as before.
    homing::abort(s_ctrl);
    stub::set_now_ms(2000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(stub::last_drivers_enable_value() == false);
    return 0;
}
static int reg_it6b = add_test("IT6B", test_it6b_supply_loss_ignored_during_homing);

// IT7: bootloader_pending returns after the bootloader step: no homing poll,
// no playback poll, no TMC poll.
static int test_it7_bootloader_order(void) {
    reset(1000);
    ASSERT(start_homing_busy());
    make_playback_active();
    const int timed_before = playback_fake::timed_calls;
    fly_loop::AppState s;
    s.bootloader_pending = true;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(stub::reset_calls() == 1);
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::PreDown);
    ASSERT(playback_fake::timed_calls == timed_before);
    ASSERT(s_tmc_poll_calls == 0);
    return 0;
}

// IT8: reinit aborts homing, stops and disables the axes, then begins the
// drivers; the node state is idle only when every axis answered.
static int test_it8_reinit_order_and_state(void) {
    reset(1000);
    ASSERT(start_homing_busy());
    s_reinit_request = true;
    s_tmc_begin_result = fly_loop::kTmcAll;
    fly_loop::AppState s;
    s.tmc_ready = 0;
    s.node_state = MC_STATUS_HOMING;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(!homing::busy(s_ctrl));
    for (uint8_t a = 0; a < fly_bsp::kAxisCount; ++a) {
        ASSERT(stub::stepper_stop_calls(a) == 1);
    }
    ASSERT(stub::last_drivers_enable_value() == false);
    ASSERT(s_tmc_begin_calls == 1);
    ASSERT(s.node_state == MC_STATUS_IDLE);

    reset(2000);
    ASSERT(start_homing_busy());
    s_reinit_request = true;
    s_tmc_begin_result = 0x07;  // one axis missing
    fly_loop::AppState partial;
    partial.tmc_ready = 0;
    partial.node_state = MC_STATUS_HOMING;
    partial.tmc_retry.next_ms = 5000;  // no second begin in this iteration
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, partial);
    ASSERT(partial.node_state == MC_STATUS_WAIT_DRIVER);
    return 0;
}

// IT9: board id below zero resets the heartbeat timers and sends nothing.
static int test_it9_unidentified_resets_beats(void) {
    reset(1000);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s.status_beat.board_id = 7;
    s.status_beat.next_ms = 123;
    s.status_beat.last_state = MC_STATUS_IDLE;
    s.health_beat.board_id = 7;
    s.position_beat.board_id = 7;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(s.status_beat.board_id == -1);
    ASSERT(s.status_beat.next_ms == 0);
    ASSERT(s.status_beat.last_state == 0xFF);
    ASSERT(s.health_beat.board_id == -1);
    ASSERT(s.position_beat.board_id == -1);
    ASSERT(s_send_calls == 0);
    return 0;
}

// IT10: the pace is 250 us while playback or sine is active, otherwise 1 ms.
static int test_it10_pace(void) {
    reset(1000);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s.next_report_ms = 5000;

    make_sine_active();
    ASSERT(fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s) == 250);

    sine::stop();
    ASSERT(!sine::active());
    ASSERT(fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s) == 1000);

    make_playback_active();
    ASSERT(playback::active());
    ASSERT(fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s) == 250);
    return 0;
}

namespace {

void push_home(uint8_t mask) {
    fly_loop::RawFrame f;
    f.id = (uint16_t)mc_id_make(s_board_id, MC_TYPE_HOME);
    f.dlc = 8;
    mc_home_t h = {};
    h.axis_mask = mask;
    h.mode = MC_HOME_MODE_NORMAL;
    h.max_turns = 100;
    h.backoff_mm = 10;
    mc_pack_home_ex(&h, f.data);
    if (s_frame_count < kMaxFrames) s_frames[s_frame_count++] = f;
}

void push_motion(int field) {
    fly_loop::RawFrame f;
    f.id = (uint16_t)mc_id_motion(field, 0);
    f.dlc = 8;
    mc_segment_t seg = {};
    mc_pack_frame(0, &seg, f.data);
    if (s_frame_count < kMaxFrames) s_frames[s_frame_count++] = f;
}

void push_command(uint8_t action, uint8_t mask, uint16_t distance_mm = 0,
                  uint16_t speed_mm_s = 0) {
    fly_loop::RawFrame f;
    f.id = (uint16_t)mc_id_make(s_board_id, MC_TYPE_COMMAND);
    f.dlc = 8;
    mc_command_t c = {};
    c.action = action;
    c.axis_mask = mask;
    c.distance_mm = distance_mm;
    c.speed_mm_s = speed_mm_s;
    mc_pack_command(&c, f.data);
    if (s_frame_count < kMaxFrames) s_frames[s_frame_count++] = f;
}

}  // namespace

// FT1: one HOME frame starts homing with the plan's axis mask; a second HOME
// in the same iteration, while homing is busy, starts no second axis.
static int test_ft1_home_starts_and_second_is_rejected(void) {
    reset(1000);
    s_board_id = 1;
    push_home(0x01);
    push_home(0x02);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(homing::busy(s_ctrl));
    ASSERT(homing::activeAxis(s_ctrl) == 0);
    ASSERT(stub::stepper_start_calls(0) == 1);
    ASSERT(stub::stepper_start_calls(1) == 0);
    return 0;
}

// FT2: a STOP frame cancels span and homing, stops playback and sine, and
// stops the axes.
static int test_ft2_stop_frame(void) {
    reset(1000);
    s_board_id = 1;
    make_playback_active();
    make_sine_active();
    make_span_busy();
    ASSERT(start_homing_busy());
    push_command(MC_CMD_STOP, MC_AXIS_MASK_ALL);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(!playback::active());
    ASSERT(!sine::active());
    ASSERT(!span_measure::busy());
    ASSERT(s_ctrl.phase.phase == homing_core::Phase::CancelWait);
    ASSERT(stub::stepper_stop_calls(0) >= 1);
    return 0;
}

// FT3: MOTOR_DISABLE disables the mask (through the BSP) without homing.
// The mask is honoured per axis: a single-axis disable (the ALIGN MOTORS
// DISENGAGE command) frees exactly that axis for hand-turning while the
// other axes of the board stay energised — no enable call may touch an
// axis outside the mask.
static int test_ft3_motor_disable(void) {
    reset(1000);
    s_board_id = 1;
    push_command(MC_CMD_MOTOR_DISABLE, 0x02);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(stub::stepper_enable_calls(1) == 1);
    ASSERT(stub::stepper_last_enable(1) == false);
    for (uint8_t axis = 0; axis < fly_bsp::kAxisCount; ++axis) {
        if (axis == 1) continue;
        ASSERT(stub::stepper_enable_calls(axis) == 0);
    }
    ASSERT(!homing::busy(s_ctrl));
    return 0;
}

// FT4: ENTER_BOOTLOADER sets the pending flag and does not home.
static int test_ft4_enter_bootloader(void) {
    reset(1000);
    s_board_id = 1;
    push_command(MC_CMD_ENTER_BOOTLOADER, 0);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(s.bootloader_pending);
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(stub::stepper_start_calls(0) == 0);
    return 0;
}

// FT5: a motion frame for a field this board does not own produces no
// stepper start and is not buffered by playback.
static int test_ft5_foreign_motion_field(void) {
    reset(1000);
    s_board_id = 1;
    s_owns_field = false;
    playback::begin();
    push_motion(7);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(playback::buffer_depth() == 0);
    ASSERT(stub::stepper_start_calls(0) == 0);
    ASSERT(stub::stepper_start_calls(1) == 0);
    return 0;
}

// FT6: MOTOR_ENABLE never enables an unready driver; a ready driver is
// enabled. The interlock is the lib call, not the adapter.
static int test_ft6_motor_enable_interlock(void) {
    reset(1000);
    s_board_id = 1;
    stub::set_driver_ready(1, false);
    stub::set_driver_ready(2, true);
    push_command(MC_CMD_MOTOR_ENABLE, 0x06);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;

    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);

    ASSERT(stub::stepper_enable_calls(1) == 0);
    ASSERT(stub::stepper_enable_calls(2) == 1);
    ASSERT(stub::stepper_last_enable(2));
    return 0;
}

// FT7: a jog and a move-to enable the driver output of the axes
// they move. begin() disables every output at boot; HOME, HOME x2 and sine
// auto-enable, so the manual single-motor command must auto-enable too —
// otherwise the counter counts and the ball hangs (the silent no-op).
// The enable never fires for an unready driver.
static int test_ft7_jog_moveto_enable(void) {
    reset(1000);
    s_board_id = 1;

    /* UP on axis 1 of a fresh boot: enable axis 1, then start it. */
    push_command(MC_CMD_UP, 0x02);
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(stub::stepper_enable_calls(1) == 1);
    ASSERT(stub::stepper_last_enable(1));
    ASSERT(stub::stepper_start_calls(1) == 1);
    ASSERT(stub::stepper_enable_calls(0) == 0);  /* only the masked axis */

    /* MOVE_TO on homed axis 2: enable axis 2, then start it. The homing
     * accept sets the home bit; the scenario starts homed. */
    s_ctrl.homed_mask |= (uint8_t)(1u << 2);
    push_command(MC_CMD_MOVE_TO, 0x04, 50, 0);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(stub::stepper_enable_calls(2) == 1);
    ASSERT(stub::stepper_last_enable(2));
    ASSERT(stub::stepper_start_calls(2) == 1);

    /* Interlock: an unready driver is never enabled by the jog path. */
    reset(2000);
    s_board_id = 1;
    stub::set_driver_ready(1, false);
    push_command(MC_CMD_UP, 0x02);
    fly_loop::AppState s2;
    s2.tmc_ready = fly_loop::kTmcAll;
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s2);
    ASSERT(stub::stepper_enable_calls(1) == 0);
    return 0;
}

// IT8: a DIAG held for 1 s samples DRV_STATUS, trips the whole board, reports
// the thermal fault flag, and drops later commands until power cycle.
static int test_it8_thermal_emergency(void) {
    reset(1000);
    s_board_id = 1;
    s_diag_level_mask = 0x01;
    s_thermal_ot = 0x01;   // OT on the DIAG axis -> thermal
    fly_loop::AppState s;
    s.tmc_ready = fly_loop::kTmcAll;
    s.next_report_ms = 5000;

    stub::set_now_ms(1000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s_thermal_sample_calls == 0);

    stub::set_now_ms(2000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s_thermal_sample_calls == 1);
    ASSERT(s_thermal_last_mask == 0x01);

    stub::set_stopped(0, false);  // still moving when the trip latches
    stub::set_now_ms(2001);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s.loop_state.thermal.latched);
    ASSERT(s.loop_state.thermal.kind == fly_precaution::ThermalKind::Thermal);
    ASSERT(s.node_state == MC_STATUS_FAULT);
    for (uint8_t a = 0; a < 4; ++a) {
        ASSERT(stub::stepper_stop_calls(a) == 1);      // decelerating stop
        ASSERT(stub::stepper_stop_now_calls(a) == 0);  // no force stop
    }
    ASSERT(stub::drivers_enable_calls() == 0);         // not while moving
    for (uint8_t a = 0; a < 4; ++a) {
        ASSERT(stub::stepper_stop_now_calls(a) == 0);  // not even to clear
    }
    ASSERT(s_status_seen);
    ASSERT((s_last_status[1] & MC_STATUS_FAULT_THERMAL) != 0);

    /* Standstill reached: only now raise ENN. Enabling/disabling is the whole
     * action; no force stop is issued. */
    stub::set_stopped(0, true);
    stub::set_now_ms(2500);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(stub::drivers_enable_calls() == 1);
    ASSERT(!stub::last_drivers_enable_value());
    ASSERT(s_motion_lock);  // console motion commands are now refused
    for (uint8_t a = 0; a < 4; ++a) {
        ASSERT(stub::stepper_stop_now_calls(a) == 0);
    }
    ASSERT(s.loop_state.thermal.drivers_disabled);

    /* Later commands, a home and a motion frame are drained and ignored;
     * a re-init request cannot run either. */
    push_command(MC_CMD_MOTOR_ENABLE, 0x02);
    push_home(0x01);
    push_motion(0);
    s_reinit_request = true;
    stub::set_now_ms(3000);
    fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    ASSERT(s_frame_at == s_frame_count);
    ASSERT(stub::stepper_enable_calls(1) == 0);
    ASSERT(stub::stepper_start_calls(0) == 0);
    ASSERT(!homing::busy(s_ctrl));
    ASSERT(!playback::active());
    ASSERT(s_tmc_begin_calls == 0);
    ASSERT(s.node_state == MC_STATUS_FAULT);
    return 0;
}

static int reg_it1 = add_test("IT1 bootloader iteration", test_it1_bootloader_iteration);
static int reg_it2 = add_test("IT2 idle iteration", test_it2_idle_iteration);
static int reg_it3 = add_test("IT3 diag idle stops generators", test_it3_diag_idle_stops_generators);
static int reg_it4 = add_test("IT4 diag busy still homes", test_it4_diag_busy_still_homes);
static int reg_it5 = add_test("IT5 tmc poll only when idle", test_it5_tmc_poll_only_when_idle);
static int reg_it6 = add_test("IT6 supply loss and retry", test_it6_supply_loss_and_retry);
static int reg_it7 = add_test("IT7 bootloader order", test_it7_bootloader_order);
static int reg_it8 = add_test("IT8 reinit order and state", test_it8_reinit_order_and_state);
static int reg_it9 = add_test("IT9 unidentified resets beats", test_it9_unidentified_resets_beats);
static int reg_it10 = add_test("IT10 pace", test_it10_pace);
static int reg_it11 = add_test("IT11 thermal emergency", test_it8_thermal_emergency);
static int reg_ft1 = add_test("FT1 home frame starts", test_ft1_home_starts_and_second_is_rejected);
static int reg_ft2 = add_test("FT2 stop frame", test_ft2_stop_frame);
static int reg_ft3 = add_test("FT3 motor disable", test_ft3_motor_disable);
static int reg_ft4 = add_test("FT4 enter bootloader", test_ft4_enter_bootloader);
static int reg_ft5 = add_test("FT5 foreign motion field", test_ft5_foreign_motion_field);
static int reg_ft6 = add_test("FT6 motor enable interlock", test_ft6_motor_enable_interlock);
static int reg_ft7 = add_test("FT7 jog/move-to enable", test_ft7_jog_moveto_enable);
