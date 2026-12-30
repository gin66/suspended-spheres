#include "span_world.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "homing_core.h"
#include "span_measure.h"

namespace span_world {

namespace {

struct AxisState {
    int32_t cmd = 0;       // stepper counter production reads and zeroes
    int32_t shaft = 0;     // own step count; set_position never writes this
    int32_t shaft_lo = 0;
    int32_t shaft_hi = 0;
    uint32_t sg_free_n = 0;
    uint32_t sg_stall_n = 0;
    bool press_open = false;
    int press_side = 0;
    int32_t press_shaft0 = 0;
    int32_t pressed = 0;
    int32_t track = 0;     // weight on [0, stroke/2]: 0 top, stroke/2 bottom
    int wrap = 1;          // +1 pays thread out on positive steps, -1 negative
    bool moving = false;
    bool fast = false;     // the active move is a non-homing stepper move
    int32_t total = 0;     // signed steps of the active move
    int32_t prev_traveled = 0;
    int32_t drop_at_move = 0;
    uint32_t start_ms = 0;
    uint32_t speed_hz = 2000;
    uint32_t accel_hz2 = 2000;
    bool stalled = false;     // pushing into the upper stop right now
    bool was_stalled = false;
    bool diag_latch = false;
    bool diag_sticky = false;
    uint32_t regs[128] = {};  // register shadow; 0 reads => no driver fault
};

AxisState s_axes[4];
Config s_cfg;
uint32_t s_now = 0;
MoveRecord s_fast[64];
int s_fast_n = 0;
SlamRecord s_slams[64];
int s_slams_n = 0;
Contact s_contacts[32];
int s_contacts_n = 0;
Press s_press[32];
int s_press_n = 0;
Report s_report;
int s_bootloader = 0;
bool s_debug = false;

homing::Controller s_ctrl;
homing_trace::Entry s_trace[homing::kSgLogSize];
char s_log[16][256];
int s_log_n = 0;

// ---- homing controller callbacks ---------------------------------------

void log_sink(const char* text, void*) {
    const int slot = s_log_n % 16;
    snprintf(s_log[slot], sizeof(s_log[slot]), "%s", text);
    ++s_log_n;
    if (s_debug) fputs(text, stdout);
}

bool log_room_true(void*) { return true; }

bool driver_config_fn(void*, uint8_t, homing_core::RestoreState* out) {
    out->saved = true;
    out->run_ma = 300;
    out->hold_ma = 300;
    out->sgthrs = 90;
    out->tcoolthrs = 0xfffff;
    return true;
}

int32_t steps_per_mm_fn(void*, uint8_t) { return s_cfg.steps_per_mm_q16; }

// ---- fly_bsp::Ops -------------------------------------------------------

bool diag_pending_op(void*, uint8_t axis) {
    return s_axes[axis].diag_latch;
}

bool diag_take_op(void*, uint8_t axis) {
    AxisState& a = s_axes[axis];
    const bool v = a.diag_latch;
    a.diag_latch = false;
    if (v) a.diag_sticky = true;
    return v;
}

bool diag_sticky_op(void*, uint8_t axis) { return s_axes[axis].diag_sticky; }

void diag_clear_op(void*, uint8_t axis) {
    s_axes[axis].diag_latch = false;
    s_axes[axis].diag_sticky = false;
}

bool diag_level_op(void*, uint8_t axis) { return s_axes[axis].stalled; }

fly_bsp::SgRead sg_read_op(void*, uint8_t axis, bool, uint16_t* sg) {
    const bool stall = s_axes[axis].stalled;
    *sg = stall ? s_cfg.sg_stall : s_cfg.sg_free;
    if (stall) {
        ++s_axes[axis].sg_stall_n;
    } else {
        ++s_axes[axis].sg_free_n;
    }
    return fly_bsp::SgRead::Ok;
}

bool reg_write_op(void*, uint8_t axis, uint8_t reg, uint32_t value) {
    if (reg < 128) s_axes[axis].regs[reg] = value;
    return true;
}

bool reg_read_op(void*, uint8_t axis, uint8_t reg, uint32_t* value) {
    if (reg >= 128) return false;
    *value = s_axes[axis].regs[reg];
    return true;
}

bool set_stall_guard_op(void*, uint8_t, uint8_t) { return true; }
bool set_tcoolthrs_op(void*, uint8_t, uint32_t) { return true; }
bool set_currents_op(void*, uint8_t, uint16_t, uint16_t) { return true; }
bool set_spread_cycle_op(void*, uint8_t, bool) { return true; }

void close_press(AxisState& a) {
    if (!a.press_open) return;
    if (s_press_n < 32) {
        s_press[s_press_n++] = Press{a.fast, a.press_side, a.press_shaft0,
                                     a.pressed, a.shaft};
    }
    if (s_debug) {
        printf("span_world: press %s side=%d shaft=%d pressed=%d "
               "shaft_end=%d\n",
               a.fast ? "fast" : "home", a.press_side, a.press_shaft0,
               a.pressed, a.shaft);
    }
    a.press_open = false;
    a.pressed = 0;
}

bool start_move(AxisState& a, int32_t steps) {
    close_press(a);
    a.moving = true;
    a.total = steps;
    a.prev_traveled = 0;
    a.drop_at_move = a.track;
    a.start_ms = s_now;
    a.stalled = false;
    if (s_debug) {
        printf("span_world: %s move steps=%d shaft=%d weight=%d hz=%u\n",
               a.fast ? "fast" : "home", steps, a.shaft, a.track, a.speed_hz);
    }
    return true;
}

bool stepper_start_op(void*, uint8_t axis, int32_t steps) {
    s_axes[axis].fast = false;
    return start_move(s_axes[axis], steps);
}

void stepper_stop_op(void*, uint8_t axis) {
    close_press(s_axes[axis]);
    s_axes[axis].moving = false;
    s_axes[axis].stalled = false;
}

void stepper_stop_now_op(void*, uint8_t axis) { stepper_stop_op(nullptr, axis); }

void stepper_resume_op(void*, uint8_t) {}

// Integrate one signed step delta of the weight on the thread model; updates
// `track` and `wrap` in place and returns the steps turned into the upper
// endstop (slip while the ball is against it). The bottom turnaround is not a
// stop: any rotation from it winds the thread back up and flips the wrap. At
// the top, motion in the winding direction presses into the endstop.
int32_t integrate_track(int32_t& track, int32_t& wrap, int32_t bottom,
                        int32_t delta) {
    if (delta == 0) return 0;
    const int dir = delta < 0 ? -1 : 1;
    const int32_t mag = delta < 0 ? -delta : delta;
    if (track >= bottom) {
        // Fully unwound: any rotation winds back up. After the move the
        // opposite direction pays out.
        int32_t next = bottom - mag;
        int32_t over = 0;
        if (next < 0) {
            over = -next;
            next = 0;
        }
        track = next;
        wrap = -dir;
        return over;
    }
    if (dir == wrap) {
        // Paying out: the weight descends to the bottom; the turnaround
        // flips the wrap and any remainder winds back up.
        const int32_t room = bottom - track;
        if (mag <= room) {
            track += mag;
            return 0;
        }
        const int32_t rest = mag - room;
        if (rest <= bottom) {
            track = bottom - rest;
            wrap = -dir;
            return 0;
        }
        track = 0;
        wrap = -dir;
        return rest - bottom;
    }
    // Winding up: the weight rises to the top; past it the motor drives the
    // ball into the endstop and the extra steps slip. The wrap is unchanged.
    if (mag <= track) {
        track -= mag;
        return 0;
    }
    const int32_t over = mag - track;
    track = 0;
    return over;
}

void stepper_set_position_op(void*, uint8_t axis, int32_t position) {
    // Production rebases the counter it reads. The shaft is the motor.
    s_axes[axis].cmd = position;
}

bool stepper_stopped_op(void*, uint8_t axis) { return !s_axes[axis].moving; }

bool stepper_enable_op(void*, uint8_t, bool) { return true; }

int32_t stepper_position_op(void*, uint8_t axis) { return s_axes[axis].cmd; }

bool stepper_configure_op(void*, uint8_t axis, uint32_t speed_hz,
                          uint32_t accel_hz2) {
    s_axes[axis].speed_hz = speed_hz;
    s_axes[axis].accel_hz2 = accel_hz2;
    return true;
}

bool driver_ready_op(void*, uint8_t) { return true; }

void drivers_enable_op(void*, bool) {}

void bootloader_reset_op(void*) { ++s_bootloader; }

uint32_t now_op(void*) { return s_now; }

const fly_bsp::Ops& fly_ops() {
    static const fly_bsp::Ops s_ops = {
        /* ctx */ nullptr,
        diag_pending_op,
        diag_take_op,
        diag_sticky_op,
        diag_clear_op,
        diag_level_op,
        sg_read_op,
        reg_write_op,
        reg_read_op,
        set_stall_guard_op,
        set_tcoolthrs_op,
        set_currents_op,
        set_spread_cycle_op,
        stepper_start_op,
        stepper_stop_op,
        stepper_stop_now_op,
        stepper_resume_op,
        stepper_set_position_op,
        stepper_stopped_op,
        stepper_enable_op,
        stepper_position_op,
        stepper_configure_op,
        driver_ready_op,
        drivers_enable_op,
        bootloader_reset_op,
        now_op,
    };
    return s_ops;
}

// Place the weight on the thread for a shaft position: the triangle of the
// two meetings of the upper endstop, with the wrap of that leg. A start below
// the midpoint pays out on positive steps; a start above it pays out on
// negative steps. Exactly at an endstop meeting the wrap names the winding
// direction that presses into it.
void place_weight(AxisState& a, int32_t pos) {
    const int32_t bottom = s_cfg.stroke / 2;
    if (pos < 0) {
        a.track = 0;
        a.wrap = 1;
    } else if (pos <= bottom) {
        a.track = pos;
        a.wrap = 1;
    } else if (pos <= s_cfg.stroke) {
        a.track = s_cfg.stroke - pos;
        a.wrap = -1;
    } else {
        a.track = 0;
        a.wrap = -1;
    }
}

// ---- span_measure_bsp::Ops bridge (mirrors the rp2040 platform) ---------

uint32_t sp_now() { return s_now; }

uint16_t sp_micro(uint8_t) { return s_cfg.microsteps; }

bool sp_ready(uint8_t) { return true; }

bool sp_valid(uint8_t) { return true; }

bool sp_running(uint8_t axis) { return s_axes[axis].moving; }

void sp_stop(uint8_t axis) { stepper_stop_op(nullptr, axis); }

bool sp_move(uint8_t axis, int32_t steps) {
    AxisState& a = s_axes[axis];
    // Where the move ends on the thread, integrated to the end: the weight
    // range stays [0, stroke/2]; endstop contact lives in the Press records.
    int32_t end_track = a.track;
    int32_t end_wrap = a.wrap;
    integrate_track(end_track, end_wrap, s_cfg.stroke / 2, steps);
    if (s_fast_n < 64) {
        s_fast[s_fast_n++] =
            MoveRecord{static_cast<int>(axis), steps, a.track, end_track};
    }
    a.fast = true;
    return start_move(a, steps);
}

void sp_set_speed(uint8_t axis, uint32_t hz) { s_axes[axis].speed_hz = hz; }

void sp_set_accel(uint8_t axis, uint32_t hz2) {
    s_axes[axis].accel_hz2 = hz2;
}

bool sp_faulted() { return homing::faulted(s_ctrl); }

bool sp_busy() { return homing::busy(s_ctrl); }

void sp_cancel() { homing::cancel(s_ctrl, fly_ops()); }

bool sp_start(uint8_t axis, const homing_core::Config& cfg) {
    return homing::start(s_ctrl, fly_ops(), span_measure::axisMask(axis), &cfg);
}

int32_t sp_last_accept() {
    return homing::lastAcceptPositionSteps(s_ctrl);
}

span_measure_bsp::HomingDefaults sp_defaults(uint8_t axis) {
    span_measure_bsp::HomingDefaults d;
    d.backoff_steps = homing::defaultBackoffSteps(s_ctrl, axis);
    d.pre_down_steps = homing::defaultPreDownSteps(s_ctrl, axis);
    d.speed_hz = homing::defaults(s_ctrl).speed_hz;
    d.accel_hz2 = homing::defaults(s_ctrl).accel_hz2;
    const homing::Config& hc = homing::defaults(s_ctrl);
    d.fast_speed_mm_s = hc.fast_speed_mm_s;
    d.fast_accel_mm_s2 = hc.fast_accel_mm_s2;
    d.steps_per_mm_q16 = s_cfg.steps_per_mm_q16;
    d.microsteps = s_cfg.microsteps;
    d.settle_ms = span_measure::kSettleMs;
    return d;
}

bool sp_set_span(uint8_t axis, uint16_t turns) {
    return homing::setSpanTurns(s_ctrl, axis, turns);
}

void sp_report(uint8_t axis, uint8_t status, uint16_t turns_x100,
               int32_t accept_steps) {
    s_report.count++;
    s_report.axis = axis;
    s_report.status = status;
    s_report.turns_x100 = turns_x100;
    s_report.accept_steps = accept_steps;
    if (s_debug) {
        printf("span_world: report axis=%d status=%d turns_x100=%u accept=%ld "
               "fast_moves=%d slams=%d\n",
               static_cast<int>(axis), static_cast<int>(status),
               static_cast<unsigned>(turns_x100),
               static_cast<long>(accept_steps), s_fast_n, s_slams_n);
    }
}

}  // namespace

const fly_bsp::Ops& ops() { return fly_ops(); }

const span_measure_bsp::Ops& span_ops() {
    static const span_measure_bsp::Ops s_ops = {
        sp_now,
        sp_micro,
        sp_ready,
        sp_valid,
        sp_running,
        sp_stop,
        sp_move,
        sp_set_speed,
        sp_set_accel,
        sp_faulted,
        sp_busy,
        sp_cancel,
        sp_start,
        sp_last_accept,
        sp_defaults,
        sp_set_span,
        sp_report,
    };
    return s_ops;
}

void reset(const Config& cfg) {
    s_cfg = cfg;
    s_now = 0;
    s_fast_n = 0;
    s_slams_n = 0;
    s_contacts_n = 0;
    s_press_n = 0;
    s_report = Report{};
    s_bootloader = 0;
    s_log_n = 0;
    s_debug = getenv("SPAN_WORLD_DEBUG") != nullptr;
    for (int i = 0; i < 4; ++i) {
        s_axes[i] = AxisState{};
        s_axes[i].cmd = cfg.start_pos;
        s_axes[i].shaft = cfg.start_pos;
        s_axes[i].shaft_lo = cfg.start_pos;
        s_axes[i].shaft_hi = cfg.start_pos;
        place_weight(s_axes[i], cfg.start_pos);
    }
    // Bench defaults, as the firmware configures them: 2000 Hz search,
    // derived 50 mm pre-down / 60 mm backoff / 40 mm settle at 10 steps/mm.
    homing::Config defaults;
    homing::init(s_ctrl, defaults, s_trace);
    s_ctrl.log_line = &log_sink;
    s_ctrl.log_ctx = nullptr;
    s_ctrl.log_room = &log_room_true;
    s_ctrl.driver_config = &driver_config_fn;
    s_ctrl.steps_per_mm_q16 = &steps_per_mm_fn;
}

uint32_t now_ms() { return s_now; }

void tick(uint32_t dt_ms) {
    s_now += dt_ms;
    for (int i = 0; i < 4; ++i) {
        AxisState& a = s_axes[i];
        a.was_stalled = a.stalled;
        if (!a.moving) {
            a.stalled = false;
            continue;
        }
        const uint32_t elapsed = s_now - a.start_ms;
        const int32_t dir = a.total < 0 ? -1 : 1;
        const int32_t cap = a.total < 0 ? -a.total : a.total;
        const int32_t traveled =
            homing_core::travelAt(elapsed, a.speed_hz, a.accel_hz2, cap);
        // travelAt returns a positive distance; re-apply the commanded move's
        // direction here, or every move integrates as a down-move and the world
        // cannot represent an up-move (the double-home depends on direction).
        const int32_t delta = dir * (traveled - a.prev_traveled);
        a.prev_traveled = traveled;
        a.cmd += delta;
        a.shaft += delta;
        if (a.shaft < a.shaft_lo) a.shaft_lo = a.shaft;
        if (a.shaft > a.shaft_hi) a.shaft_hi = a.shaft;
        // The weight rides the thread: paying out lowers it, winding raises
        // it, the bottom turnaround flips the wrap, and only motion in the
        // winding direction at the top turns into the endstop.
        const int32_t over =
            integrate_track(a.track, a.wrap, s_cfg.stroke / 2, delta);
        a.stalled = over > 0;
        if (over > 0) {
            if (!a.press_open) {
                a.press_open = true;
                a.press_side = dir;
                a.press_shaft0 = a.shaft - dir * over;
                a.pressed = 0;
                a.diag_latch = true;
                if (s_contacts_n < 32) {
                    s_contacts[s_contacts_n++] =
                        Contact{a.fast, traveled, a.total, dir, a.speed_hz};
                }
                if (a.fast && s_slams_n < 64) {
                    s_slams[s_slams_n++] =
                        SlamRecord{i, a.total, a.drop_at_move, dir};
                }
            }
            a.pressed += over;
        }
        if (traveled >= cap) {
            close_press(a);
            a.moving = false;
            a.stalled = false;
        }
    }
}

void place(int axis, int32_t pos) {
    AxisState& a = s_axes[axis];
    close_press(a);
    a.moving = false;
    a.stalled = false;
    a.was_stalled = false;
    a.diag_latch = false;
    a.diag_sticky = false;
    a.shaft = pos;
    a.cmd = pos;
    a.shaft_lo = pos;
    a.shaft_hi = pos;
    place_weight(a, pos);
    a.sg_free_n = 0;
    a.sg_stall_n = 0;
}

bool command(int axis, int32_t steps) {
    s_axes[axis].fast = false;
    return start_move(s_axes[axis], steps);
}

bool moving(int axis) { return s_axes[axis].moving; }

int32_t track_pos(int axis) { return s_axes[axis].track; }

int wrap_pos(int axis) { return s_axes[axis].wrap; }

int32_t shaft_pos(int axis) { return s_axes[axis].shaft; }

int32_t shaft_min(int axis) { return s_axes[axis].shaft_lo; }

int32_t shaft_max(int axis) { return s_axes[axis].shaft_hi; }

int32_t cmd_pos(int axis) { return s_axes[axis].cmd; }

uint16_t sg_now(int axis) {
    return s_axes[axis].stalled ? s_cfg.sg_stall : s_cfg.sg_free;
}

uint32_t sg_free_reads(int axis) { return s_axes[axis].sg_free_n; }

uint32_t sg_stall_reads(int axis) { return s_axes[axis].sg_stall_n; }

bool axis_stalled(int axis) { return s_axes[axis].stalled; }

int fast_move_count() { return s_fast_n; }

const MoveRecord& fast_move_at(int i) { return s_fast[i]; }

int slam_count() { return s_slams_n; }

const SlamRecord& slam_at(int i) { return s_slams[i]; }

int contact_count() { return s_contacts_n; }

const Contact& contact_at(int i) { return s_contacts[i]; }

int press_count() { return s_press_n; }

const Press& press_at(int i) { return s_press[i]; }

const Report& report() { return s_report; }

int bootloader_requests() { return s_bootloader; }

void set_debug(bool on) { s_debug = on; }

homing::Controller& ctrl() { return s_ctrl; }

}  // namespace span_world