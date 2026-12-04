#include "fly_bsp_stub.h"

#include "tmc_regs.h"

namespace stub {
namespace {

constexpr uint8_t kAxes = fly_bsp::kAxisCount;
constexpr uint8_t kIfcnt = 0x02;
constexpr uint8_t kSgResult = 0x41;

struct Axis {
    uint32_t regs[256];
    uint16_t sg_constant;
    uint16_t sg_queue[16];
    uint8_t sg_head;
    uint8_t sg_count;
    bool latch;
    bool sticky;
    bool level;          /* the live DIAG pin level; set through set_diag_level */
    bool arm_during;
    bool fail_pending;
    uint8_t fail_reg;
    bool corrupt_pending;
    uint8_t corrupt_reg;
    uint32_t corrupt_value;
    bool stopped;
    int32_t pos;
    bool ready;
    uint32_t read_calls;
    uint32_t write_calls;
    uint32_t start_calls;
    uint32_t stop_calls;
    uint32_t stop_now_calls;
    uint32_t resume_calls;
    uint32_t enable_calls;
    bool last_enable;
    int32_t last_steps;
    uint32_t speed_hz;
    uint32_t accel_hz2;
};

Axis s_axis[kAxes];
uint32_t s_now_ms;
uint32_t s_read_fault_every;
uint32_t s_read_index;
uint32_t s_write_fault_every;
bool s_fail_write_reg_set;
uint8_t s_fail_write_axis;
uint8_t s_fail_write_reg;
uint32_t s_write_index;
bool s_drop_pending;
bool s_corrupt_write_pending;
uint32_t s_corrupt_write_mask;
uint32_t s_total_writes;
uint32_t s_enable_calls;
bool s_last_enable;
bool s_saw_disabled;
uint32_t s_reset_calls;
bool s_reset_saw_disabled;
// TMC op instrumentation
uint32_t s_set_sg_calls, s_set_tcoolthrs_calls, s_set_currents_calls, s_set_sc_calls;
uint32_t s_op_seq, s_set_sg_seq, s_set_tcoolthrs_seq, s_set_currents_seq, s_set_sc_seq;
bool s_set_sg_fail, s_set_tcoolthrs_fail, s_set_currents_fail, s_set_sc_fail;
uint32_t s_set_sg_fail_first, s_set_currents_fail_first;

// Ordered stepper-call record (see fly_bsp_stub.h).
constexpr uint32_t kStepCalls = 1024;
StepCallEntry s_step_calls[kStepCalls];
uint32_t s_step_call_n;

void record_step(StepCall call, int32_t value) {
    if (s_step_call_n < kStepCalls) {
        s_step_calls[s_step_call_n++] = StepCallEntry{call, value};
    }
}

bool take_read_fault(uint8_t axis, uint8_t reg) {
    Axis& a = s_axis[axis];
    if (a.fail_pending && a.fail_reg == reg) {
        a.fail_pending = false;
        return true;
    }
    ++s_read_index;
    return s_read_fault_every != 0 &&
           (s_read_index % s_read_fault_every) == 0;
}

bool take_read_corrupt(uint8_t axis, uint8_t reg, uint32_t* value) {
    Axis& a = s_axis[axis];
    if (a.corrupt_pending && a.corrupt_reg == reg) {
        a.corrupt_pending = false;
        *value = a.corrupt_value;
        return true;
    }
    return false;
}

uint16_t scripted_sg(uint8_t axis) {
    Axis& a = s_axis[axis];
    if (a.sg_count == 0) {
        return a.sg_constant;
    }
    const uint16_t value = a.sg_queue[a.sg_head];
    a.sg_head = (uint8_t)((a.sg_head + 1u) % 16u);
    --a.sg_count;
    return value;
}

bool op_diag_pending(void*, uint8_t axis) {
    return s_axis[axis].latch;
}

bool op_diag_take(void*, uint8_t axis) {
    Axis& a = s_axis[axis];
    if (!a.latch) {
        return false;
    }
    a.latch = false;
    a.sticky = true;
    return true;
}

bool op_diag_sticky(void*, uint8_t axis) {
    return s_axis[axis].sticky;
}

void op_diag_clear(void*, uint8_t axis) {
    s_axis[axis].latch = false;
    s_axis[axis].sticky = false;
}

bool op_diag_level(void*, uint8_t axis) {
    return s_axis[axis].level;
}

fly_bsp::SgRead op_sg_read(void*, uint8_t axis, bool stop_on_diag,
                           uint16_t* sg) {
    Axis& a = s_axis[axis];
    if (a.arm_during) {
        a.arm_during = false;
        a.latch = true;
        if (stop_on_diag) {
            return fly_bsp::SgRead::DiagAbort;
        }
    }
    if (stop_on_diag && a.latch) {
        return fly_bsp::SgRead::DiagAbort;
    }
    if (take_read_fault(axis, kSgResult)) {
        return fly_bsp::SgRead::ReadFail;
    }
    uint32_t corrupted = 0;
    if (take_read_corrupt(axis, kSgResult, &corrupted)) {
        *sg = (uint16_t)(corrupted & 0x3FFu);
        return fly_bsp::SgRead::Ok;
    }
    *sg = scripted_sg(axis);
    a.regs[kSgResult] = *sg;
    return fly_bsp::SgRead::Ok;
}

bool op_reg_write(void*, uint8_t axis, uint8_t reg, uint32_t value) {
    Axis& a = s_axis[axis];
    ++a.write_calls;
    ++s_total_writes;
    ++s_write_index;
    if (s_drop_pending) {
        s_drop_pending = false;
        return false;
    }
    if (s_corrupt_write_pending) {
        s_corrupt_write_pending = false;
        a.regs[reg] = value ^ s_corrupt_write_mask;
        a.regs[kIfcnt] = (a.regs[kIfcnt] + 1u) & 0xFFu;
        return true;
    }
    if (s_fail_write_reg_set && axis == s_fail_write_axis &&
        reg == s_fail_write_reg) {
        return false;
    }
    if (s_write_fault_every != 0 &&
        (s_write_index % s_write_fault_every) == 0) {
        return false;
    }
    a.regs[reg] = value;
    a.regs[kIfcnt] = (a.regs[kIfcnt] + 1u) & 0xFFu;
    return true;
}

bool op_reg_read(void*, uint8_t axis, uint8_t reg, uint32_t* value) {
    Axis& a = s_axis[axis];
    ++a.read_calls;
    if (take_read_fault(axis, reg)) {
        return false;
    }
    uint32_t corrupted = 0;
    if (take_read_corrupt(axis, reg, &corrupted)) {
        *value = corrupted;
        return true;
    }
    *value = a.regs[reg];
    return true;
}

// TMC2209 ops: one verified write each via tmc_regs; shadow only on success.
bool op_set_stall_guard(void* ctx, uint8_t axis, uint8_t sgthrs) {
    ++s_set_sg_calls; s_set_sg_seq = ++s_op_seq;
    if (s_set_sg_fail || s_set_sg_calls <= s_set_sg_fail_first) return false;
    fly_bsp::Ops o = ops();
    o.ctx = ctx;
    return tmc_regs::write_verified(o, axis, 0x40, sgthrs);  // kSgthrs
}

bool op_set_tcoolthrs(void* ctx, uint8_t axis, uint32_t value) {
    ++s_set_tcoolthrs_calls; s_set_tcoolthrs_seq = ++s_op_seq;
    if (s_set_tcoolthrs_fail) return false;
    fly_bsp::Ops o = ops();
    o.ctx = ctx;
    value &= 0xFFFFFu;
    return tmc_regs::write_verified(o, axis, 0x14, value);  // kTcoolthrs
}

bool op_set_currents(void* ctx, uint8_t axis, uint16_t run_ma,
                     uint16_t hold_ma) {
    ++s_set_currents_calls; s_set_currents_seq = ++s_op_seq;
    if (s_set_currents_fail || s_set_currents_calls <= s_set_currents_fail_first) return false;
    fly_bsp::Ops o = ops();
    o.ctx = ctx;
    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(run_ma, &vsense, &irun);
    const uint32_t ihold = tmc_regs::iholdFor(irun, run_ma, hold_ma);
    const uint32_t ihold_irun =
        (ihold & 0x1Fu) | ((irun & 0x1Fu) << 8) | (1u << 16);
    return tmc_regs::write_verified(o, axis, 0x10, ihold_irun);  // kIholdIrun
}

bool op_set_spread_cycle(void* ctx, uint8_t axis, bool enable) {
    ++s_set_sc_calls; s_set_sc_seq = ++s_op_seq;
    if (s_set_sc_fail) return false;
    fly_bsp::Ops o = ops();
    o.ctx = ctx;
    const uint32_t gconf = tmc_regs::initGconf(enable);
    uint32_t readback = 0;
    return tmc_regs::write_gconf(o, axis, gconf, &readback) ==
           tmc_regs::ConfigResult::Ok;
}

bool op_stepper_start(void*, uint8_t axis, int32_t steps) {
    s_axis[axis].start_calls++;
    s_axis[axis].last_steps = steps;
    s_axis[axis].stopped = false;
    record_step(StepCall::Start, steps);
    return true;
}

void op_stepper_stop(void*, uint8_t axis) {
    s_axis[axis].stop_calls++;
    record_step(StepCall::Stop, 0);
}

void op_stepper_stop_now(void*, uint8_t axis) {
    s_axis[axis].stop_now_calls++;
    s_axis[axis].stopped = true;
    record_step(StepCall::StopNow, 0);
}

void op_stepper_resume_commands(void*, uint8_t axis) {
    s_axis[axis].resume_calls++;
    record_step(StepCall::Resume, 0);
}

void op_stepper_set_position(void*, uint8_t axis, int32_t position) {
    s_axis[axis].pos = position;
    record_step(StepCall::SetPosition, position);
}

bool op_stepper_stopped(void*, uint8_t axis) {
    return s_axis[axis].stopped;
}

bool op_stepper_enable(void*, uint8_t axis, bool enable) {
    s_axis[axis].enable_calls++;
    s_axis[axis].last_enable = enable;
    return enable;
}

int32_t op_stepper_position(void*, uint8_t axis) {
    record_step(StepCall::Position, s_axis[axis].pos);
    return s_axis[axis].pos;
}

bool op_stepper_configure(void*, uint8_t axis, uint32_t speed_hz,
                          uint32_t accel_hz2) {
    s_axis[axis].speed_hz = speed_hz;
    s_axis[axis].accel_hz2 = accel_hz2;
    return true;
}

bool op_driver_ready(void*, uint8_t axis) {
    return s_axis[axis].ready;
}

void op_drivers_enable(void*, bool enable) {
    ++s_enable_calls;
    s_last_enable = enable;
    if (!enable) {
        s_saw_disabled = true;
    }
}

void op_request_bootloader_reset(void*) {
    ++s_reset_calls;
    s_reset_saw_disabled = s_saw_disabled;
}

uint32_t op_now_ms(void*) {
    return s_now_ms;
}

}  // namespace

void reset() {
    for (uint8_t axis = 0; axis < kAxes; ++axis) {
        Axis& a = s_axis[axis];
        for (uint32_t i = 0; i < 256; ++i) {
            a.regs[i] = 0;
        }
        a.sg_constant = 0;
        a.sg_head = 0;
        a.sg_count = 0;
        a.latch = false;
        a.sticky = false;
        a.level = false;
        a.arm_during = false;
        a.fail_pending = false;
        a.fail_reg = 0;
        a.corrupt_pending = false;
        a.corrupt_reg = 0;
        a.corrupt_value = 0;
        a.stopped = true;
        a.pos = 0;
        a.ready = true;
        a.read_calls = 0;
        a.write_calls = 0;
        a.start_calls = 0;
        a.stop_calls = 0;
        a.stop_now_calls = 0;
        a.resume_calls = 0;
        a.enable_calls = 0;
        a.last_enable = false;
        a.last_steps = 0;
        a.speed_hz = 0;
        a.accel_hz2 = 0;
    }
    s_now_ms = 0;
    s_read_fault_every = 0;
    s_read_index = 0;
    s_write_fault_every = 0;
    s_fail_write_reg_set = false;
    s_fail_write_axis = 0;
    s_fail_write_reg = 0;
    s_write_index = 0;
    s_drop_pending = false;
    s_corrupt_write_pending = false;
    s_corrupt_write_mask = 0;
    s_total_writes = 0;
    s_enable_calls = 0;
    s_last_enable = false;
    s_saw_disabled = false;
    s_reset_calls = 0;
    s_reset_saw_disabled = false;
    s_set_sg_calls=s_set_tcoolthrs_calls=s_set_currents_calls=s_set_sc_calls=0;
    s_op_seq=s_set_sg_seq=s_set_tcoolthrs_seq=s_set_currents_seq=s_set_sc_seq=0;
    s_set_sg_fail=s_set_tcoolthrs_fail=s_set_currents_fail=s_set_sc_fail=false;
    s_set_sg_fail_first=s_set_currents_fail_first=0;
    s_step_call_n = 0;
}

// The one instance. `ctx` points at this module's private data; nothing in
// fly_bsp.h names it (doc/todo/hostgate-03).
const fly_bsp::Ops& ops() {
    static const fly_bsp::Ops o = [] {
        fly_bsp::Ops o = {};
        o.ctx = nullptr;
        o.diag_pending = op_diag_pending;
        o.diag_take = op_diag_take;
        o.diag_sticky = op_diag_sticky;
        o.diag_clear = op_diag_clear;
        o.diag_level = op_diag_level;
        o.sg_read = op_sg_read;
        o.reg_write = op_reg_write;
        o.reg_read = op_reg_read;
        o.set_stall_guard = op_set_stall_guard;
        o.set_tcoolthrs = op_set_tcoolthrs;
        o.set_currents = op_set_currents;
        o.set_spread_cycle = op_set_spread_cycle;
        o.stepper_start = op_stepper_start;
        o.stepper_stop = op_stepper_stop;
        o.stepper_stop_now = op_stepper_stop_now;
        o.stepper_resume_commands = op_stepper_resume_commands;
        o.stepper_set_position = op_stepper_set_position;
        o.stepper_stopped = op_stepper_stopped;
        o.stepper_enable = op_stepper_enable;
        o.stepper_position = op_stepper_position;
        o.stepper_configure = op_stepper_configure;
        o.driver_ready = op_driver_ready;
        o.drivers_enable = op_drivers_enable;
        o.request_bootloader_reset = op_request_bootloader_reset;
        o.now_ms = op_now_ms;
        return o;
    }();
    return o;
}

void set_now_ms(uint32_t now_ms) { s_now_ms = now_ms; }
void advance_ms(uint32_t delta) { s_now_ms += delta; }
uint32_t now_ms() { return s_now_ms; }

void diag_edge(uint8_t axis) { s_axis[axis].latch = true; }

void arm_diag_during_sg_read(uint8_t axis) {
    s_axis[axis].arm_during = true;
}

bool diag_latch(uint8_t axis) { return s_axis[axis].latch; }

void set_diag_level(uint8_t axis, bool level) { s_axis[axis].level = level; }

void set_sg(uint8_t axis, uint16_t value) {
    Axis& a = s_axis[axis];
    a.sg_constant = value;
    a.sg_head = 0;
    a.sg_count = 0;
}

void push_sg(uint8_t axis, uint16_t value) {
    Axis& a = s_axis[axis];
    const uint8_t at = (uint8_t)((a.sg_head + a.sg_count) % 16u);
    a.sg_queue[at] = value;
    ++a.sg_count;
}

uint32_t reg(uint8_t axis, uint8_t address) {
    return s_axis[axis].regs[address];
}

void set_reg(uint8_t axis, uint8_t address, uint32_t value) {
    s_axis[axis].regs[address] = value;
}

void set_read_fault_every(uint32_t every) { s_read_fault_every = every; }

void fail_next_read(uint8_t axis, uint8_t address) {
    s_axis[axis].fail_pending = true;
    s_axis[axis].fail_reg = address;
}

void corrupt_next_read(uint8_t axis, uint8_t address, uint32_t value) {
    s_axis[axis].corrupt_pending = true;
    s_axis[axis].corrupt_reg = address;
    s_axis[axis].corrupt_value = value;
}

void set_write_fault_every(uint32_t every) { s_write_fault_every = every; }
void set_write_fail_register(uint8_t axis, uint8_t reg) {
    s_fail_write_reg_set = true;
    s_fail_write_axis = axis;
    s_fail_write_reg = reg;
}

void drop_next_write() { s_drop_pending = true; }

void corrupt_next_write(uint32_t xor_mask) {
    s_corrupt_write_pending = true;
    s_corrupt_write_mask = xor_mask;
}

uint32_t reg_read_calls(uint8_t axis) { return s_axis[axis].read_calls; }
uint32_t reg_write_calls(uint8_t axis) { return s_axis[axis].write_calls; }
uint32_t total_reg_writes() { return s_total_writes; }

uint32_t drivers_enable_calls() { return s_enable_calls; }
bool last_drivers_enable_value() { return s_last_enable; }
uint32_t reset_calls() { return s_reset_calls; }
bool reset_saw_disabled() { return s_reset_saw_disabled; }

void set_stopped(uint8_t axis, bool stopped) {
    s_axis[axis].stopped = stopped;
}
void set_position(uint8_t axis, int32_t position) {
    s_axis[axis].pos = position;
}
void set_driver_ready(uint8_t axis, bool ready) {
    s_axis[axis].ready = ready;
}
int32_t position(uint8_t axis) { return s_axis[axis].pos; }

uint32_t stepper_start_calls(uint8_t axis) {
    return s_axis[axis].start_calls;
}
uint32_t stepper_stop_calls(uint8_t axis) {
    return s_axis[axis].stop_calls;
}
uint32_t stepper_stop_now_calls(uint8_t axis) {
    return s_axis[axis].stop_now_calls;
}
uint32_t stepper_resume_calls(uint8_t axis) {
    return s_axis[axis].resume_calls;
}
uint32_t stepper_enable_calls(uint8_t axis) {
    return s_axis[axis].enable_calls;
}
bool stepper_last_enable(uint8_t axis) { return s_axis[axis].last_enable; }
int32_t last_start_steps(uint8_t axis) {
    return s_axis[axis].last_steps;
}

void clear_step_calls() { s_step_call_n = 0; }

uint32_t step_call_count() { return s_step_call_n; }

StepCallEntry step_call_at(uint32_t index) {
    return index < s_step_call_n ? s_step_calls[index]
                                 : StepCallEntry{StepCall::Stop, 0};
}

uint32_t step_call_count(StepCall what) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < s_step_call_n; ++i) {
        if (s_step_calls[i].call == what) ++n;
    }
    return n;
}


uint32_t set_stall_guard_calls() { return s_set_sg_calls; }
uint32_t set_tcoolthrs_calls() { return s_set_tcoolthrs_calls; }
uint32_t set_currents_calls() { return s_set_currents_calls; }
uint32_t set_spread_cycle_calls() { return s_set_sc_calls; }
uint32_t set_stall_guard_seq() { return s_set_sg_seq; }
uint32_t set_tcoolthrs_seq() { return s_set_tcoolthrs_seq; }
uint32_t set_currents_seq() { return s_set_currents_seq; }
uint32_t set_spread_cycle_seq() { return s_set_sc_seq; }
void set_stall_guard_fail(bool f) { s_set_sg_fail = f; }
void set_tcoolthrs_fail(bool f) { s_set_tcoolthrs_fail = f; }
void set_currents_fail(bool f) { s_set_currents_fail = f; }
void set_spread_cycle_fail(bool f) { s_set_sc_fail = f; }
void set_stall_guard_fail_first(uint32_t n) { s_set_sg_fail_first = n; }
void set_currents_fail_first(uint32_t n) { s_set_currents_fail_first = n; }

}  // namespace stub