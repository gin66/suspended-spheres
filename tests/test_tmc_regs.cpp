/* test_tmc_regs.cpp — register formulas and the one verified-write path,
 * plus the §3 BSP stub fault model. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "test_list.h"
#include "tmc_regs.h"

using tmc_regs::ConfigResult;

static int test_formulas(void) {
    ASSERT(tmc_regs::csFor(300, false) == 4);
    ASSERT(tmc_regs::csFor(300, true) == 8);
    ASSERT(tmc_regs::csFor(0, false) == 0);
    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(300, &vsense, &irun);
    ASSERT(vsense && irun == 8);
    tmc_regs::currentScale(2000, &vsense, &irun);
    ASSERT(!vsense && irun == 31);
    ASSERT(tmc_regs::iholdFor(8, 300, 300) == 8);
    ASSERT(tmc_regs::iholdFor(31, 300, 800) == 31);
    ASSERT(tmc_regs::iholdFor(9, 0, 300) == 0);
    ASSERT(tmc_regs::iholdIrunValue(8, 8) == ((8u << 8) | 8u | (1u << 16)));
    ASSERT(tmc_regs::iholdIrunValue(0x3F, 0x3F) ==
           (0x1Fu | (0x1Fu << 8) | (1u << 16)));
    ASSERT(tmc_regs::mresFor(256) == 0);
    ASSERT(tmc_regs::mresFor(128) == 1);
    ASSERT(tmc_regs::mresFor(64) == 2);
    ASSERT(tmc_regs::mresFor(32) == 3);
    ASSERT(tmc_regs::mresFor(16) == 4);
    ASSERT(tmc_regs::mresFor(8) == 5);
    ASSERT(tmc_regs::mresFor(4) == 6);
    ASSERT(tmc_regs::mresFor(2) == 7);
    ASSERT(tmc_regs::mresFor(3) == 0xFF);
    const uint32_t chop_lo = tmc_regs::chopconfValue(false);
    const uint32_t chop_hi = tmc_regs::chopconfValue(true);
    ASSERT((chop_lo & (1u << 17)) == 0);
    ASSERT((chop_hi & (1u << 17)) != 0);
    ASSERT((chop_lo & 0xFu) == tmc_regs::kChopconfToff);
    ASSERT((chop_lo & (0xFu << 24)) == (tmc_regs::kChopconfMres << 24));
    ASSERT(tmc_regs::initGconf(true) ==
           (tmc_regs::kInitGconf | (1u << 2)));
    ASSERT(tmc_regs::initGconf(false) == tmc_regs::kInitGconf);
    ASSERT(tmc_regs::gconfSpreadCycle(1u << 2));
    ASSERT(!tmc_regs::gconfSpreadCycle(0));
    ASSERT(tmc_regs::gconfSafetyBits(tmc_regs::kInitGconf));
    ASSERT(!tmc_regs::gconfSafetyBits(tmc_regs::kInitGconf | 1u));
    ASSERT(!tmc_regs::gconfSafetyBits(tmc_regs::kInitGconf & ~(1u << 6)));
    ASSERT(tmc_regs::gconfMatches(0x1C4, 0x1C4));
    ASSERT(!tmc_regs::gconfMatches(0x1C0, 0x1C4));
    return 0;
}

static int test_stall_armed(void) {
    const uint32_t moving_stealth = (1u << 30);
    ASSERT(tmc_regs::stallArmed(moving_stealth, 90, 400, 500));
    ASSERT(!tmc_regs::stallArmed(moving_stealth | (1u << 31), 90, 400, 500));
    ASSERT(!tmc_regs::stallArmed(0, 90, 400, 500));
    ASSERT(!tmc_regs::stallArmed(moving_stealth, 0, 400, 500));
    ASSERT(!tmc_regs::stallArmed(moving_stealth, 90, 501, 500));
    return 0;
}

static int test_write_verified_ok(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    ASSERT(tmc_regs::write_verified(ops, 1, tmc_regs::kIholdIrun, 0x1234));
    ASSERT(stub::reg(1, tmc_regs::kIholdIrun) == 0x1234);
    ASSERT(stub::reg(1, tmc_regs::kIfcnt) == 1);
    ASSERT(stub::reg_write_calls(1) == 1);
    return 0;
}

static int test_write_verified_dropped(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_write_fault_every(1);
    ASSERT(!tmc_regs::write_verified(ops, 2, tmc_regs::kSgthrs, 90));
    ASSERT(stub::reg(2, tmc_regs::kIfcnt) == 0);
    ASSERT(stub::reg_write_calls(2) == 3);
    return 0;
}

static int test_write_verified_read_fails(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_read_fault_every(2);
    ASSERT(!tmc_regs::write_verified(ops, 3, tmc_regs::kSgthrs, 90));
    ASSERT(stub::reg_write_calls(3) == 3);
    return 0;
}

static int test_write_verified_before_read_fails(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::fail_next_read(0, tmc_regs::kIfcnt);
    ASSERT(tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, 90));
    ASSERT(stub::reg_write_calls(0) == 2);
    ASSERT(stub::reg(0, tmc_regs::kIfcnt) == 2);
    return 0;
}

static int test_write_verified_delta_not_one(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::drop_next_write();
    ASSERT(tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, 90));
    ASSERT(stub::reg_write_calls(0) == 2);
    ASSERT(stub::reg(0, tmc_regs::kIfcnt) == 1);
    return 0;
}

static int test_write_gconf_ok(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    const uint32_t want = tmc_regs::initGconf(true);
    uint32_t readback = 0;
    ASSERT(tmc_regs::write_gconf(ops, 1, want, &readback) ==
           ConfigResult::Ok);
    ASSERT(readback == want);
    ASSERT(stub::reg(1, tmc_regs::kGconf) == want);
    ASSERT(tmc_regs::write_gconf(ops, 1, want) == ConfigResult::Ok);
    return 0;
}

static int test_write_gconf_write_failed(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_write_fault_every(1);
    ASSERT(tmc_regs::write_gconf(ops, 1, tmc_regs::initGconf(true)) ==
           ConfigResult::WriteFailed);
    ASSERT(stub::reg_write_calls(1) == 3);
    return 0;
}

static int test_write_gconf_read_failed(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::fail_next_read(1, tmc_regs::kGconf);
    ASSERT(tmc_regs::write_gconf(ops, 1, tmc_regs::initGconf(true)) ==
           ConfigResult::ReadFailed);
    ASSERT(stub::reg_write_calls(1) == 1);
    return 0;
}

static int test_write_gconf_mismatch(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    const uint32_t want = tmc_regs::initGconf(true);
    stub::corrupt_next_write(1u << 2);
    ASSERT(tmc_regs::write_gconf(ops, 0, want) == ConfigResult::Mismatch);
    ASSERT(stub::reg(0, tmc_regs::kGconf) != want);
    ASSERT(stub::reg_write_calls(0) == 1);
    return 0;
}

static int test_sg_read_diag(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(0, 220);
    uint16_t sg = 7;
    ASSERT(ops.sg_read(ops.ctx, 0, true, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 220);

    stub::diag_edge(0);
    sg = 7;
    ASSERT(ops.sg_read(ops.ctx, 0, true, &sg) ==
           fly_bsp::SgRead::DiagAbort);
    ASSERT(sg == 7);
    ASSERT(stub::diag_latch(0));
    ASSERT(ops.diag_take(ops.ctx, 0));
    ASSERT(!stub::diag_latch(0));

    stub::diag_edge(0);
    sg = 7;
    ASSERT(ops.sg_read(ops.ctx, 0, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 220);
    ASSERT(stub::diag_latch(0));
    return 0;
}

static int test_sg_read_diag_during(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(1, 180);
    uint16_t sg = 9;
    stub::arm_diag_during_sg_read(1);
    ASSERT(ops.sg_read(ops.ctx, 1, true, &sg) ==
           fly_bsp::SgRead::DiagAbort);
    ASSERT(sg == 9);
    ASSERT(stub::diag_latch(1));

    stub::arm_diag_during_sg_read(1);
    ASSERT(ops.sg_read(ops.ctx, 1, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 180);
    ASSERT(stub::diag_latch(1));
    return 0;
}

static int test_sg_read_faults(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(2, 103);
    uint16_t sg = 11;
    stub::fail_next_read(2, 0x41);
    ASSERT(ops.sg_read(ops.ctx, 2, true, &sg) ==
           fly_bsp::SgRead::ReadFail);
    ASSERT(sg == 11);

    stub::corrupt_next_read(2, 0x41, 0x3FF);
    ASSERT(ops.sg_read(ops.ctx, 2, true, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 0x3FF);
    return 0;
}

static int test_sg_script_queue(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(3, 100);
    stub::push_sg(3, 1);
    stub::push_sg(3, 2);
    uint16_t sg = 0;
    ASSERT(ops.sg_read(ops.ctx, 3, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 1);
    ASSERT(ops.sg_read(ops.ctx, 3, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 2);
    ASSERT(ops.sg_read(ops.ctx, 3, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 100);
    return 0;
}

static int test_diag_sticky(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    ASSERT(!ops.diag_take(ops.ctx, 0));
    stub::diag_edge(0);
    ASSERT(ops.diag_pending(ops.ctx, 0));
    ASSERT(ops.diag_take(ops.ctx, 0));
    ASSERT(!ops.diag_pending(ops.ctx, 0));
    ASSERT(ops.diag_sticky(ops.ctx, 0));
    ops.diag_clear(ops.ctx, 0);
    ASSERT(!ops.diag_sticky(ops.ctx, 0));
    return 0;
}

static int test_reg_faults_and_counters(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    uint32_t value = 0xAA;
    stub::fail_next_read(0, tmc_regs::kIfcnt);
    ASSERT(!ops.reg_read(ops.ctx, 0, tmc_regs::kIfcnt, &value));
    ASSERT(value == 0xAA);
    ASSERT(ops.reg_read(ops.ctx, 0, tmc_regs::kIfcnt, &value));
    ASSERT(value == 0);

    stub::corrupt_next_read(0, tmc_regs::kIfcnt, 99);
    ASSERT(ops.reg_read(ops.ctx, 0, tmc_regs::kIholdIrun, &value));
    ASSERT(ops.reg_read(ops.ctx, 0, tmc_regs::kIfcnt, &value));
    ASSERT(value == 99);

    stub::set_write_fault_every(2);
    ASSERT(ops.reg_write(ops.ctx, 0, tmc_regs::kSgthrs, 5));
    ASSERT(!ops.reg_write(ops.ctx, 0, tmc_regs::kSgthrs, 6));
    ASSERT(stub::reg(0, tmc_regs::kSgthrs) == 5);
    return 0;
}

static int test_stepper_script(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    ASSERT(ops.driver_ready(ops.ctx, 0));
    stub::set_driver_ready(0, false);
    ASSERT(!ops.driver_ready(ops.ctx, 0));
    stub::set_position(0, 1234);
    ASSERT(ops.stepper_position(ops.ctx, 0) == 1234);
    ASSERT(ops.stepper_stopped(ops.ctx, 0));
    ASSERT(ops.stepper_start(ops.ctx, 0, -500));
    ASSERT(!ops.stepper_stopped(ops.ctx, 0));
    ASSERT(stub::last_start_steps(0) == -500);
    ops.stepper_stop(ops.ctx, 0);
    ASSERT(stub::stepper_stop_calls(0) == 1);
    ops.stepper_stop_now(ops.ctx, 0);
    ops.stepper_resume_commands(ops.ctx, 0);
    ASSERT(stub::stepper_stop_now_calls(0) == 1);
    ASSERT(stub::stepper_resume_calls(0) == 1);
    ASSERT(ops.stepper_stopped(ops.ctx, 0));
    ASSERT(ops.stepper_position(ops.ctx, 0) == 1234);
    ASSERT(stub::position(0) == 1234);
    ASSERT(stub::stepper_start_calls(0) == 1);
    ops.stepper_set_position(ops.ctx, 0, 4321);
    ASSERT(ops.stepper_position(ops.ctx, 0) == 4321);
    stub::set_reg(0, 0x40, 77);
    ASSERT(stub::reg(0, 0x40) == 77);
    ASSERT(stub::reg_read_calls(0) == 0);
    ASSERT(stub::total_reg_writes() == 0);
    stub::set_now_ms(1234);
    ASSERT(stub::now_ms() == 1234);
    ASSERT(ops.now_ms(ops.ctx) == 1234);
    stub::advance_ms(6);
    ASSERT(stub::now_ms() == 1240);
    ASSERT(ops.stepper_configure(ops.ctx, 0, 2000, 2000));
    ops.drivers_enable(ops.ctx, true);
    ASSERT(stub::last_drivers_enable_value());
    ASSERT(ops.stepper_enable(ops.ctx, 0, true));
    ASSERT(!ops.stepper_enable(ops.ctx, 0, false));
    return 0;
}

static int reg_t1 = add_test("TR1", test_formulas);
static int reg_t2 = add_test("TR2", test_stall_armed);
static int reg_t3 = add_test("TR3", test_write_verified_ok);
static int reg_t4 = add_test("TR4", test_write_verified_dropped);
static int reg_t5 = add_test("TR5", test_write_verified_read_fails);
static int reg_t6 = add_test("TR6", test_write_verified_before_read_fails);
static int reg_t7 = add_test("TR7", test_write_verified_delta_not_one);
static int reg_t8 = add_test("TR8", test_write_gconf_ok);
static int reg_t9 = add_test("TR9", test_write_gconf_write_failed);
static int reg_t10 = add_test("TR10", test_write_gconf_read_failed);
static int reg_t11 = add_test("TR11", test_write_gconf_mismatch);
static int reg_t12 = add_test("TR12", test_sg_read_diag);
static int reg_t13 = add_test("TR13", test_sg_read_diag_during);
static int reg_t14 = add_test("TR14", test_sg_read_faults);
static int reg_t15 = add_test("TR15", test_sg_script_queue);
static int reg_t16 = add_test("TR16", test_diag_sticky);
static int reg_t17 = add_test("TR17", test_reg_faults_and_counters);
static int reg_t18 = add_test("TR18", test_stepper_script);
