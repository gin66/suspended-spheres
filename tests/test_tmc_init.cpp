/* test_tmc_init.cpp - per-motor TMC2209 bring-up on the stub.
 *
 * The first config sets SENDDELAY and disables IDLE (pdn_disable) before any
 * verified write. Every later step is one IFCNT-verified write. A failure at
 * any step stops the sequence and leaves the later registers untouched. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "test_list.h"
#include "tmc_init.h"
#include "tmc_regs.h"

namespace {

constexpr uint8_t kAxis = 2;

tmc_init::Result run() {
    stub::reset();
    return tmc_init::begin_axis(stub::ops(), kAxis, tmc_init::Config{});
}

int expect_fail(uint8_t reg, tmc_init::Status want, uint8_t later_reg) {
    stub::reset();
    stub::set_write_fail_register(kAxis, reg);
    const tmc_init::Result r =
        tmc_init::begin_axis(stub::ops(), kAxis, tmc_init::Config{});
    ASSERT(r.status == want);
    ASSERT(!r.ready);
    ASSERT(stub::reg(kAxis, later_reg) == 0);
    return 0;
}

}  // namespace

static int test_init_success(void) {
    const tmc_init::Result r = run();
    ASSERT(r.status == tmc_init::Status::Ok);
    ASSERT(r.ready);

    ASSERT(stub::reg(kAxis, tmc_regs::kSlaveconf) == (2u << 8));
    ASSERT(stub::reg(kAxis, tmc_regs::kGconf) == tmc_regs::initGconf(true));
    ASSERT((stub::reg(kAxis, tmc_regs::kGconf) & (1u << 6)) != 0);  // pdn off
    ASSERT(r.gconf == stub::reg(kAxis, tmc_regs::kGconf));
    ASSERT(stub::reg(kAxis, tmc_regs::kChopconf) == r.chopconf);

    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(300, &vsense, &irun);
    const uint32_t ihold = tmc_regs::iholdFor(irun, 300, 300);
    const uint32_t ihold_irun =
        (ihold & 0x1Fu) | ((irun & 0x1Fu) << 8) | (1u << 16);
    ASSERT(stub::reg(kAxis, tmc_regs::kIholdIrun) == ihold_irun);
    ASSERT(stub::reg(kAxis, tmc_regs::kPwmconf) == 0xC10D0024u);
    ASSERT(stub::reg(kAxis, tmc_regs::kTpowerdown) == 20);
    ASSERT(stub::reg(kAxis, tmc_regs::kTpwmthrs) == 0);
    ASSERT(stub::reg(kAxis, tmc_regs::kTcoolthrs) == 0xFFFFFu);
    ASSERT(stub::reg(kAxis, tmc_regs::kSgthrs) == 40);
    return 0;
}

static int test_init_send_delay_fail(void) {
    return expect_fail(tmc_regs::kSlaveconf,
                       tmc_init::Status::SendDelayFailed, tmc_regs::kGconf);
}

static int test_init_gconf_fail(void) {
    return expect_fail(tmc_regs::kGconf, tmc_init::Status::GconfFailed,
                       tmc_regs::kChopconf);
}

static int test_init_chopconf_fail(void) {
    return expect_fail(tmc_regs::kChopconf,
                       tmc_init::Status::ChopconfFailed, tmc_regs::kIholdIrun);
}

static int test_init_ihold_fail(void) {
    return expect_fail(tmc_regs::kIholdIrun, tmc_init::Status::IholdFailed,
                       tmc_regs::kPwmconf);
}

static int test_init_pwmconf_fail(void) {
    return expect_fail(tmc_regs::kPwmconf, tmc_init::Status::PwmconfFailed,
                       tmc_regs::kTpowerdown);
}

static int test_init_tpowerdown_fail(void) {
    return expect_fail(tmc_regs::kTpowerdown,
                       tmc_init::Status::TpowerdownFailed,
                       tmc_regs::kTpwmthrs);
}

static int test_init_tpwmthrs_fail(void) {
    return expect_fail(tmc_regs::kTpwmthrs, tmc_init::Status::TpwmthrsFailed,
                       tmc_regs::kTcoolthrs);
}

static int test_init_tcoolthrs_fail(void) {
    return expect_fail(tmc_regs::kTcoolthrs,
                       tmc_init::Status::TcoolthrsFailed, tmc_regs::kSgthrs);
}

static int test_init_sgthrs_fail(void) {
    return expect_fail(tmc_regs::kSgthrs, tmc_init::Status::SgthrsFailed,
                       tmc_regs::kSgthrs);
}

static int test_init_fail_other_axis(void) {
    // A write fault armed on a different axis must not affect this motor.
    stub::reset();
    stub::set_write_fail_register(0, tmc_regs::kSlaveconf);
    const tmc_init::Result r =
        tmc_init::begin_axis(stub::ops(), kAxis, tmc_init::Config{});
    ASSERT(r.status == tmc_init::Status::Ok);
    ASSERT(r.ready);
    return 0;
}

static int reg_ti1 = add_test("TI1", test_init_success);
static int reg_ti2 = add_test("TI2", test_init_send_delay_fail);
static int reg_ti3 = add_test("TI3", test_init_gconf_fail);
static int reg_ti4 = add_test("TI4", test_init_chopconf_fail);
static int reg_ti5 = add_test("TI5", test_init_ihold_fail);
static int reg_ti6 = add_test("TI6", test_init_pwmconf_fail);
static int reg_ti7 = add_test("TI7", test_init_tpowerdown_fail);
static int reg_ti8 = add_test("TI8", test_init_tpwmthrs_fail);
static int reg_ti9 = add_test("TI9", test_init_tcoolthrs_fail);
static int reg_ti10 = add_test("TI10", test_init_sgthrs_fail);
static int reg_ti11 = add_test("TI11", test_init_fail_other_axis);
