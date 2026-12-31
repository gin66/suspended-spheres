/* test_tmc2209.cpp — the TMC2209 driver on the bit-level UART simulator.
 * The simulator decodes the request and emits the real 8-byte (64-bit) reply
 * from a per-address register file, so the SIO path is the production one. */

#include "assert.h"
#include "bsp_pc.h"
#include "test_list.h"
#include "tmc2209.h"
#include "tmc_log.h"
#include "tmc_regs.h"
#include "uart_sim.h"

#include <stdlib.h>
#include <string.h>

#include <fstream>
#include <iterator>
#include <string>

namespace {

uart_sim::Sim g_sim;
int g_logs = 0;

void sink(const char*) { ++g_logs; }

void bind_responder() {
    g_sim.reset();
    g_sim.enable_tmc_responder(true);
    bsp_pc::bind(&g_sim);
    bsp_pc::clear();
    bsp_pc::bind(&g_sim);
    tmc2209::set_log_sink(sink);
    g_logs = 0;
}

void unbind() {
    bsp_pc::clear();
    tmc2209::set_log_sink(nullptr);
}

}  // namespace

static int test_timing_and_empty(void) {
    // Runs before any begin(): the cold-start baud is zero.
    ASSERT(tmc2209::uartBaud() == 0);
    ASSERT(!tmc2209::setSampleCycles(59));
    ASSERT(!tmc2209::setSampleCycles(251));
    ASSERT(tmc2209::setSampleCycles(60));
    ASSERT(tmc2209::setSampleCycles(250));
    ASSERT(tmc2209::setSampleCycles(133));
    ASSERT(tmc2209::uartBaud() > 0);
    ASSERT(tmc2209::setIdleBits(12));
    ASSERT(!tmc2209::setIdleBits(13));
    ASSERT(tmc2209::idleBits() == 12);
    ASSERT(tmc2209::setIdleBits(4));
    ASSERT(tmc2209::config(4).sgthrs == 0);
    ASSERT(!tmc2209::status(4).ready);
    (void)tmc2209::uartStats(4);
    ASSERT(tmc2209::microsteps(4) == 16);
    tmc2209::printStats(4);
    return 0;
}

static int test_begin_and_inspect(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    for (uint8_t i = 0; i < 4; ++i) {
        ASSERT(tmc2209::ready(i));
        ASSERT(tmc2209::config(i).sgthrs == 40);
        ASSERT(tmc2209::status(i).ready);
        (void)tmc2209::uartStats(i);
        tmc2209::printStats(i);
    }
    tmc2209::printStats();
    ASSERT(!tmc2209::ready(4));
    ASSERT(!tmc2209::ready(0) == false);
    ASSERT(tmc2209::otpwMask() == 0);
    ASSERT(tmc2209::otMask() == 0);
    ASSERT(tmc2209::statusValid());
    ASSERT(g_logs > 0);
    unbind();
    return 0;
}

static int test_setters_and_refusals(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);

    ASSERT(tmc2209::setCurrents(0, 300, 300));
    ASSERT(!tmc2209::setCurrents(0, 0, 300));
    ASSERT(tmc2209::setCurrents(0, 2000, 2000));  // clamps
    ASSERT(!tmc2209::setCurrents(4, 300, 300));

    ASSERT(tmc2209::setStallGuard(0, 90));
    ASSERT(!tmc2209::setStallGuard(4, 90));
    ASSERT(tmc2209::setTcoolthrs(0, 0x1FFFFF));
    ASSERT(!tmc2209::setTcoolthrs(4, 0));
    ASSERT(tmc2209::setSendDelay(0, 2));
    ASSERT(tmc2209::setSpreadCycle(0, true));
    ASSERT(!tmc2209::setSpreadCycle(4, true));

    ASSERT(tmc2209::setMicrosteps(0, 16, true));
    ASSERT(tmc2209::microsteps(0) == 16);
    ASSERT(!tmc2209::setMicrosteps(0, 3, false));  // no MRES encoding
    ASSERT(!tmc2209::setMicrosteps(4, 16, false));

    ASSERT(tmc2209::setChopper(0, 0x14020054));
    ASSERT(!tmc2209::setChopper(4, 0x14020054));
    ASSERT(tmc2209::setPwmConf(0, 0xC10D0024));
    ASSERT(!tmc2209::setPwmConf(4, 0));

    // raw / register access
    ASSERT(tmc2209::writeRaw(0, tmc_regs::kChopconf, 0x14020054));
    ASSERT(!tmc2209::writeRaw(4, tmc_regs::kChopconf, 0));
    uint32_t v = 0;
    ASSERT(tmc2209::readRaw(0, tmc_regs::kChopconf, &v));
    ASSERT(!tmc2209::readRaw(4, tmc_regs::kChopconf, &v));
    ASSERT(tmc2209::writeRegister(0, tmc_regs::kChopconf, 0x14020054));
    ASSERT(!tmc2209::writeRegister(4, tmc_regs::kChopconf, 0));
    ASSERT(tmc2209::readRegister(0, tmc_regs::kChopconf, &v));
    ASSERT(!tmc2209::readRegister(4, tmc_regs::kChopconf, &v));

    // refused registers
    ASSERT(!tmc2209::writeRegister(0, 0x04, 0));  // OTP_PROG
    ASSERT(!tmc2209::writeRegister(0, 0x22, 0));  // VACTUAL
    ASSERT(!tmc2209::writeRegister(0, 0x10, 0));  // IHOLD_IRUN
    ASSERT(!tmc2209::writeRegister(0, tmc_regs::kGconf, 0x3));     // sense
    ASSERT(!tmc2209::writeRegister(0, tmc_regs::kGconf, 0x0));     // pdn
    ASSERT(!tmc2209::writeRegister(0, tmc_regs::kGconf, 0x40));    // mstep
    ASSERT(tmc2209::writeRegister(0, tmc_regs::kGconf, 0x1C0));    // ok
    unbind();
    return 0;
}

static int test_check_ifcnt(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    ASSERT(tmc2209::checkIfcnt(0));   // first: latch
    ASSERT(tmc2209::checkIfcnt(0));   // no writes: no mismatch
    ASSERT(tmc2209::setStallGuard(0, 90));
    ASSERT(tmc2209::setStallGuard(0, 80));
    const uint8_t last = tmc2209::uartStats(0).ifcnt_last;
    g_sim.tmc_set_reg(0, tmc_regs::kIfcnt, (uint8_t)(last + 1u));  // short
    ASSERT(tmc2209::checkIfcnt(0));
    ASSERT(tmc2209::uartStats(0).ifcnt_mismatches > 0);
    g_sim.tmc_set_silent(true);
    ASSERT(!tmc2209::checkIfcnt(0));  // read fails
    g_sim.tmc_set_silent(false);
    ASSERT(!tmc2209::checkIfcnt(4));
    unbind();
    return 0;
}

static int test_refresh_and_masks(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 0x00000003u);  // OT, OTPW
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 10);
    g_sim.tmc_set_reg(0, 0x12, 0x0FFFFF);  // TSTEP
    tmc2209::refresh(0);
    ASSERT(tmc2209::otpwMask() != 0);
    ASSERT(tmc2209::otMask() != 0);
    ASSERT(tmc2209::statusValid());
    ASSERT(tmc2209::status(0).online);
    (void)tmc2209::stallArmed(0);
    ASSERT(!tmc2209::stallArmed(4));

    g_sim.tmc_set_silent(true);
    tmc2209::refresh(0);  // every read fails
    ASSERT(!tmc2209::status(0).online);
    g_sim.tmc_set_silent(false);
    tmc2209::refresh(4);  // invalid axis
    unbind();
    return 0;
}

/* OVR6 — SG_RESULT is decoded from the 0x41 reply and the stall test uses
 * SG_RESULT <= 2*SGTHRS. A wrong register, byte offset or width would make
 * the free-mean (and therefore the adaptive SGTHRS) wrong, or suppress DIAG. */
static int test_sg_result_and_stall_threshold(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);

    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0x2AB);
    tmc2209::refresh(0);
    ASSERT((tmc2209::status(0).sg_result & 0x3FFu) == 0x2AB);

    /* Only the low 10 bits are SG_RESULT; the comparison must not see more. */
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0xFFFF);
    tmc2209::refresh(0);
    ASSERT((tmc2209::status(0).sg_result & 0x3FFu) == 0x3FF);

    /* Moving (bit31 clear) and StealthChop (bit30 set), TSTEP inside the
       TCOOLTHRS window, SGTHRS 40 -> threshold 80. */
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 30);
    g_sim.tmc_set_reg(0, 0x12, 1);  // TSTEP
    ASSERT(tmc2209::setStallGuard(0, 40));
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 80);
    tmc2209::refresh(0);
    ASSERT(tmc2209::stallArmed(0));
    ASSERT(tmc2209::status(0).stall);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 81);
    tmc2209::refresh(0);
    ASSERT(!tmc2209::status(0).stall);

    unbind();
    return 0;
}

static int test_prints(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    tmc2209::printDriver(0);
    tmc2209::printDriver(4);
    tmc2209::printRegisters(0);
    tmc2209::printRegisters(4);
    ASSERT(g_logs > 0);
    unbind();
    return 0;
}

static int test_monitor_and_sample(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    ASSERT(tmc2209::startMonitor(0, 50, 10));
    const uint32_t now = (uint32_t)(g_sim.now() / 1000u);
    tmc2209::poll(now);          // due: refresh + print one line
    tmc2209::poll(now + 100);    // window ended: stop
    ASSERT(tmc2209::startMonitor(0, 0, 10));  // stop (returns true)
    ASSERT(!tmc2209::startMonitor(4, 50, 10));

    ASSERT(tmc2209::setIdleBits(3));
    ASSERT(tmc2209::idleBits() == 3);
    ASSERT(!tmc2209::setIdleBits(13));
    const uint32_t before = tmc2209::sampleCycles();
    ASSERT(tmc2209::setSampleCycles(before));
    ASSERT(tmc2209::sampleCycles() == before);
    ASSERT(tmc2209::uartBaud() > 0);
    ASSERT(!tmc2209::setSampleCycles(10));
    tmc2209::timeUart(0, 1);
    (void)tmc2209::lastMaskUs();
    (void)tmc2209::lastRefreshMaskUs();
    unbind();
    return 0;
}

static int test_diag(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    // Rising-edge latch on the PC BSP pin for all axes (pc maps all to pin 0).
    bsp_pc::set_irq_events(0, 1u << 3);
    ASSERT(tmc2209::takeDiagEvents() != 0);
    bsp_pc::set_irq_events(0, 1u << 3);
    ASSERT(tmc2209::diagPending(0));
    ASSERT(tmc2209::diagPending(4) == false);
    ASSERT(tmc2209::takeDiag(0));
    tmc2209::printDriver(0);  // DIAG_EVENT
    ASSERT(!tmc2209::takeDiag(4));
    bsp_pc::set_irq_events(0, 1u << 2);  // event without the rise bit
    ASSERT(tmc2209::takeDiagEvents() == 0);
    ASSERT(tmc2209::diagSticky(0));
    ASSERT(!tmc2209::diagSticky(4));
    tmc2209::clearDiag(0);
    ASSERT(!tmc2209::diagSticky(0));
    tmc2209::clearDiag(4);
    bsp_pc::set_irq_events(0, 1u << 3);
    tmc2209::clearDiagEvents();
    ASSERT(tmc2209::takeDiagEvents() == 0);

    // stop_on_diag abort
    bsp_pc::set_diag_trip(true);
    uint32_t v = 0;
    (void)tmc2209::readRegister(0, tmc_regs::kChopconf, &v, true);
    ASSERT(tmc2209::takeDiagAborted());
    ASSERT(!tmc2209::takeDiagAborted());
    ASSERT(tmc2209::readRegister(0, tmc_regs::kChopconf, &v, true));  // no trip
    unbind();
    return 0;
}

static int test_bench_tools(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();
    tmc2209::selftest();
    g_sim.enable_tmc_responder(true);
    tmc2209::scanAddresses();
    g_sim.advance_to_tmc_idle();
    g_sim.enable_tmc_responder(false);
    tmc2209::bbProbe(0);
    tmc2209::bbProbeAll();
    tmc2209::sampleLine(10);
    unbind();
    return 0;
}

static int test_begin_silent(void) {
    bind_responder();
    g_sim.tmc_set_silent(true);
    ASSERT(tmc2209::begin() == 0x00);  // every verified write fails
    ASSERT(!tmc2209::statusValid());
    ASSERT(tmc2209::otpwMask() == 0);
    ASSERT(tmc2209::otMask() == 0);
    ASSERT(!tmc2209::startMonitor(0, 50, 20));
    tmc2209::printStats(0);  // ready=0
    tmc2209::printDriver(0); // NOT_READY / offline
    unbind();
    return 0;
}

static int test_error_paths(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();
    ASSERT(tmc2209::begin() == 0x0F);  // attachDiagInterrupts early return

    uint32_t v = 0;
    // Ignored IHOLD_IRUN: the CHOPCONF write lands, the current write is lost.
    g_sim.tmc_ignore_write(tmc_regs::kIholdIrun, true);
    ASSERT(!tmc2209::setCurrents(0, 300, 300));
    g_sim.tmc_ignore_write(tmc_regs::kIholdIrun, false);
    g_sim.tmc_ignore_write(tmc_regs::kChopconf, true);
    ASSERT(!tmc2209::setCurrents(0, 300, 300));
    g_sim.tmc_ignore_write(tmc_regs::kChopconf, false);

    // Forced CHOPCONF readback opposite to the VSENSE the write carried.
    const uint32_t bad = tmc2209::status(0).vsense ? 0u : (1u << 17);
    g_sim.tmc_force_read(tmc_regs::kChopconf, bad);
    ASSERT(!tmc2209::setCurrents(0, 200, 200));
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);

    // VSENSE=true branch of setChopper().
    g_sim.tmc_force_read(tmc_regs::kChopconf, 1u << 17);
    tmc2209::refresh(0);
    ASSERT(tmc2209::status(0).vsense);
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);
    ASSERT(tmc2209::setChopper(0, 0x14020054));

    // VSENSE=false branch in setChopper/writeRegister, then zero the shadow.
    g_sim.tmc_force_read(tmc_regs::kChopconf, 0);
    tmc2209::refresh(0);
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);
    ASSERT(!tmc2209::status(0).vsense);
    ASSERT(tmc2209::setChopper(0, 0));
    ASSERT(tmc2209::writeRegister(0, tmc_regs::kChopconf, 0x14020054));
    // Shadow is zero now: setCurrents reads CHOPCONF and succeeds; low
    // current selects VSENSE.
    ASSERT(tmc2209::setCurrents(0, 50, 50));  // VSENSE true
    ASSERT(tmc2209::status(0).vsense);

    // Shadow zero with a live line: setCurrents reads CHOPCONF and matches.
    g_sim.tmc_force_read(tmc_regs::kChopconf, 0);
    tmc2209::refresh(0);
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);
    ASSERT(tmc2209::setChopper(0, 0));
    ASSERT(tmc2209::setCurrents(0, 50, 50));

    // Shadow zero again, now with a silent line: the CHOPCONF read fails.
    g_sim.tmc_force_read(tmc_regs::kChopconf, 0);
    tmc2209::refresh(0);
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);
    ASSERT(tmc2209::setChopper(0, 0));
    g_sim.tmc_set_silent(true);
    ASSERT(!tmc2209::setCurrents(0, 50, 50));
    ASSERT(!tmc2209::setMicrosteps(0, 16, true));
    g_sim.tmc_set_silent(false);

    // Silent line: every verified write and every reply decode fails.
    g_sim.tmc_set_silent(true);
    ASSERT(!tmc2209::setStallGuard(0, 50));
    ASSERT(!tmc2209::setTcoolthrs(0, 100));
    ASSERT(!tmc2209::setMicrosteps(0, 16, true));
    ASSERT(!tmc2209::setChopper(0, 0x14020054));
    ASSERT(!tmc2209::setPwmConf(0, 0xC10D0024));
    ASSERT(!tmc2209::setSpreadCycle(0, true));
    ASSERT(!tmc2209::setSendDelay(0, 2));
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kGconf, &v));
    g_sim.tmc_set_silent(false);

    ASSERT(!tmc2209::setSendDelay(0, 16));
    ASSERT(!tmc2209::setSendDelay(4, 2));
    ASSERT(tmc2209::setSendDelay(0, 2));
    ASSERT(tmc2209::setMicrosteps(0, 16, false));

    // A DIAG abort is consumed by the armed read that saw it; plain reads
    // (refresh/status) must not be blocked by a stale flag.
    bsp_pc::set_diag_trip(true);
    (void)tmc2209::readRegister(0, tmc_regs::kChopconf, &v, true);
    bsp_pc::set_diag_trip(false);
    ASSERT(tmc2209::takeDiagAborted());
    v = 0;
    ASSERT(tmc2209::readRaw(0, tmc_regs::kGconf, &v));

    // ifcnt not yet latched on axis 1, then latched on axis 0.
    tmc2209::printStats(1);
    ASSERT(tmc2209::checkIfcnt(0));
    tmc2209::printStats(0);

    // takeDiag with nothing pending.
    tmc2209::clearDiagEvents();
    ASSERT(!tmc2209::takeDiag(0));
    unbind();
    return 0;
}

static int test_stall_and_limits(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);

    // moving (stst=0), stealth, SG below 2*SGTHRS, TSTEP inside TCOOLTHRS.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 30);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0);
    g_sim.tmc_set_reg(0, 0x12, 100);
    tmc2209::refresh(0);
    ASSERT(tmc2209::status(0).stall);
    ASSERT(tmc2209::status(0).current_limited);  // cs 0 < irun
    tmc2209::printDriver(0);

    // PWM_SCALE at 250 with cs >= irun, and a negative scale_auto.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, (31u << 16) | (1u << 30));
    g_sim.tmc_set_reg(0, 0x71, 0x01FF0000u | 250u);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 1000);
    tmc2209::refresh(0);
    ASSERT(tmc2209::status(0).current_limited);
    ASSERT(tmc2209::status(0).pwm_scale_auto == -1);
    ASSERT(!tmc2209::status(0).stall);

    // Moving, cs >= irun, PWM_SCALE below 250: not current limited.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, (31u << 16) | (1u << 30));
    g_sim.tmc_set_reg(0, 0x71, 10);
    tmc2209::refresh(0);
    ASSERT(!tmc2209::status(0).current_limited);

    // stst=1: not moving, so neither stall nor current-limited.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 31);
    tmc2209::refresh(0);
    ASSERT(!tmc2209::status(0).stall);
    ASSERT(!tmc2209::status(0).current_limited);

    // Every DRV flag set, and VSENSE true, for the print branches.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus,
                      (1u << 0) | (1u << 1) | (1u << 2) | (1u << 6) |
                          (1u << 7) | (1u << 30) | (1u << 31));
    g_sim.tmc_set_reg(0, tmc_regs::kChopconf, 1u << 17);
    tmc2209::refresh(0);
    ASSERT(tmc2209::status(0).vsense);
    tmc2209::printRegisters(0);
    tmc2209::printDriver(0);

    // Monitor prints the STALL flag; interval clamps at 2000 ms.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 30);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0);
    tmc2209::refresh(0);
    ASSERT(tmc2209::startMonitor(0, 1000, 5000));
    const uint32_t now = (uint32_t)(g_sim.now() / 1000u);
    tmc2209::poll(now - 1000);  // not due
    tmc2209::poll(now);         // due: refresh + line with STALL
    tmc2209::poll(now + 1);     // not due, not ended
    tmc2209::poll(now + 2000);  // window ended

    // Same monitor with a normal interval and no current limit.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, (31u << 16) | (1u << 30));
    g_sim.tmc_set_reg(0, 0x71, 10);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0);
    tmc2209::refresh(0);
    ASSERT(!tmc2209::status(0).current_limited);
    ASSERT(tmc2209::startMonitor(0, 50, 100));
    const uint32_t now2 = (uint32_t)(g_sim.now() / 1000u);
    tmc2209::poll(now2);
    ASSERT(tmc2209::startMonitor(0, 0, 20));
    tmc2209::poll(0);           // no monitor: early return
    unbind();
    return 0;
}

static int test_bench_edges(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();

    // Loopback failure and the alternate pad-property print branches.
    bsp_pc::set_gpio_read_override(true, false);
    bsp_pc::set_gpio_props(false, false, true);
    tmc2209::selftest();
    bsp_pc::set_gpio_read_override(false, true);
    g_sim.advance_to_tmc_idle();

    // Address scan with and without replies.
    tmc2209::scanAddresses();
    g_sim.advance_to_tmc_idle();
    g_sim.tmc_set_silent(true);
    tmc2209::scanAddresses();
    g_sim.tmc_set_silent(false);
    g_sim.enable_tmc_responder(true);
    g_sim.advance_to_tmc_idle();

    // bbProbe with a decoded reply, then with silence.
    tmc2209::bbProbe(0);
    g_sim.advance_to_tmc_idle();
    g_sim.tmc_set_silent(true);
    tmc2209::bbProbe(0);
    g_sim.tmc_set_silent(false);
    g_sim.enable_tmc_responder(true);
    g_sim.advance_to_tmc_idle();

    // printRegisters: forced mismatch, then a failed read.
    g_sim.tmc_force_read(tmc_regs::kGconf, 0);
    tmc2209::printRegisters(0);
    g_sim.tmc_clear_force_read(tmc_regs::kGconf);
    g_sim.tmc_set_silent(true);
    tmc2209::printRegisters(0);
    g_sim.tmc_set_silent(false);

    // sampleLine clamp and a toggling line (high bits and edges).
    tmc2209::sampleLine(0);
    tmc2209::sampleLine(1000);
    bsp_pc::set_line_toggle(true);
    tmc2209::sampleLine(100);
    bsp_pc::set_line_toggle(false);

    unbind();
    return 0;
}

static int test_timeuart(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();
    ASSERT(tmc2209::setIdleBits(4));
    tmc2209::timeUart(4, 1);   // invalid axis
    tmc2209::timeUart(0, 1);
    g_sim.advance_to_tmc_idle();
    tmc2209::timeUart(0, 0);   // n defaults to 20
    g_sim.tmc_set_silent(true);
    tmc2209::timeUart(0, 1);   // ok=0 path
    g_sim.tmc_set_silent(false);
    bsp_pc::set_gpio_read_override(true, true);
    tmc2209::sampleLine(10);   // first/last high
    bsp_pc::set_gpio_read_override(false, true);
    unbind();
    return 0;
}

static int test_corrupt_and_mismatch(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();

    uint32_t v = 0;
    g_sim.tmc_fail_read(tmc_regs::kDrvStatus, true);
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kDrvStatus, &v));
    g_sim.tmc_fail_read(tmc_regs::kDrvStatus, false);

    g_sim.tmc_corrupt_reply(true);
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kGconf, &v));  // bad CRC
    g_sim.tmc_corrupt_reply(false);

    g_sim.tmc_force_reply_reg(true, tmc_regs::kGconf + 1);
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kGconf, &v));  // wrong reg echo
    g_sim.tmc_force_reply_reg(false, 0);

    tmc2209::bbProbe(0);  // valid reply
    g_sim.advance_to_tmc_idle();
    g_sim.tmc_force_reply_reg(true, tmc_regs::kGconf + 1);
    tmc2209::bbProbe(0);  // decoded, wrong register: no reply
    g_sim.tmc_force_reply_reg(false, 0);
    unbind();

    // Ready but never seen: DRV_STATUS reads fail during bring-up.
    bind_responder();
    g_sim.tmc_fail_read(tmc_regs::kDrvStatus, true);
    ASSERT(tmc2209::begin() == 0x0F);
    ASSERT(!tmc2209::statusValid());
    unbind();
    return 0;
}

static int test_more_branches(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();

    uint32_t v = 0;
    g_sim.tmc_force_reply_sync(true, 0x00);  // sync byte wrong
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kGconf, &v));
    g_sim.tmc_force_reply_sync(false, 0);

    // Shadow zero with a live line: setMicrosteps reads CHOPCONF cleanly.
    g_sim.tmc_force_read(tmc_regs::kChopconf, 0);
    tmc2209::refresh(0);
    g_sim.tmc_clear_force_read(tmc_regs::kChopconf);
    ASSERT(tmc2209::setChopper(0, 0));
    ASSERT(tmc2209::setMicrosteps(0, 16, true));
    g_sim.tmc_set_silent(true);
    ASSERT(!tmc2209::setMicrosteps(0, 8, true));  // shadow nonzero: write fails
    g_sim.tmc_set_silent(false);

    // Only S2GB (bit 3) set: the right side of both S2G ORs.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 1u << 3);
    tmc2209::refresh(0);
    tmc2209::printRegisters(0);
    tmc2209::printDriver(0);

    // Failed reads leave the driver offline for the print branch.
    g_sim.tmc_set_silent(true);
    tmc2209::refresh(0);
    ASSERT(!tmc2209::status(0).online);
    tmc2209::printDriver(0);
    g_sim.tmc_set_silent(false);
    unbind();
    return 0;
}

/* The VSENSE readback after a current write is best effort: a failed CHOPCONF
 * read must not fail the write when the shadow already holds a value (so the
 * initial read at the top is skipped). */
static int test_currents_best_effort(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();

    g_sim.tmc_fail_read(tmc_regs::kChopconf, true);
    ASSERT(tmc2209::setCurrents(0, 300, 300));
    g_sim.tmc_fail_read(tmc_regs::kChopconf, false);

    unbind();
    return 0;
}


/* A reply with a low stop bit must be classified as stop-low (framing), not
 * silently retried. Single-attempt now: the read fails and the counter moves. */
static int test_stoplow_reason(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.advance_to_tmc_idle();
    g_sim.corrupt_reply_stop(2);
    uint32_t v = 0;
    ASSERT(!tmc2209::readRaw(0, tmc_regs::kGconf, &v));
    unbind();
    return 0;
}

static int test_supply_lost_mask(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    // begin() sampled every DRV_STATUS and none is unreadable: no axis lost.
    ASSERT(tmc2209::supplyLostMask() == 0);
    // todo/26: DRV_STATUS has no uv_cp bit (datasheet rev 1.09 §5.5.3);
    // bit 1 is ot and belongs to the thermal path (otMask / fly_precaution).
    // An overtemperature axis must NOT raise supply loss: supply loss is
    // only the six-consecutive-failed-read debounce below.
    g_sim.tmc_set_reg(1, tmc_regs::kDrvStatus, 1u << 1);
    ASSERT(tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0);
    g_sim.tmc_set_reg(1, tmc_regs::kDrvStatus, 0);
    ASSERT(tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0);
    // A single failed read is normal and must not declare a loss.
    g_sim.tmc_fail_read(tmc_regs::kDrvStatus, true);
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0);
    // Three consecutive failures are still within the 6-poll debounce: a
    // noisy UART during motion must not drop a held ball.
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0);
    // Six consecutive failures mean the axis is unreadable (VM missing):
    // with VM gone the port simply cannot read DRV_STATUS, which is the
    // only observable supply loss on the 2209.
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(!tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0x02);
    g_sim.tmc_fail_read(tmc_regs::kDrvStatus, false);
    ASSERT(tmc2209::refreshDrvStatus(1));
    ASSERT(tmc2209::supplyLostMask() == 0);
    unbind();
    return 0;
}

static int reg_tm0 = add_test("TM0", test_timing_and_empty);static int reg_tm1 = add_test("TM1", test_begin_and_inspect);
static int reg_tm2 = add_test("TM2", test_setters_and_refusals);
static int reg_tm3 = add_test("TM3", test_check_ifcnt);
static int reg_tm4 = add_test("TM4", test_refresh_and_masks);
static int reg_tm5 = add_test("TM5", test_prints);
static int reg_tm6 = add_test("TM6", test_monitor_and_sample);
static int reg_tm7 = add_test("TM7", test_diag);
// DIAG path report (todo/15). Descriptive snapshot: the outcome must NOT
// depend on SG_RESULT - the old forced-comparator check failed whenever
// SG_RESULT > 2*SGTHRS, and that misleading verdict is gone. A suppressed IOIN
// reply is a genuine comm fault and is the only thing that gets flagged.
static int test_tmc21_diag_path_check(void) {
    bind_responder();
    ASSERT(tmc2209::begin() == 0x0F);
    // SG_RESULT that would have failed the old comparator (200 > 2*40 = 80).
    for (uint8_t i = 0; i < 4; ++i) g_sim.tmc_set_reg(i, 0x41, 200);
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        if (!tmc2209::diagPathReport(i)) mask |= (uint8_t)(1u << i);
    }
    ASSERT(mask == 0);  // descriptive: SG_RESULT no longer decides anything
    ASSERT(tmc2209::diagPathFaultMask() == 0);

    // Suppress the IOIN reply: a genuine comm fault, flagged on every axis.
    g_sim.tmc_fail_read(0x06, true);
    mask = 0;
    for (uint8_t i = 0; i < 4; ++i) {
        if (!tmc2209::diagPathReport(i)) mask |= (uint8_t)(1u << i);
    }
    ASSERT(mask == 0x0F);
    ASSERT(tmc2209::diagPathFaultMask() == 0x0F);
    g_sim.tmc_fail_read(0x06, false);
    unbind();
    return 0;
}

// todo/21 (bench 29 Dec, v0.1.107): every `status` axis line arrived cut at
// exactly 191 chars — the tmc_serial line buffer is 192 bytes, so the tail
// and the newline of any longer line were dropped silently and the next
// writer continued on the same stream line. These tests pin the production
// line contract: one complete framed line per printDriver call, and a visible
// marker when a line outgrows the buffer.

static char g_cap[1024];
static size_t g_cap_len = 0;

static void cap_sink(const char* text) {
    const size_t n = strlen(text);
    if (g_cap_len + n < sizeof(g_cap)) {
        memcpy(g_cap + g_cap_len, text, n);
        g_cap_len += n;
        g_cap[g_cap_len] = '\0';
    }
}

static void bind_capture() {
    bind_responder();
    g_cap_len = 0;
    g_cap[0] = '\0';
    tmc2209::set_log_sink(cap_sink);
}

static int test_printdriver_line_complete(void) {
    bind_capture();
    ASSERT(tmc2209::begin() == 0x0F);
    // Bench state 29 Dec: standstill (TSTEP overflow) with every diagnostic
    // bit set — the longest line printDriver can emit.
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 0xC01F00CFu);
    g_sim.tmc_set_reg(0, 0x12, 0x0FFFFF);
    g_sim.tmc_set_reg(0, tmc_regs::kSgResult, 0);
    tmc2209::refresh(0);
    g_cap_len = 0;
    g_cap[0] = '\0';
    tmc2209::printDriver(0);
    ASSERT(g_cap_len > 0);
    ASSERT(g_cap[g_cap_len - 1] == '\n');               // one complete line
    ASSERT(strstr(g_cap, "tstep=1048575") != nullptr);  // tail not cut
    ASSERT(strstr(g_cap, "diag=") != nullptr);          // line end reached
    unbind();
    return 0;
}

static int test_printdriver_two_calls_two_lines(void) {
    bind_capture();
    ASSERT(tmc2209::begin() == 0x0F);
    g_sim.tmc_set_reg(0, tmc_regs::kDrvStatus, 0xC01F00CFu);
    g_sim.tmc_set_reg(0, 0x12, 0x0FFFFF);
    tmc2209::refresh(0);
    g_cap_len = 0;
    g_cap[0] = '\0';
    tmc2209::printDriver(0);
    tmc2209::printDriver(0);
    int lines = 0;
    for (size_t i = 0; i < g_cap_len; ++i) {
        if (g_cap[i] == '\n') ++lines;
    }
    ASSERT(lines == 2);  // each call emits exactly one framed line
    unbind();
    return 0;
}

static int test_log_overflow_marked_and_framed(void) {
    bind_capture();
    for (int i = 0; i < 50; ++i) {
        tmc2209::tmc_serial.print("0123456789");  // 500 chars, over any buffer
    }
    tmc2209::tmc_serial.println();
    ASSERT(g_cap_len > 0);
    ASSERT(g_cap[g_cap_len - 1] == '\n');           // framing preserved
    ASSERT(strstr(g_cap, "truncated") != nullptr);  // the cut is visible
    unbind();
    return 0;
}

static int reg_tm8 = add_test("TM8", test_bench_tools);
static int reg_tm9 = add_test("TM9", test_begin_silent);
static int reg_tm10 = add_test("TM10", test_error_paths);
static int reg_tm11 = add_test("TM11", test_stall_and_limits);
static int reg_tm12 = add_test("TM12", test_bench_edges);
static int reg_tm13 = add_test("TM13", test_timeuart);
static int reg_tm14 = add_test("TM14", test_corrupt_and_mismatch);
static int reg_tm15 = add_test("TM15", test_more_branches);
static int reg_tm16 = add_test("OVR6 SG_RESULT/stall", test_sg_result_and_stall_threshold);
static int reg_tm17 = add_test("TM17", test_currents_best_effort);
static int reg_tm19 = add_test("TM19 stoplow", test_stoplow_reason);
static int reg_tm20 = add_test("TM20 supply lost mask", test_supply_lost_mask);
static int reg_tm21 = add_test("TM21 DIAG path check", test_tmc21_diag_path_check);
static int reg_tm22 = add_test("TM22 status line framing", test_printdriver_line_complete);
static int reg_tm23 = add_test("TM23 status line pair framing", test_printdriver_two_calls_two_lines);
static int reg_tm24 = add_test("TM24 log overflow marker", test_log_overflow_marked_and_framed);

// TM25 — the Fly's shared log buffer must be larger than the tmc line
// buffer, so a complete 230-char status line plus newline survives the
// fly_log sink (todo/21 bench re-test: 224 bytes cut the tail at 223 chars).
static int test_fly_log_buffer_budget(void) {
    std::ifstream f("rp2040/src/hw_untested/fly_log.h");
    std::string src((std::istreambuf_iterator<char>(f)),
                    std::istreambuf_iterator<char>());
    ASSERT(!src.empty());
    const size_t at = src.find("char buf[");
    ASSERT(at != std::string::npos);
    const int cap = atoi(src.c_str() + at + 9);
    ASSERT(cap >= 256);
    ASSERT(src.find("...[truncated]") != std::string::npos);
    ASSERT(src.find("buf[n - 1] != '\\n'") != std::string::npos);
    return 0;
}
static int reg_tm25 = add_test("TM25 fly_log framing buffer budget",
                               test_fly_log_buffer_budget);
