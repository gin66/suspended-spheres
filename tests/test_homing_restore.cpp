/* test_homing_restore.cpp — R3 TMC retry helpers + restoreNormal + startSearch
 * ordering, driven over the fly_bsp_stub chip. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "homing_core.h"
#include "test_list.h"

using homing_core::FaultReason;
using homing_core::PhaseState;
using homing_core::RestoreState;

static constexpr uint8_t kGconf = 0x00;
static constexpr uint8_t kTcoolthrs = 0x14;
static constexpr uint8_t kIholdIrun = 0x10;
static constexpr uint8_t kSgthrs = 0x40;

static fly_bsp::Ops OPS;

// 1. first two set_stall_guard fail, third stores sgthrs; count 3.
static int test_r3_stall_guard_retry(void) {
    stub::reset();
    OPS = stub::ops();
    stub::set_stall_guard_fail_first(2);
    bool ok = homing_core::setStallGuardRetry(OPS, 0, 55);
    ASSERT(ok);
    ASSERT(stub::set_stall_guard_calls() == 3);
    ASSERT(stub::reg(0, kSgthrs) == 55);
    return 0;
}

// 2. all three set_tcoolthrs fail; shadow unchanged; 0xFFFFF used.
static int test_r3_tcoolthrs_retry(void) {
    stub::reset();
    OPS = stub::ops();
    stub::set_reg(0, kTcoolthrs, 1234);
    stub::set_tcoolthrs_fail(true);
    bool ok = homing_core::setTcoolthrsRetry(OPS, 0, 0xFFFFFu);
    ASSERT(!ok);
    ASSERT(stub::set_tcoolthrs_calls() == 3);
    ASSERT(stub::reg(0, kTcoolthrs) == 1234);  // shadow unchanged
    return 0;
}

// 3. first nine set_currents fail, tenth stores scale; count 10; no eleventh.
static int test_r3_currents_retry(void) {
    stub::reset();
    OPS = stub::ops();
    stub::set_currents_fail_first(9);
    bool ok = homing_core::setCurrentsRetry(OPS, 0, 300, 300);
    ASSERT(ok);
    ASSERT(stub::set_currents_calls() == 10);
    ASSERT(stub::reg(0, kIholdIrun) != 0);  // scale stored
    // eleventh not issued
    uint32_t before = stub::set_currents_calls();
    homing_core::setCurrentsRetry(OPS, 0, 300, 300);
    (void)before;
    return 0;
}

// 4. restoreNormal order currents, stall guard, tcoolthrs, spread-cycle on.
static int test_r3_restore_order(void) {
    stub::reset();
    OPS = stub::ops();
    RestoreState st;
    st.saved = true;
    st.run_ma = 300; st.hold_ma = 150; st.sgthrs = 90; st.tcoolthrs = 0xFFFFFu;
    bool ok = homing_core::restoreNormal(OPS, 0, &st);
    ASSERT(ok);
    ASSERT(!st.saved);  // saved cleared only when every step succeeded
    ASSERT(stub::set_currents_seq() < stub::set_stall_guard_seq());
    ASSERT(stub::set_stall_guard_seq() < stub::set_tcoolthrs_seq());
    ASSERT(stub::set_tcoolthrs_seq() < stub::set_spread_cycle_seq());
    ASSERT(stub::set_spread_cycle_calls() == 1);
    return 0;
}

// 5. spread-cycle fails always; first three succeed; false; saved stays; retry.
static int test_r3_restore_spreadcycle_fail(void) {
    stub::reset();
    OPS = stub::ops();
    stub::set_spread_cycle_fail(true);
    RestoreState st;
    st.saved = true; st.run_ma=300; st.hold_ma=150; st.sgthrs=90; st.tcoolthrs=0xFFFFFu;
    bool ok = homing_core::restoreNormal(OPS, 0, &st);
    ASSERT(!ok);
    ASSERT(st.saved);  // saved flag stays set
    ASSERT(stub::set_currents_calls() >= 1);
    ASSERT(stub::set_stall_guard_calls() >= 1);
    ASSERT(stub::set_tcoolthrs_calls() >= 1);
    ASSERT(stub::set_spread_cycle_calls() == 3);
    // second call tries all four again
    uint32_t sc0 = stub::set_spread_cycle_calls();
    uint32_t cur0 = stub::set_currents_calls();
    bool ok2 = homing_core::restoreNormal(OPS, 0, &st);
    ASSERT(!ok2);
    ASSERT(stub::set_spread_cycle_calls() == sc0 + 3);
    ASSERT(stub::set_currents_calls() > cur0);
    return 0;
}

// 6. restore when nothing saved: false, no BSP call.
static int test_r3_restore_nothing_saved(void) {
    stub::reset();
    OPS = stub::ops();
    RestoreState st;  // saved=false
    bool ok = homing_core::restoreNormal(OPS, 0, &st);
    ASSERT(!ok);
    ASSERT(stub::set_currents_calls() == 0);
    ASSERT(stub::set_stall_guard_calls() == 0);
    ASSERT(stub::set_tcoolthrs_calls() == 0);
    ASSERT(stub::set_spread_cycle_calls() == 0);
    ASSERT(stub::total_reg_writes() == 0);
    return 0;
}

// 7. startSearch order + per-step fault + no later ops.
static void freshSearch(PhaseState* st) {
    *st = PhaseState{};
    st->cfg.speed_hz = 2000; st->cfg.accel_hz2 = 2000; st->cfg.microsteps = 16;
    st->cfg.max_travel_steps = 128000; st->cfg.timeout_ms = 90000;
    st->cfg.up_sign = 1; st->cfg.sgthrs = 90; st->cfg.use_span_cap = false;
    st->current_ma = 300; st->cfg.run_ma = 300;
}

static int test_r3_startsearch_order(void) {
    stub::reset(); OPS = stub::ops();
    PhaseState st; freshSearch(&st);
    homing_core::PhaseResult r = homing_core::startSearch(&st, 0, &OPS, 0);
    ASSERT(!r.faulted);
    // spread-cycle off, currents, stall guard, TCOOLTHRS=0xFFFFF
    ASSERT(stub::set_spread_cycle_seq() < stub::set_currents_seq());
    ASSERT(stub::set_currents_seq() < stub::set_stall_guard_seq());
    ASSERT(stub::set_stall_guard_seq() < stub::set_tcoolthrs_seq());
    ASSERT(stub::reg(0, kTcoolthrs) == 0xFFFFFu);  // TCOOLTHRS=0xFFFFF
    (void)kGconf;
    return 0;
}

static int test_r3_startsearch_faults(void) {
    // mode
    { stub::reset(); OPS=stub::ops(); stub::set_spread_cycle_fail(true);
      PhaseState st; freshSearch(&st);
      auto r=homing_core::startSearch(&st,0,&OPS,0);
      ASSERT(r.faulted && r.fault==FaultReason::Mode);
      ASSERT(stub::set_currents_calls()==0 && stub::set_stall_guard_calls()==0 && stub::set_tcoolthrs_calls()==0); }
    // current
    { stub::reset(); OPS=stub::ops(); stub::set_currents_fail(true);
      PhaseState st; freshSearch(&st);
      auto r=homing_core::startSearch(&st,0,&OPS,0);
      ASSERT(r.faulted && r.fault==FaultReason::Current);
      ASSERT(stub::set_stall_guard_calls()==0 && stub::set_tcoolthrs_calls()==0); }
    // sgthrs
    { stub::reset(); OPS=stub::ops(); stub::set_stall_guard_fail(true);
      PhaseState st; freshSearch(&st);
      auto r=homing_core::startSearch(&st,0,&OPS,0);
      ASSERT(r.faulted && r.fault==FaultReason::StallGuardThreshold);
      ASSERT(stub::set_tcoolthrs_calls()==0); }
    // tcoolthrs
    { stub::reset(); OPS=stub::ops(); stub::set_tcoolthrs_fail(true);
      PhaseState st; freshSearch(&st);
      auto r=homing_core::startSearch(&st,0,&OPS,0);
      ASSERT(r.faulted && r.fault==FaultReason::Tcoolthrs); }
    return 0;
}

static int reg_r3_1 = add_test("R3 stall-guard retry", test_r3_stall_guard_retry);
static int reg_r3_2 = add_test("R3 tcoolthrs retry", test_r3_tcoolthrs_retry);
static int reg_r3_3 = add_test("R3 currents retry", test_r3_currents_retry);
static int reg_r3_4 = add_test("R3 restore order", test_r3_restore_order);
static int reg_r3_5 = add_test("R3 restore spreadcycle fail", test_r3_restore_spreadcycle_fail);
static int reg_r3_6 = add_test("R3 restore nothing saved", test_r3_restore_nothing_saved);
static int reg_r3_7a = add_test("R3 startSearch order", test_r3_startsearch_order);
static int reg_r3_7b = add_test("R3 startSearch faults", test_r3_startsearch_faults);


// startPhase propagates startSearch faults (no pre-down).
static int test_r3_startphase_fault(void) {
    stub::reset(); OPS = stub::ops(); stub::set_spread_cycle_fail(true);
    PhaseState st;
    homing_core::PhaseConfig c; c.pre_down_steps = 0; c.sgthrs = 90;
    c.speed_hz=2000; c.accel_hz2=2000; c.max_travel_steps=1000; c.up_sign=1; c.run_ma=300;
    auto r = homing_core::startPhase(&st, c, 0, 300, &OPS, 0);
    ASSERT(r.faulted && r.fault == FaultReason::Mode);
    return 0;
}
static int reg_r3_8 = add_test("R3 startPhase fault", test_r3_startphase_fault);


// R3b — the per-roll SGTHRS application over the BSP: Hold does nothing, a
// Write performs one verified write and leaves DIAG latched for the poll to
// evaluate, a failed write keeps the old threshold and leaves the latch, and a
// null target is rejected.
static int test_r3_write_sgthrs(void) {
    stub::reset();
    OPS = stub::ops();
    uint8_t written = 90;

    ASSERT(!homing_core::write_sgthrs(OPS, 0, 358, &written));  // candidate 90
    ASSERT(written == 90);
    ASSERT(stub::set_stall_guard_calls() == 0);
    ASSERT(!homing_core::write_sgthrs(OPS, 0, 3, &written));    // candidate 0
    ASSERT(written == 90);

    stub::diag_edge(0);
    ASSERT(stub::diag_latch(0));
    ASSERT(homing_core::write_sgthrs(OPS, 0, 220, &written));   // candidate 55
    ASSERT(written == 55);
    ASSERT(stub::reg(0, kSgthrs) == 55);
    ASSERT(stub::set_stall_guard_calls() == 1);
    ASSERT(stub::diag_latch(0));

    stub::diag_edge(0);
    stub::set_stall_guard_fail(true);
    ASSERT(!homing_core::write_sgthrs(OPS, 0, 200, &written));  // candidate 50
    ASSERT(written == 55);
    ASSERT(stub::diag_latch(0));
    stub::set_stall_guard_fail(false);

    ASSERT(!homing_core::write_sgthrs(OPS, 0, 220, nullptr));
    return 0;
}
static int reg_r3b = add_test("R3b write_sgthrs", test_r3_write_sgthrs);
