/* test_fly_safety.cpp — §8 guard and bootloader policy on the stub. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_safety.h"
#include "test_list.h"

static int test_guard_running_axis(void) {
    const fly_safety::GuardAction a =
        fly_safety::guard_on_diag(0x02, 0x02);
    ASSERT(a.abort_mask == 0x02);
    ASSERT(a.invalidate_mask == 0x02);
    ASSERT(a.stop_generators);
    ASSERT(a.fault);
    return 0;
}

static int test_guard_non_running_axis(void) {
    const fly_safety::GuardAction a =
        fly_safety::guard_on_diag(0x01, 0x02);
    ASSERT(a.abort_mask == 0);
    ASSERT(a.invalidate_mask == 0);
    ASSERT(!a.stop_generators);
    ASSERT(!a.fault);
    return 0;
}

static int test_guard_mixed_and_mask(void) {
    const fly_safety::GuardAction a =
        fly_safety::guard_on_diag(0xFF, 0x05);
    ASSERT(a.abort_mask == 0x05);
    ASSERT(a.invalidate_mask == 0x05);
    ASSERT(a.stop_generators);
    ASSERT(a.fault);
    return 0;
}

static int test_bootloader_all_stopped(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    ASSERT(fly_safety::bootloader_step(ops));
    ASSERT(stub::drivers_enable_calls() == 1);
    ASSERT(!stub::last_drivers_enable_value());
    ASSERT(stub::reset_calls() == 1);
    ASSERT(stub::reset_saw_disabled());
    return 0;
}

static int test_bootloader_waits_for_stop(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_stopped(1, false);
    ASSERT(!fly_safety::bootloader_step(ops));
    ASSERT(!fly_safety::bootloader_step(ops));
    ASSERT(stub::stepper_stop_calls(1) == 2);
    ASSERT(stub::drivers_enable_calls() == 0);
    ASSERT(stub::reset_calls() == 0);

    stub::set_stopped(1, true);
    ASSERT(fly_safety::bootloader_step(ops));
    ASSERT(stub::drivers_enable_calls() == 1);
    ASSERT(stub::reset_calls() == 1);
    ASSERT(stub::reset_saw_disabled());
    return 0;
}

/* Held-DIAG thermal policy. The DIAG level cannot be produced on the bench,
 * so this state machine is the whole oracle. */

static fly_safety::ThermalFacts tf(uint32_t now, uint8_t diag, int8_t temp) {
    fly_safety::ThermalFacts f = {};
    f.now_ms = now;
    f.diag_present_mask = diag;
    f.mcu_temp_c = temp;
    return f;
}

/* FS6: the hold must elapse before a register sample is requested. */
static int test_thermal_hold(void) {
    fly_safety::ThermalState st;
    ASSERT(!fly_safety::thermal_step(tf(100, 0x01, 25), &st).sample);
    ASSERT(!fly_safety::thermal_step(tf(1099, 0x01, 25), &st).sample);
    const fly_safety::ThermalAction a =
        fly_safety::thermal_step(tf(1100, 0x01, 25), &st);
    ASSERT(a.sample);
    ASSERT(!a.trip);
    ASSERT(!a.latched);
    return 0;
}

/* FS7: a held DIAG with OT/OTPW on the DIAG axis latches a thermal trip. */
static int test_thermal_classify_thermal(void) {
    fly_safety::ThermalState st;
    fly_safety::thermal_step(tf(0, 0x02, 25), &st);
    ASSERT(fly_safety::thermal_step(tf(1000, 0x02, 25), &st).sample);
    fly_safety::thermal_sample(&st, 0x02, 0x00, true);
    const fly_safety::ThermalAction a =
        fly_safety::thermal_step(tf(1001, 0x02, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.latched);
    ASSERT(a.kind == fly_safety::ThermalKind::Thermal);
    return 0;
}

/* FS8: OT on a different axis does not make this axis thermal. */
static int test_thermal_classify_driver_error(void) {
    fly_safety::ThermalState st;
    fly_safety::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_safety::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_safety::thermal_sample(&st, 0x02, 0x00, true);
    const fly_safety::ThermalAction a =
        fly_safety::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_safety::ThermalKind::DriverError);
    return 0;
}

/* FS9: a hot MCU classifies as thermal even without a driver OT bit. */
static int test_thermal_classify_mcu(void) {
    fly_safety::ThermalState st;
    fly_safety::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_safety::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_safety::thermal_sample(&st, 0x00, 0x00, false);
    const fly_safety::ThermalAction a =
        fly_safety::thermal_step(tf(1001, 0x01, 85), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_safety::ThermalKind::Thermal);
    return 0;
}

/* FS10: once latched it stays latched; only a fresh state clears it. */
static int test_thermal_latch_needs_power_cycle(void) {
    fly_safety::ThermalState st;
    fly_safety::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_safety::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_safety::thermal_sample(&st, 0x00, 0x00, true);
    ASSERT(fly_safety::thermal_step(tf(1001, 0x01, 25), &st).trip);

    const fly_safety::ThermalAction after =
        fly_safety::thermal_step(tf(5000, 0x00, 25), &st);
    ASSERT(after.latched);
    ASSERT(!after.trip);

    fly_safety::ThermalState fresh;
    const fly_safety::ThermalAction boot =
        fly_safety::thermal_step(tf(6000, 0x00, 25), &fresh);
    ASSERT(!boot.latched);
    ASSERT(!boot.trip);
    return 0;
}

/* FS11: a DIAG that clears before the hold restarts the timer. */
static int test_thermal_hold_restarts(void) {
    fly_safety::ThermalState st;
    fly_safety::thermal_step(tf(100, 0x01, 25), &st);
    ASSERT(!fly_safety::thermal_step(tf(900, 0x00, 25), &st).sample);
    ASSERT(!fly_safety::thermal_step(tf(1000, 0x01, 25), &st).sample);
    ASSERT(!fly_safety::thermal_step(tf(1999, 0x01, 25), &st).sample);
    ASSERT(fly_safety::thermal_step(tf(2000, 0x01, 25), &st).sample);
    return 0;
}

static int reg_fs1 = add_test("FS1", test_guard_running_axis);
static int reg_fs2 = add_test("FS2", test_guard_non_running_axis);
static int reg_fs3 = add_test("FS3", test_guard_mixed_and_mask);
static int reg_fs4 = add_test("FS4", test_bootloader_all_stopped);
static int reg_fs5 = add_test("FS5", test_bootloader_waits_for_stop);
static int reg_fs6 = add_test("FS6", test_thermal_hold);
static int reg_fs7 = add_test("FS7", test_thermal_classify_thermal);
static int reg_fs8 = add_test("FS8", test_thermal_classify_driver_error);
static int reg_fs9 = add_test("FS9", test_thermal_classify_mcu);
static int reg_fs10 = add_test("FS10", test_thermal_latch_needs_power_cycle);
static int reg_fs11 = add_test("FS11", test_thermal_hold_restarts);
