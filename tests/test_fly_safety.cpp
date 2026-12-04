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

static int reg_fs1 = add_test("FS1", test_guard_running_axis);
static int reg_fs2 = add_test("FS2", test_guard_non_running_axis);
static int reg_fs3 = add_test("FS3", test_guard_mixed_and_mask);
static int reg_fs4 = add_test("FS4", test_bootloader_all_stopped);
static int reg_fs5 = add_test("FS5", test_bootloader_waits_for_stop);
