/* test_fly_precaution.cpp — §8 guard and bootloader policy on the stub. */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_precaution.h"
#include "test_list.h"

static int test_guard_running_axis(void) {
    const fly_precaution::GuardAction a =
        fly_precaution::guard_on_diag(0x02, 0x02);
    ASSERT(a.abort_mask == 0x02);
    ASSERT(a.invalidate_mask == 0x02);
    ASSERT(a.stop_generators);
    ASSERT(a.fault);
    return 0;
}

static int test_guard_non_running_axis(void) {
    const fly_precaution::GuardAction a =
        fly_precaution::guard_on_diag(0x01, 0x02);
    ASSERT(a.abort_mask == 0);
    ASSERT(a.invalidate_mask == 0);
    ASSERT(!a.stop_generators);
    ASSERT(!a.fault);
    return 0;
}

static int test_guard_mixed_and_mask(void) {
    const fly_precaution::GuardAction a =
        fly_precaution::guard_on_diag(0xFF, 0x05);
    ASSERT(a.abort_mask == 0x05);
    ASSERT(a.invalidate_mask == 0x05);
    ASSERT(a.stop_generators);
    ASSERT(a.fault);
    return 0;
}

static int test_bootloader_all_stopped(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    ASSERT(fly_precaution::bootloader_step(ops));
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
    ASSERT(!fly_precaution::bootloader_step(ops));
    ASSERT(!fly_precaution::bootloader_step(ops));
    ASSERT(stub::stepper_stop_calls(1) == 2);
    ASSERT(stub::drivers_enable_calls() == 0);
    ASSERT(stub::reset_calls() == 0);

    stub::set_stopped(1, true);
    ASSERT(fly_precaution::bootloader_step(ops));
    ASSERT(stub::drivers_enable_calls() == 1);
    ASSERT(stub::reset_calls() == 1);
    ASSERT(stub::reset_saw_disabled());
    return 0;
}

/* Held-DIAG thermal policy. The DIAG level cannot be produced on the bench,
 * so this state machine is the whole oracle. */

static fly_precaution::ThermalFacts tf(uint32_t now, uint8_t diag, int8_t temp,
                                   bool homing = false) {
    fly_precaution::ThermalFacts f = {};
    f.now_ms = now;
    f.diag_present_mask = diag;
    f.mcu_temp_c = temp;
    f.homing_busy = homing;
    return f;
}

/* PR6: the hold must elapse before a register sample is requested. */
static int test_thermal_hold(void) {
    fly_precaution::ThermalState st;
    ASSERT(!fly_precaution::thermal_step(tf(100, 0x01, 25), &st).sample);
    ASSERT(!fly_precaution::thermal_step(tf(1099, 0x01, 25), &st).sample);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1100, 0x01, 25), &st);
    ASSERT(a.sample);
    ASSERT(!a.trip);
    ASSERT(!a.latched);
    return 0;
}

/* PR7: a held DIAG with OT/OTPW on the DIAG axis latches a thermal trip. */
static int test_thermal_classify_thermal(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x02, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x02, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x02, 0x00, 0x0F);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x02, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.latched);
    ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);
    return 0;
}

/* PR8: OT on any trusted axis is thermal, even when a different axis holds
 * DIAG (todo/15: the registers decide; a real overtemperature still stops
 * the board whatever the held line is doing). */
static int test_thermal_ot_any_trusted_axis(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x02, 0x00, 0x0F, 0x00);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);
    return 0;
}

/* PR9: a hot MCU classifies as thermal even without a driver OT bit. */
static int test_thermal_classify_mcu(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x00);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 85), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);
    return 0;
}

/* PR10: once latched it stays latched; only a fresh state clears it. */
static int test_thermal_latch_needs_power_cycle(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x01, 0x00, 0x0F, 0x00);
    ASSERT(fly_precaution::thermal_step(tf(1001, 0x01, 25), &st).trip);

    const fly_precaution::ThermalAction after =
        fly_precaution::thermal_step(tf(5000, 0x00, 25), &st);
    ASSERT(after.latched);
    ASSERT(!after.trip);

    fly_precaution::ThermalState fresh;
    const fly_precaution::ThermalAction boot =
        fly_precaution::thermal_step(tf(6000, 0x00, 25), &fresh);
    ASSERT(!boot.latched);
    ASSERT(!boot.trip);
    return 0;
}

/* PR11: a DIAG that clears before the hold restarts the timer. */
static int test_thermal_hold_restarts(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(100, 0x01, 25), &st);
    ASSERT(!fly_precaution::thermal_step(tf(900, 0x00, 25), &st).sample);
    ASSERT(!fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    ASSERT(!fly_precaution::thermal_step(tf(1999, 0x01, 25), &st).sample);
    ASSERT(fly_precaution::thermal_step(tf(2000, 0x01, 25), &st).sample);
    return 0;
}

/* PR12: OTPW on the DIAG axis is thermal; an invalid DRV_STATUS sample is
 * not trusted for the thermal classification. */
static int test_thermal_classify_otpw_and_validity(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x04, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x04, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x04, 0x0F);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x04, 25), &st);
    ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);

    fly_precaution::ThermalState st2;
    fly_precaution::thermal_step(tf(0, 0x04, 25), &st2);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x04, 25), &st2).sample);
    fly_precaution::thermal_sample(&st2, 0x04, 0x00, 0x00);
    const fly_precaution::ThermalAction b =
        fly_precaution::thermal_step(tf(1001, 0x04, 25), &st2);
    ASSERT(b.kind == fly_precaution::ThermalKind::DriverError);
    return 0;
}

/* PR13: the MCU threshold is inclusive at 85 and not at 84. Below it a
 * driver fault bit still stops the board as a driver error; at/above it the
 * event is thermal even with clean driver registers (todo/15). */
static int test_thermal_mcu_boundary(void) {
    {   // 84 C + a power-stage short bit: driver error, not thermal.
        fly_precaution::ThermalState st;
        fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
        ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
        fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x0F, 0x01);
        const fly_precaution::ThermalAction a =
            fly_precaution::thermal_step(tf(1001, 0x01, 84), &st);
        ASSERT(a.trip);
        ASSERT(a.kind == fly_precaution::ThermalKind::DriverError);
    }
    {   // 85 C + clean registers: the MCU decides; thermal.
        fly_precaution::ThermalState st;
        fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
        ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
        fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x0F, 0x00);
        const fly_precaution::ThermalAction a =
            fly_precaution::thermal_step(tf(1001, 0x01, 85), &st);
        ASSERT(a.trip);
        ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);
    }
    return 0;
}

/* PR14: only the four real axes count; a high nibble is not a DIAG. */
static int test_thermal_ignores_spare_bits(void) {
    fly_precaution::ThermalState st;
    ASSERT(!fly_precaution::thermal_step(tf(0, 0xF0, 25), &st).sample);
    ASSERT(!fly_precaution::thermal_step(tf(5000, 0xF0, 25), &st).sample);
    ASSERT(!st.timing);
    return 0;
}

/* PR15: after the sample is supplied the policy classifies, it does not ask
 * for a second sample. */
static int test_thermal_samples_once(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x01, 0x00, 0x0F, 0x00);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(!a.sample);
    ASSERT(a.trip);
    return 0;
}

/* PR16: during homing the DIAG is the endstop. A held level without a thermal
 * flag does not trip, but the sample still runs and re-arms, so an actual OT
 * during the search still trips. */
static int test_thermal_homing_rereads(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25, true), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25, true), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x0F);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25, true), &st);
    ASSERT(!a.trip);
    ASSERT(!a.latched);
    /* Re-armed: another hold asks for a fresh sample. */
    ASSERT(!fly_precaution::thermal_step(tf(1500, 0x01, 25, true), &st).sample);
    ASSERT(fly_precaution::thermal_step(tf(2001, 0x01, 25, true), &st).sample);
    fly_precaution::thermal_sample(&st, 0x01, 0x00, 0x0F);
    const fly_precaution::ThermalAction b =
        fly_precaution::thermal_step(tf(2002, 0x01, 25, true), &st);
    ASSERT(b.trip);
    ASSERT(b.kind == fly_precaution::ThermalKind::Thermal);
    return 0;
}

/* PR17: an OT bit from a failed read is not trusted. Outside homing the
 * board still stops (driver error); during homing the hold re-arms instead of
 * misreading it as the endstop. */
static int test_thermal_unfresh_not_trusted(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x01, 0x00, 0x00);  // OT bit, read failed
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_precaution::ThermalKind::DriverError);

    fly_precaution::ThermalState sh;
    fly_precaution::thermal_step(tf(0, 0x01, 25, true), &sh);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25, true), &sh).sample);
    fly_precaution::thermal_sample(&sh, 0x00, 0x00, 0x00);
    const fly_precaution::ThermalAction b =
        fly_precaution::thermal_step(tf(1001, 0x01, 25, true), &sh);
    ASSERT(!b.trip);
    ASSERT(!b.latched);
    ASSERT(!fly_precaution::thermal_step(tf(1500, 0x01, 25, true), &sh).sample);
    ASSERT(fly_precaution::thermal_step(tf(2001, 0x01, 25, true), &sh).sample);
    return 0;
}

/* PR18 (todo/15, bench 27 Dec): DIAG held high while the driver registers
 * read clean is a broken DIAG connection (jumper pulled / wiring), not a
 * driver fault. No trip, no latch, no power cycle: report the suspect axes.
 * The suspect clears when the line goes low and re-fires when it is pulled
 * again; while the line stays high the hold re-arms, so a later real fault
 * still trips. */
static int test_thermal_clean_diag_is_suspect(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x01, 0x00);  // valid, clean
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(!a.trip);
    ASSERT(!a.latched);
    ASSERT(a.suspect_set == 0x01);
    // Re-armed while the line stays high: another sample comes, still clean,
    // and the suspect is not re-reported (no log spam).
    ASSERT(!fly_precaution::thermal_step(tf(1500, 0x01, 25), &st).sample);
    ASSERT(fly_precaution::thermal_step(tf(2002, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x01, 0x00);
    const fly_precaution::ThermalAction b =
        fly_precaution::thermal_step(tf(2003, 0x01, 25), &st);
    ASSERT(!b.trip);
    ASSERT(b.suspect_set == 0);
    ASSERT(b.suspect_clear == 0);
    // Jumper back in: the line goes low, the suspect clears, no e-stop ever.
    const fly_precaution::ThermalAction c =
        fly_precaution::thermal_step(tf(3000, 0x00, 25), &st);
    ASSERT(c.suspect_clear == 0x01);
    ASSERT(!c.trip);
    // Pulled again: the full cycle reports again.
    fly_precaution::thermal_step(tf(4000, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(5000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x01, 0x00);
    const fly_precaution::ThermalAction d =
        fly_precaution::thermal_step(tf(5001, 0x01, 25), &st);
    ASSERT(!d.trip);
    ASSERT(d.suspect_set == 0x01);
    return 0;
}

/* PR19: a suspect axis is re-sampled, not parked: an OT that appears while
 * the line stays high upgrades to a real thermal trip. */
static int test_thermal_suspect_upgrades_to_trip(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x01, 0x00);
    ASSERT(!fly_precaution::thermal_step(tf(1001, 0x01, 25), &st).trip);
    // Re-armed; the next sample shows overtemperature on the same axis.
    ASSERT(fly_precaution::thermal_step(tf(2002, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x01, 0x00, 0x01, 0x00);
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(2003, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.latched);
    ASSERT(a.kind == fly_precaution::ThermalKind::Thermal);
    return 0;
}

/* PR20: non-thermal driver fault bits (power-stage shorts) on a trusted axis
 * still stop the board as a driver error, on the held axis or another one. */
static int test_thermal_fault_bits_still_trip(void) {
    fly_precaution::ThermalState st;   // fault on the held axis
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x0F, 0x04);  // s2vsa
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_precaution::ThermalKind::DriverError);

    fly_precaution::ThermalState st2;  // fault on another axis
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st2);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st2).sample);
    fly_precaution::thermal_sample(&st2, 0x00, 0x00, 0x0F, 0x02);  // s2gb, axis 1
    const fly_precaution::ThermalAction b =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st2);
    ASSERT(b.trip);
    ASSERT(b.kind == fly_precaution::ThermalKind::DriverError);
    return 0;
}

/* PR21: a sample that did not read is not trusted in either direction. A
 * clean-looking verdict from an unreadable register cannot prove the driver
 * healthy: the conservative driver-error stop stays (todo/15). */
static int test_thermal_unreadable_stops(void) {
    fly_precaution::ThermalState st;
    fly_precaution::thermal_step(tf(0, 0x01, 25), &st);
    ASSERT(fly_precaution::thermal_step(tf(1000, 0x01, 25), &st).sample);
    fly_precaution::thermal_sample(&st, 0x00, 0x00, 0x00, 0x00);  // read failed
    const fly_precaution::ThermalAction a =
        fly_precaution::thermal_step(tf(1001, 0x01, 25), &st);
    ASSERT(a.trip);
    ASSERT(a.kind == fly_precaution::ThermalKind::DriverError);
    ASSERT(a.suspect_set == 0);
    return 0;
}

static int reg_pr1 = add_test("PR1", test_guard_running_axis);
static int reg_pr2 = add_test("PR2", test_guard_non_running_axis);
static int reg_pr3 = add_test("PR3", test_guard_mixed_and_mask);
static int reg_pr4 = add_test("PR4", test_bootloader_all_stopped);
static int reg_pr5 = add_test("PR5", test_bootloader_waits_for_stop);
static int reg_pr6 = add_test("PR6", test_thermal_hold);
static int reg_pr7 = add_test("PR7", test_thermal_classify_thermal);
static int reg_pr8 = add_test("PR8", test_thermal_ot_any_trusted_axis);
static int reg_pr9 = add_test("PR9", test_thermal_classify_mcu);
static int reg_pr10 = add_test("PR10", test_thermal_latch_needs_power_cycle);
static int reg_pr11 = add_test("PR11", test_thermal_hold_restarts);
static int reg_pr12 = add_test("PR12", test_thermal_classify_otpw_and_validity);
static int reg_pr13 = add_test("PR13", test_thermal_mcu_boundary);
static int reg_pr14 = add_test("PR14", test_thermal_ignores_spare_bits);
static int reg_pr15 = add_test("PR15", test_thermal_samples_once);
static int reg_pr16 = add_test("PR16", test_thermal_homing_rereads);
static int reg_pr17 = add_test("PR17", test_thermal_unfresh_not_trusted);
static int reg_pr18 = add_test("PR18", test_thermal_clean_diag_is_suspect);
static int reg_pr19 = add_test("PR19", test_thermal_suspect_upgrades_to_trip);
static int reg_pr20 = add_test("PR20", test_thermal_fault_bits_still_trip);
static int reg_pr21 = add_test("PR21", test_thermal_unreadable_stops);
