/* test_sg_ring.cpp — the 1 s SG ring, the deadband decision and the §3 stub
 * interaction. Times are the stub's now_ms (or the value passed directly to
 * the ring). */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "homing_core.h"
#include "test_list.h"
#include "tmc_regs.h"

namespace {

void fill_bucket(homing_core::SgRing* ring, uint16_t sg, uint32_t at_ms,
                 uint32_t* now) {
    homing_core::sg_ring_sample(ring, sg, at_ms);
    *now = at_ms + homing_core::kBucketMs;
    homing_core::sg_ring_roll(ring, *now);
}

int test_sg1_constants(void) {
    ASSERT(homing_core::kBucketMs * homing_core::kRingBuckets == 1000);
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    ASSERT(homing_core::sg_ring_roll(&ring, 100) == 0);
    const homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(90, 0);
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    return 0;
}

int test_sg2_average_and_boundary(void) {
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    homing_core::sg_ring_sample(&ring, 220, 0);
    homing_core::sg_ring_sample(&ring, 200, 9);
    ASSERT(homing_core::sg_ring_roll(&ring, 10) == 1);
    ASSERT(ring.buckets[0] == 210);
    homing_core::sg_ring_sample(&ring, 300, 10);
    ASSERT(homing_core::sg_ring_roll(&ring, 20) == 1);
    ASSERT(ring.buckets[1] == 300);
    return 0;
}

int test_sg3_one_write_then_hold(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    uint32_t now = 0;
    for (uint8_t i = 0; i < homing_core::kRingBuckets; ++i) {
        fill_bucket(&ring, 220, now, &now);
    }
    uint16_t delayed = 0;
    ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
    ASSERT(delayed == 220);
    uint8_t written = 90;
    homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(written, delayed);
    ASSERT(d.action == homing_core::SgthrsAction::Write);
    ASSERT(d.candidate == 55);
    ASSERT(tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, d.candidate));
    written = d.candidate;
    ASSERT(stub::reg_write_calls(0) == 1);
    for (uint8_t i = 0; i < 50; ++i) {
        fill_bucket(&ring, 220, now, &now);
        ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
        d = homing_core::sgthrs_decision(written, delayed);
        ASSERT(d.action == homing_core::SgthrsAction::Hold);
    }
    ASSERT(stub::reg_write_calls(0) == 1);
    return 0;
}

int test_sg4_deadband(void) {
    uint8_t written = 55;
    homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(written, 226);  // 57
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    d = homing_core::sgthrs_decision(written, 234);  // 59
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    d = homing_core::sgthrs_decision(written, 202);  // 51
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    d = homing_core::sgthrs_decision(written, 198);  // 50
    ASSERT(d.action == homing_core::SgthrsAction::Write);
    ASSERT(d.candidate == 50);
    return 0;
}

int test_sg5_open_bucket_not_threshold(void) {
    stub::reset();
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    uint32_t now = 0;
    for (uint8_t i = 0; i < homing_core::kRingBuckets; ++i) {
        fill_bucket(&ring, 220, now, &now);
    }
    homing_core::sg_ring_sample(&ring, 2, now);
    homing_core::sg_ring_roll(&ring, now + homing_core::kBucketMs);
    uint16_t delayed = 0;
    ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
    ASSERT(delayed == 220);
    homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(55, delayed);
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    ASSERT(stub::reg_write_calls(0) == 0);
    return 0;
}

int test_sg6_read_fail_does_not_enter(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    stub::set_sg(0, 500);
    stub::fail_next_read(0, 0x41);
    uint16_t sg = 0;
    ASSERT(ops.sg_read(ops.ctx, 0, false, &sg) ==
           fly_bsp::SgRead::ReadFail);
    homing_core::sg_ring_sample(&ring, 220, 0);
    homing_core::sg_ring_sample(&ring, 200, 9);
    ASSERT(ring.count == 2);
    ASSERT(ring.sum == 420);
    ASSERT(homing_core::sg_ring_roll(&ring, 10) == 1);
    ASSERT(ring.buckets[0] == 210);
    return 0;
}

int test_sg7_diag_abort_does_not_enter(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    homing_core::sg_ring_sample(&ring, 220, 0);
    stub::arm_diag_during_sg_read(0);
    uint16_t sg = 0;
    ASSERT(ops.sg_read(ops.ctx, 0, true, &sg) ==
           fly_bsp::SgRead::DiagAbort);
    ASSERT(ring.count == 1);
    ASSERT(ring.sum == 220);
    ASSERT(ops.diag_take(ops.ctx, 0));

    homing_core::Params p = {};
    p.max_travel_steps = 51200;
    p.timeout_ms = 90000;
    p.accel_blank_ms = 0;
    p.progress_timeout_ms = 2000;
    p.settle_steps = 0;
    p.decel_zone_steps = 1200;
    homing_core::State state;
    homing_core::reset(&state, 0);
    ASSERT(homing_core::evaluate(p, &state, 1, 1, 100, true, 300, 300) ==
           homing_core::Action::Accept);
    return 0;
}

int test_sg8_empty_bucket_holds(void) {
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    homing_core::sg_ring_sample(&ring, 220, 0);
    ASSERT(homing_core::sg_ring_roll(&ring, 10) == 1);
    ASSERT(homing_core::sg_ring_roll(&ring, 20) == 1);
    ASSERT(ring.buckets[0] == 220);
    ASSERT(ring.buckets[1] == 220);
    ASSERT(ring.buckets[1] != 0);
    return 0;
}

int test_sg9_no_decision_before_one_second(void) {
    stub::reset();
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    uint32_t now = 0;
    for (uint8_t i = 0; i < 99; ++i) {
        fill_bucket(&ring, 220, now, &now);
    }
    uint16_t delayed = 0;
    ASSERT(!homing_core::sg_ring_delayed(ring, &delayed));
    ASSERT(stub::reg_write_calls(0) == 0);
    ASSERT(delayed == 0);
    return 0;
}

int test_sg10_read_fault_every_second(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(0, 220);
    stub::set_read_fault_every(2);
    homing_core::SgRing ring;
    homing_core::sg_ring_reset(&ring);
    uint8_t written = 90;
    uint32_t now = 0;
    for (uint8_t i = 0; i < homing_core::kRingBuckets; ++i) {
        const uint32_t t0 = (uint32_t)i * homing_core::kBucketMs;
        for (uint8_t k = 0; k < 2; ++k) {
            uint16_t sg = 0;
            if (ops.sg_read(ops.ctx, 0, false, &sg) ==
                fly_bsp::SgRead::Ok) {
                homing_core::sg_ring_sample(&ring, sg, t0 + k * 5u);
            }
        }
        now = t0 + homing_core::kBucketMs;
        ASSERT(homing_core::sg_ring_roll(&ring, now) == 1);
    }
    uint16_t delayed = 0;
    ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
    ASSERT(delayed == 220);
    homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(written, delayed);
    ASSERT(d.action == homing_core::SgthrsAction::Write);
    stub::set_read_fault_every(0);
    ASSERT(tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, d.candidate));
    written = d.candidate;
    ASSERT(stub::reg_write_calls(0) == 1);
    for (uint8_t i = 0; i < 50; ++i) {
        fill_bucket(&ring, 220, now, &now);
        ASSERT(homing_core::sg_ring_delayed(ring, &delayed));
        d = homing_core::sgthrs_decision(written, delayed);
        ASSERT(d.action == homing_core::SgthrsAction::Hold);
    }
    ASSERT(stub::reg_write_calls(0) == 1);
    return 0;
}

int test_sg11_three_direct_decisions(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    uint8_t written = 90;
    stub::set_write_fault_every(1);

    homing_core::SgthrsDecision d =
        homing_core::sgthrs_decision(written, 220);
    ASSERT(d.action == homing_core::SgthrsAction::Write);
    ASSERT(d.candidate == 55);
    ASSERT(!tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, d.candidate));
    ASSERT(written == 90);
    ASSERT(stub::reg_write_calls(0) == 3);

    d = homing_core::sgthrs_decision(written, 358);
    ASSERT(d.action == homing_core::SgthrsAction::Hold);
    ASSERT(d.candidate == 90);
    ASSERT(stub::reg_write_calls(0) == 3);

    d = homing_core::sgthrs_decision(written, 200);
    ASSERT(d.action == homing_core::SgthrsAction::Write);
    ASSERT(d.candidate == 50);
    ASSERT(!tmc_regs::write_verified(ops, 0, tmc_regs::kSgthrs, d.candidate));
    ASSERT(stub::reg_write_calls(0) == 6);
    return 0;
}

int test_sg12_stop_on_diag_false(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(0, 180);
    stub::diag_edge(0);
    uint16_t sg = 0;
    ASSERT(ops.sg_read(ops.ctx, 0, false, &sg) == fly_bsp::SgRead::Ok);
    ASSERT(sg == 180);
    return 0;
}

int test_sg13_stop_on_diag_true(void) {
    stub::reset();
    const fly_bsp::Ops& ops = stub::ops();
    stub::set_sg(0, 180);
    stub::diag_edge(0);
    uint16_t sg = 1234;
    ASSERT(ops.sg_read(ops.ctx, 0, true, &sg) ==
           fly_bsp::SgRead::DiagAbort);
    ASSERT(sg == 1234);
    return 0;
}

}  // namespace

static int reg_sg1 = add_test("SG1", test_sg1_constants);
static int reg_sg2 = add_test("SG2", test_sg2_average_and_boundary);
static int reg_sg3 = add_test("SG3", test_sg3_one_write_then_hold);
static int reg_sg4 = add_test("SG4", test_sg4_deadband);
static int reg_sg5 = add_test("SG5", test_sg5_open_bucket_not_threshold);
static int reg_sg6 = add_test("SG6", test_sg6_read_fail_does_not_enter);
static int reg_sg7 = add_test("SG7", test_sg7_diag_abort_does_not_enter);
static int reg_sg8 = add_test("SG8", test_sg8_empty_bucket_holds);
static int reg_sg9 = add_test("SG9", test_sg9_no_decision_before_one_second);
static int reg_sg10 = add_test("SG10", test_sg10_read_fault_every_second);
static int reg_sg11 = add_test("SG11", test_sg11_three_direct_decisions);
static int reg_sg12 = add_test("SG12", test_sg12_stop_on_diag_false);
static int reg_sg13 = add_test("SG13", test_sg13_stop_on_diag_true);
