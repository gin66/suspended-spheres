/* test_diag_latch.cpp — the DIAG rising-edge latch is a policy module with
 * explicit state. There is no process-global latch: the caller (tmc2209)
 * owns one State, and read_reply polls the same instance through its Config.
 * These tests drive the module directly so the decision is host-covered. */

#include "assert.h"
#include "bsp.h"
#include "bsp_pc.h"
#include "diag_latch.h"
#include "test_list.h"

namespace {

struct FakeRegs {
    uint8_t pin;
    uint32_t events;
    uint32_t acks;
};

uint8_t fake_diag_pin(void* ctx, uint8_t) {
    return static_cast<FakeRegs*>(ctx)->pin;
}

uint32_t fake_irq_events(void* ctx, uint8_t) {
    return static_cast<FakeRegs*>(ctx)->events;
}

void fake_irq_ack(void* ctx, uint8_t, uint32_t events) {
    FakeRegs* r = static_cast<FakeRegs*>(ctx);
    r->acks += events;
    r->events &= ~events;
}

bsp::Ops fake_ops(FakeRegs& r) {
    bsp::Ops o = {};
    o.ctx = &r;
    o.diag_pin = fake_diag_pin;
    o.gpio_irq_events = fake_irq_events;
    o.gpio_irq_ack = fake_irq_ack;
    return o;
}

}  // namespace

/* Arming must not clear a latched trip. readRegister() arms before every
 * stop_on_diag read; if the arm dropped a trip latched earlier, the edge is
 * lost before it is ever taken and a stop is missed. Only take() clears. */
static int test_latch_survives_arm(void) {
    bsp_pc::clear();
    bsp_pc::set_diag_trip(true);

    diag_latch::State s;
    diag_latch::arm(s, 0);
    ASSERT(diag_latch::poll(s, bsp::ops()));
    diag_latch::arm(s, 0);
    ASSERT(diag_latch::take(s));
    ASSERT(!diag_latch::take(s));
    return 0;
}

/* A disarmed watch observes nothing, even with an edge in the register. */
static int test_disarmed_poll(void) {
    bsp_pc::clear();
    bsp_pc::set_diag_trip(true);

    diag_latch::State s;
    ASSERT(!diag_latch::poll(s, bsp::ops()));
    ASSERT(!diag_latch::take(s));
    diag_latch::arm(s, -1);
    ASSERT(!diag_latch::poll(s, bsp::ops()));
    return 0;
}

/* No edge bit: no latch. */
static int test_no_edge(void) {
    bsp_pc::clear();

    diag_latch::State s;
    diag_latch::arm(s, 0);
    ASSERT(!diag_latch::poll(s, bsp::ops()));
    ASSERT(!diag_latch::take(s));
    return 0;
}

/* An unmapped axis has no pin; the poll must not touch the register. */
static int test_unmapped_pin(void) {
    FakeRegs r = {0xFFu, bsp::kEdgeRise, 0};
    const bsp::Ops o = fake_ops(r);

    diag_latch::State s;
    diag_latch::arm(s, 1);
    ASSERT(!diag_latch::poll(s, o));
    ASSERT(r.acks == 0);
    ASSERT(!diag_latch::take(s));
    return 0;
}

/* A rising edge is acknowledged and latched once, even if the poll repeats. */
static int test_edge_ack_and_latch(void) {
    FakeRegs r = {3u, bsp::kEdgeRise, 0};
    const bsp::Ops o = fake_ops(r);

    diag_latch::State s;
    diag_latch::arm(s, 2);
    ASSERT(diag_latch::poll(s, o));
    ASSERT(r.acks == bsp::kEdgeRise);
    ASSERT(!diag_latch::poll(s, o));
    ASSERT(diag_latch::take(s));
    return 0;
}

static int reg_diag1 = add_test("DIAG1", test_latch_survives_arm);
static int reg_diag2 = add_test("DIAG2", test_disarmed_poll);
static int reg_diag3 = add_test("DIAG3", test_no_edge);
static int reg_diag4 = add_test("DIAG4", test_unmapped_pin);
static int reg_diag5 = add_test("DIAG5", test_edge_ack_and_latch);
