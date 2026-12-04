/* test_stepper_core.cpp — the fixed-chunk retry loop (lib/stepper_core). */

#include "assert.h"
#include "stepper_core.h"
#include "test_list.h"

namespace {

int g_calls = 0;
int g_script[8] = {0};
int g_len = 0;

int attempt(void* ctx) {
    (void)ctx;
    const int code = g_calls < g_len ? g_script[g_calls] : 9;
    ++g_calls;
    return code;
}

stepper_core::AttemptKind classify(int code) {
    if (code == 0) return stepper_core::AttemptKind::Done;
    if (code == 1) return stepper_core::AttemptKind::Retry;
    return stepper_core::AttemptKind::Fail;
}

void arm(const int* codes, int n) {
    g_calls = 0;
    g_len = n;
    for (int i = 0; i < n; ++i) g_script[i] = codes[i];
}

}  // namespace

static int test_done_first(void) {
    const int codes[] = {0};
    arm(codes, 1);
    ASSERT(stepper_core::run(attempt, nullptr, classify, 4) == 0);
    ASSERT(g_calls == 1);
    return 0;
}

static int test_retry_then_done(void) {
    const int codes[] = {1, 0};
    arm(codes, 2);
    ASSERT(stepper_core::run(attempt, nullptr, classify, 4) == 0);
    ASSERT(g_calls == 2);
    return 0;
}

static int test_retry_then_fail_reports_code(void) {
    const int codes[] = {1, 1, 7};
    arm(codes, 3);
    ASSERT(stepper_core::run(attempt, nullptr, classify, 4) == 7);
    ASSERT(g_calls == 3);
    return 0;
}

static int test_exhausted(void) {
    const int codes[] = {1, 1, 1, 1, 1};
    arm(codes, 5);
    ASSERT(stepper_core::run(attempt, nullptr, classify, 4) ==
           stepper_core::kExhausted);
    ASSERT(g_calls == 4);
    return 0;
}

static int test_bad_arguments(void) {
    const int codes[] = {0};
    arm(codes, 1);
    ASSERT(stepper_core::run(attempt, nullptr, classify, 0) ==
           stepper_core::kExhausted);
    ASSERT(g_calls == 0);
    ASSERT(stepper_core::run(nullptr, nullptr, classify, 4) ==
           stepper_core::kExhausted);
    ASSERT(stepper_core::run(attempt, nullptr, nullptr, 4) ==
           stepper_core::kExhausted);
    ASSERT(g_calls == 0);
    return 0;
}

static int reg_sc1 = add_test("SC1", test_done_first);
static int reg_sc2 = add_test("SC2", test_retry_then_done);
static int reg_sc3 = add_test("SC3", test_retry_then_fail_reports_code);
static int reg_sc4 = add_test("SC4", test_exhausted);
static int reg_sc5 = add_test("SC5", test_bad_arguments);

namespace {

int g_order[4] = {};
int g_order_n = 0;
int32_t g_accel = 0;

void record_force_stop(void*) { g_order[g_order_n++] = 1; }
void record_resume(void*) { g_order[g_order_n++] = 2; }
void record_accel(void*, int32_t a) {
    g_order[g_order_n++] = 3;
    g_accel = a;
}

}  // namespace

/* SC6 — the abort sequence is force_stop then resume, the order the library
 * needs: forceStop drains queued steps, resumeCommands re-arms the next move. */
static int test_abort_order(void) {
    g_order_n = 0;
    stepper_core::AbortCalls calls;
    calls.ctx = nullptr;
    calls.force_stop = record_force_stop;
    calls.resume = record_resume;
    stepper_core::abort_axis(calls);
    ASSERT(g_order_n == 2);
    ASSERT(g_order[0] == 1 && g_order[1] == 2);

    g_order_n = 0;
    calls.force_stop = nullptr;
    stepper_core::abort_axis(calls);
    ASSERT(g_order_n == 1 && g_order[0] == 2);
    stepper_core::abort_axis(stepper_core::AbortCalls{});
    return 0;
}

/* SC7 — a decelerating stop is one negative moveByAcceleration, never a
 * positive acceleration that would keep the axis moving. */
static int test_decelerate_sign(void) {
    g_order_n = 0;
    g_accel = 0;
    stepper_core::DecelCalls calls;
    calls.ctx = nullptr;
    calls.move_by_acceleration = record_accel;
    stepper_core::decelerate_axis(calls, 4000);
    ASSERT(g_order_n == 1 && g_accel == -4000);
    stepper_core::decelerate_axis(stepper_core::DecelCalls{}, 4000);
    return 0;
}

/* SC8 — the FastAccelStepper moveTimed mapping: OK/MoveEmpty are done, the
 * two direction pauses retry, every other code fails. */
static int test_timed_classification(void) {
    using stepper_core::AttemptKind;
    ASSERT(stepper_core::classify_timed(stepper_core::kTimedOk) ==
           AttemptKind::Done);
    ASSERT(stepper_core::classify_timed(stepper_core::kTimedMoveEmpty) ==
           AttemptKind::Done);
    ASSERT(stepper_core::classify_timed(
               stepper_core::kTimedDirPin2msPauseAdded) == AttemptKind::Retry);
    ASSERT(stepper_core::classify_timed(
               stepper_core::kTimedDirChangePauseInjected) ==
           AttemptKind::Retry);
    ASSERT(stepper_core::classify_timed(1) == AttemptKind::Fail);
    ASSERT(stepper_core::classify_timed(-5) == AttemptKind::Fail);
    return 0;
}

static int reg_sc6 = add_test("SC6", test_abort_order);
static int reg_sc7 = add_test("SC7", test_decelerate_sign);
static int reg_sc8 = add_test("SC8", test_timed_classification);

