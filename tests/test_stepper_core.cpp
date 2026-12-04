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

