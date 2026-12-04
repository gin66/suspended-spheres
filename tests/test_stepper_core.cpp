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

/* ---------------------------------------------------------------------------
 * The accept/abort rebase contract (doc/motion_streaming_whitepaper.md §5.7).
 *
 * The double models one FastAccelStepper's contract semantics, not the
 * phase machine: getCurrentPosition suspends the call (a following move is
 * dropped), forceStopAndNewPosition stops the queue and drops the following
 * move, setCurrentPosition re-bases the command position without moving,
 * forceStop stops the generator and a following move is issued.
 * ------------------------------------------------------------------------- */

namespace {

struct ContractDouble {
    bool move_active = false;     // a move is in progress
    bool move_dropped = false;    // a forbidden call left the queue suspended
    int32_t position = 0;         // the commanded position counter
    uint32_t force_stop_calls = 0;
    uint32_t fsn_calls = 0;
    uint32_t set_position_calls = 0;
    uint32_t get_position_calls = 0;
    uint32_t resume_calls = 0;

    void force_stop() {
        ++force_stop_calls;
        move_active = false;      // the queue stops; commands stay admissible
    }
    void resume_commands() {
        ++resume_calls;           // re-arm the queue; does not re-issue a move
    }
    void set_position(int32_t p) {
        ++set_position_calls;
        position = p;             // the command position changes, nothing moves
    }
    int32_t get_position() {
        ++get_position_calls;
        if (move_active) {
            move_dropped = true;  // the call suspends; the following move is dropped
        }
        return position;
    }
    void force_stop_and_new_position(int32_t p) {
        ++fsn_calls;
        move_active = false;
        move_dropped = true;      // the queue stops; the following move is dropped
        position = p;
    }
    bool move(int32_t steps) {
        if (move_dropped) {
            return false;         // the move is dropped
        }
        move_active = true;
        position += steps;
        return true;
    }
};

void d_force_stop(void* ctx) {
    static_cast<ContractDouble*>(ctx)->force_stop();
}
void d_resume_commands(void* ctx) {
    static_cast<ContractDouble*>(ctx)->resume_commands();
}
void d_set_position(void* ctx, int32_t position) {
    static_cast<ContractDouble*>(ctx)->set_position(position);
}
int32_t d_get_position(void* ctx) {
    return static_cast<ContractDouble*>(ctx)->get_position();
}

const stepper_core::RebaseOps kRebaseOps = {
    d_force_stop, d_resume_commands, d_set_position, d_get_position};

}  // namespace

/* SC8 — each null op pointer is a no-op, not a crash. */
static int test_rebase_null_ops(void) {
    ContractDouble d;
    const stepper_core::RebaseOps no_force = {nullptr, d_resume_commands,
                                              d_set_position, d_get_position};
    stepper_core::stop_generator(no_force, &d);
    ASSERT(d.resume_calls == 0);
    ASSERT(d.force_stop_calls == 0);

    const stepper_core::RebaseOps no_resume = {d_force_stop, nullptr,
                                               d_set_position, d_get_position};
    stepper_core::stop_generator(no_resume, &d);
    ASSERT(d.force_stop_calls == 0);
    ASSERT(d.resume_calls == 0);

    const stepper_core::RebaseOps no_set = {d_force_stop, d_resume_commands,
                                            nullptr, d_get_position};
    stepper_core::rebase_position(no_set, &d, 42);
    ASSERT(d.set_position_calls == 0);
    return 0;
}

static int reg_sc8 = add_test("SC8 null rebase ops", test_rebase_null_ops);

/* The accept path: abort, rebase, then the backoff move must be issued.
 * This is the contract that b0beb9e and 703bf78 fixed by hand; it must fail
 * if the rebase is forceStopAndNewPosition or if the abort calls
 * getCurrentPosition. */
static int test_accept_rebase_backoff_move_issued(void) {
    ContractDouble d;
    d.move_active = true;           // the search move is running
    d.position = 1234;

    stepper_core::stop_generator(kRebaseOps, &d);
    stepper_core::rebase_position(kRebaseOps, &d, 0);   // the accepted stop

    ASSERT(d.force_stop_calls == 1);
    ASSERT(d.resume_calls == 1);
    ASSERT(d.set_position_calls == 1);
    ASSERT(d.get_position_calls == 0);
    ASSERT(d.fsn_calls == 0);
    ASSERT(d.position == 0);        // rebase zeroed the stop reference

    /* The backoff move is issued, not dropped. */
    ASSERT(d.move(-500));
    ASSERT(d.position == -500);
    return 0;
}

/* The two forbidden rebase choices are distinguishable by the double:
 * both leave the following move dropped. */
static int test_forbidden_choices_drop_backoff(void) {
    ContractDouble d1;
    d1.move_active = true;
    d1.force_stop_and_new_position(0);   // the wrong rebase choice
    d1.resume_commands();
    ASSERT(!d1.move(-500));              // the backoff is dropped

    ContractDouble d2;
    d2.move_active = true;
    (void)d2.get_position();             // the forbidden getCurrentPosition
    d2.force_stop();
    d2.resume_commands();
    ASSERT(!d2.move(-500));              // the backoff is dropped
    return 0;
}

static int reg_sc6 = add_test("SC6 accept rebase keeps backoff", test_accept_rebase_backoff_move_issued);
static int reg_sc7 = add_test("SC7 forbidden rebase choices drop backoff", test_forbidden_choices_drop_backoff);
