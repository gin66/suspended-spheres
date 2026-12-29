/* test_sine.cpp — lib/sine over the host BSP. */

#include "assert.h"
#include "sine.h"
#include "sine_bsp_pc.h"
#include "test_list.h"

namespace {

void reset() {
    sine::stop();  // module back to idle
    sine_fake::reset();
    /* FR-MOT-017: sine refuses without a stored range, so the default
     * bench state carries one (10 turns); S4 sets its own spans. */
    sine_fake::span = 10;
}

bool start_default(void) {
    return sine::start(0, 10, 2000, 80, 1);
}

sine::Snapshot snap() {
    sine::Snapshot s = {};
    sine::snapshot(&s);
    return s;
}

}  // namespace

static int test_begin(void) {
    reset();
    sine::begin();
    ASSERT(!sine::active());
    ASSERT(sine::faultFlags() == 0);
    const sine::Snapshot s = snap();
    ASSERT(s.axis == 0xFF);
    ASSERT(s.v_peak_mm_s == 0.0f);
    return 0;
}

static int test_rejections(void) {
    reset();
    ASSERT(start_default());
    ASSERT(!start_default());  // busy
    sine::stop();

    ASSERT(!sine::start(4, 10, 2000, 80, 1));
    ASSERT(!sine::start(0, 0, 2000, 80, 1));
    ASSERT(!sine::start(0, 10, 0, 80, 1));
    ASSERT(!sine::start(0, 10, 2000, 0, 1));
    ASSERT(!sine::start(0, 10, 2000, 80, 0));
    ASSERT(!sine::start(0, 10, 2000, 80, 101));
    ASSERT(!sine::start(0, 10, 99, 80, 1));
    ASSERT(!sine::start(0, 10, 60001, 80, 1));

    sine_fake::homing = true;
    ASSERT(!start_default());
    sine_fake::homing = false;
    sine_fake::playback = true;
    ASSERT(!start_default());
    sine_fake::playback = false;
    sine_fake::ready = false;
    ASSERT(!start_default());
    sine_fake::ready = true;
    sine_fake::running = true;
    ASSERT(!start_default());
    return 0;
}

static int test_amplitude_and_peak(void) {
    reset();
    sine_fake::micro[0] = 0;  // spm = 0
    ASSERT(!start_default());
    sine_fake::micro[0] = 16;
    ASSERT(!sine::start(0, 10000, 100, 80, 1));  // peak too high
    ASSERT(!sine::start(0, 1, 60000, 80, 100));  // total overflow
    return 0;
}

static int test_span_checks(void) {
    reset();
    sine_fake::span = 10;
    /* A negative position is above the top stop, so the start is refused. */
    sine_fake::pos = -5;
    ASSERT(!start_default());  // start is not below the top stop
    /* One turn of the 16-microstep spool is 1600 steps; a start at the
     * bottom end leaves no room and is refused. */
    sine_fake::pos = 1600;
    sine_fake::span = 1;
    ASSERT(!start_default());  // start at the stroke end
    sine_fake::span = 10;
    sine_fake::pos = 0;
    ASSERT(!sine::start(0, 300, 60000, 80, 1));  // amplitude too large
    ASSERT(start_default());                     // the default start is valid
    ASSERT(sine::active());
    return 0;
}

static int test_success_and_snapshot(void) {
    reset();
    ASSERT(start_default());
    const sine::Snapshot s = snap();
    ASSERT(s.active);
    ASSERT(s.axis == 0);
    ASSERT(s.chunk_us == 2000);
    ASSERT(s.chunk_total == 1000);
    ASSERT(sine_fake::enables == 1);
    ASSERT(sine_fake::enabled);
    ASSERT(sine::active());
    return 0;
}

static int test_last_chunk_rounding(void) {
    reset();
    // amp 79 / period 100 ms -> chunk 644 us, total 100000 us: drop the tail.
    ASSERT(sine::start(0, 79, 100, 80, 1));
    const sine::Snapshot s = snap();
    ASSERT(s.chunk_us == 644);
    ASSERT(s.chunk_total == 155);

    // Two cycles: the last chunk would overrun the total, so t1 clamps.
    sine::stop();
    ASSERT(sine::start(0, 79, 100, 80, 2));
    ASSERT(snap().chunk_total == 311);
    sine::poll();
    ASSERT(sine_fake::chunks == 311);
    return 0;
}

static int test_poll_timed_chunk_fault(void) {
    reset();
    ASSERT(start_default());
    sine_fake::chunk_rc = -1;
    sine::poll();
    ASSERT(!sine::active());
    ASSERT(sine::faultFlags() == 1);
    ASSERT(sine_fake::aborts == 1);
    return 0;
}

static int test_poll_queue_full(void) {
    reset();
    ASSERT(start_default());
    sine_fake::chunk_rc = 1;
    sine::poll();
    ASSERT(sine::active());
    ASSERT(sine_fake::chunks == 1);
    return 0;
}

static int test_poll_queues_all_and_finishes(void) {
    reset();
    ASSERT(start_default());
    sine_fake::running = true;
    sine::poll();
    ASSERT(sine::active());           // queued every chunk, still moving
    ASSERT(sine_fake::chunks == 1000);
    sine::poll();
    ASSERT(sine::active());           // running: not done
    sine_fake::running = false;
    sine::poll();
    ASSERT(!sine::active());          // stopped: done
    return 0;
}

static int test_stop_and_fault_flags(void) {
    reset();
    ASSERT(start_default());
    sine::stop();
    ASSERT(sine_fake::aborts == 1);
    ASSERT(!sine::active());
    ASSERT(sine::faultFlags() == 0);

    sine::stop();  // idle: no second abort
    ASSERT(sine_fake::aborts == 1);
    sine::poll();  // inactive: early return
    return 0;
}

/* S11: cancel drops the waveform but does not touch the axes; the thermal
 * path owns the decelerating stop. */
static int test_cancel_does_not_abort(void) {
    reset();
    ASSERT(start_default());
    ASSERT(sine::active());
    sine::cancel();
    ASSERT(!sine::active());
    ASSERT(sine_fake::aborts == 0);
    sine::stop();  // already idle: still no abort
    ASSERT(sine_fake::aborts == 0);
    return 0;
}

static int reg_s1 = add_test("S1", test_begin);
static int reg_s2 = add_test("S2", test_rejections);
static int reg_s3 = add_test("S3", test_amplitude_and_peak);
static int reg_s4 = add_test("S4", test_span_checks);
static int reg_s5 = add_test("S5", test_success_and_snapshot);
static int reg_s6 = add_test("S6", test_last_chunk_rounding);
static int reg_s7 = add_test("S7", test_poll_timed_chunk_fault);
static int reg_s8 = add_test("S8", test_poll_queue_full);
static int reg_s9 = add_test("S9", test_poll_queues_all_and_finishes);
static int reg_s10 = add_test("S10", test_stop_and_fault_flags);
static int reg_s11 = add_test("S11", test_cancel_does_not_abort);
