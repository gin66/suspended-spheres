/* test_playback_module.cpp — lib/playback public API over the host BSP. */

#include "assert.h"
#include "motion_core.h"
#include "playback.h"
#include "playback_bsp_pc.h"
#include "show_core/show_core.h"
#include "test_list.h"

namespace {

mc_segment_t zero_seg() {
    mc_segment_t s = {};
    return s;
}

mc_sync_t sync_at(uint32_t t_us, uint16_t dt_us) {
    mc_sync_t s = {};
    s.t_us_low = t_us;
    s.dt_us = dt_us;
    s.n = 1;
    s.seq = 0;
    return s;
}

// Feed one full one-window scene: sync at T-20 ms and four tag-0 frames.
void feed_window(int64_t t_start) {
    mc_sync_t sync = sync_at((uint32_t)t_start, 2000);
    playback_fake::now_us = t_start - SHOW_SYNC_LEAD_US;
    playback::on_sync(sync);
    for (int axis = 0; axis < 4; ++axis) {
        const mc_segment_t s = zero_seg();
        playback::on_motion(axis, 0, s);
    }
}

void set_full_posmap() {
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);
}

}  // namespace

static int test_begin_and_stop(void) {
    playback_fake::reset();
    playback::begin();
    ASSERT(!playback::active());
    ASSERT(playback::fault_flags() == 0);
    ASSERT(playback::buffer_depth() == 0);
    ASSERT(playback::last_seq() == 0);

    playback::on_motion(0, 3, zero_seg());  // buffer one frame
    playback_fake::now_us = 0;
    playback::poll();                        // not synced: just refresh depth
    ASSERT(playback::buffer_depth() == 1);

    playback::stop();
    ASSERT(playback_fake::decel_calls == 1);
    ASSERT(playback::buffer_depth() == 0);
    ASSERT(playback::fault_flags() == 0);

    playback::set_geometry(100, 19000);  // recorded for the physical mapping
    return 0;
}

static int test_on_motion_unowned_field(void) {
    playback_fake::reset();
    playback::begin();
    playback::on_motion(9, 3, zero_seg());  // field 9 -> no motor
    ASSERT(playback_fake::sine_stops == 1);
    ASSERT(playback_fake::enable_calls == 0);
    ASSERT(playback::buffer_depth() == 0);
    return 0;
}

static int test_on_motion_group_and_enable(void) {
    playback_fake::reset();
    playback::begin();
    playback::on_motion(1, 3, zero_seg());  // enables axis 1, no group yet
    ASSERT(playback_fake::enabled[1]);
    ASSERT(playback_fake::enable_calls == 1);

    // Tag 0 starts the group; a second tag-0 frame of the same window does
    // not finalize; the wrapped tag 0 (after tag 7) finalizes and sends one
    // MISS (todo/34: one finalize per 8-window cycle, not per tag-0 frame).
    playback::on_motion(1, 0, zero_seg());
    ASSERT(playback_fake::send_calls == 0);
    playback::on_motion(1, 0, zero_seg());
    ASSERT(playback_fake::send_calls == 0);
    for (int tag = 1; tag < 8; ++tag)
        playback::on_motion(1, (uint8_t)tag, zero_seg());
    playback::on_motion(1, 0, zero_seg());
    ASSERT(playback_fake::send_calls == 1);
    ASSERT(playback_fake::enable_calls == 1);  // already enabled
    return 0;
}

static int test_send_miss_failure(void) {
    playback_fake::reset();
    playback_fake::send_ok = false;
    playback::begin();
    playback::on_motion(0, 0, zero_seg());  // start group
    for (int tag = 1; tag < 8; ++tag)
        playback::on_motion(0, (uint8_t)tag, zero_seg());
    playback::on_motion(0, 0, zero_seg());  // wrapped -> finalize -> send fails
    ASSERT(playback_fake::send_calls == 1);
    ASSERT(!playback::active());
    return 0;
}

static int test_poll_before_sync(void) {
    playback_fake::reset();
    playback::begin();
    playback::on_motion(0, 3, zero_seg());
    playback_fake::now_us = 0;
    playback::poll();
    ASSERT(!playback::active());
    ASSERT(playback::buffer_depth() == 1);
    return 0;
}

static int test_poll_emits_chunks(void) {
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    feed_window(100000);
    playback_fake::enable_calls = 0;  // enabled during feed, not during poll

    playback_fake::now_us = 100000;
    playback::poll();
    ASSERT(playback::active());
    ASSERT(playback_fake::timed_calls == 4);  // one chunk, four active axes
    ASSERT(playback_fake::enable_calls == 0); // already enabled
    ASSERT(playback::last_seq() == 0);
    return 0;
}

static int test_poll_timed_chunk_failure(void) {
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    feed_window(100000);
    playback_fake::timed_rc = -1;

    playback_fake::now_us = 100000;
    playback::poll();
    ASSERT(!playback::active());
    ASSERT(playback::fault_flags() == MC_STATUS_FAULT_UNDERRUN);
    ASSERT(playback_fake::decel_calls == 1);
    return 0;
}

static int test_poll_sync_lost(void) {
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    feed_window(100000);
    playback_fake::now_us = 100000;
    playback::poll();
    ASSERT(playback::active());

    // Keep a pending frame so the engine still "has motion" while the master
    // goes silent.
    playback::on_motion(0, 3, zero_seg());
    playback_fake::now_us = 100000 + SHOW_SYNC_TIMEOUT_US + 1;
    playback::poll();
    ASSERT(!playback::active());
    ASSERT(playback::fault_flags() == MC_STATUS_FAULT_SYNC_LOST);
    ASSERT(playback_fake::decel_calls == 1);
    return 0;
}

static int test_faulted_ignores_input(void) {
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    feed_window(100000);
    playback_fake::now_us = 100000;
    playback::poll();
    playback::on_motion(0, 3, zero_seg());
    playback_fake::now_us = 100000 + SHOW_SYNC_TIMEOUT_US + 1;
    playback::poll();
    ASSERT(playback::fault_flags() != 0);

    const int syncs_before = playback_fake::sine_stops;
    playback::on_sync(sync_at(200000, 2000));
    playback::on_motion(0, 0, zero_seg());
    ASSERT(playback_fake::sine_stops == syncs_before);  // early return
    return 0;
}

static int reg_pm1 = add_test("PM1", test_begin_and_stop);
static int reg_pm2 = add_test("PM2", test_on_motion_unowned_field);
static int reg_pm3 = add_test("PM3", test_on_motion_group_and_enable);
static int reg_pm4 = add_test("PM4", test_send_miss_failure);
static int reg_pm5 = add_test("PM5", test_poll_before_sync);
static int reg_pm6 = add_test("PM6", test_poll_emits_chunks);
static int test_poll_queue_full_retries(void) {
    // Bench: moveTimed returned 1 (QueueFull) on a 2-step chunk and the show
    // latched UNDERRUN. 1 and 7 mean the queue is full right now; the same
    // chunk is retried on the next poll.
    const int busy_codes[] = {1, 7};
    for (int code : busy_codes) {
        playback_fake::reset();
        playback::begin();
        set_full_posmap();
        feed_window(100000);
        playback_fake::timed_rc = code;
        playback_fake::now_us = 100000;
        playback::poll();
        ASSERT(playback::fault_flags() == 0);
        ASSERT(playback_fake::decel_calls == 0);
        ASSERT(playback_fake::timed_calls == 1);

        playback_fake::timed_rc = 0;
        playback::poll();
        ASSERT(playback::fault_flags() == 0);
        ASSERT(playback::active());
        ASSERT(playback_fake::timed_calls >= 5);

        const int calls = playback_fake::timed_calls;
        playback::stop();
        playback::poll();
        ASSERT(playback_fake::timed_calls == calls);
    }
    return 0;
}

static int reg_pm7 = add_test("PM7", test_poll_timed_chunk_failure);
static int reg_pm7b = add_test("PM7b queue full retries", test_poll_queue_full_retries);
static int reg_pm8 = add_test("PM8", test_poll_sync_lost);
static int test_invalid_sync_faults(void) {
    playback_fake::reset();
    playback::begin();
    mc_sync_t bad = {};
    bad.dt_us = 0;  // show_node_sync rejects this
    playback::on_sync(bad);
    ASSERT(playback::fault_flags() == MC_STATUS_FAULT_UNDERRUN);
    ASSERT(playback_fake::decel_calls == 1);
    return 0;
}

static int test_motion_overflow_faults_and_poll_noop(void) {
    playback_fake::reset();
    playback::begin();
    for (int i = 0; i < SHOW_PENDING_RING; ++i) {
        playback::on_motion(0, 3, zero_seg());
    }
    ASSERT(playback::fault_flags() == 0);
    playback::on_motion(0, 3, zero_seg());  // one past the ring
    ASSERT(playback::fault_flags() == MC_STATUS_FAULT_UNDERRUN);

    playback_fake::decel_calls = 0;
    playback::poll();  // faulted: early return, no stop request
    ASSERT(playback_fake::decel_calls == 0);
    return 0;
}

static int test_depth_clamp(void) {
    playback_fake::reset();
    playback::begin();
    for (int i = 0; i < 200; ++i) playback::on_motion(0, 3, zero_seg());
    for (int i = 0; i < 100; ++i) playback::on_motion(1, 3, zero_seg());
    ASSERT(playback::fault_flags() == 0);
    playback_fake::now_us = 0;
    playback::poll();  // not synced; only refreshes depth
    ASSERT(playback::buffer_depth() == 255);
    return 0;
}

static int test_one_axis_chunk_enables(void) {
    playback_fake::reset();
    playback::begin();
    mc_posmap_t map = {};
    map.position[0] = 0;
    map.position[1] = MC_POS_UNASSIGNED;
    map.position[2] = MC_POS_UNASSIGNED;
    map.position[3] = MC_POS_UNASSIGNED;
    map.seq = 1;
    playback::set_posmap(map);

    mc_sync_t sync = sync_at(100000, 2000);
    playback_fake::now_us = 100000 - SHOW_SYNC_LEAD_US;
    playback::on_sync(sync);
    playback::on_motion(0, 0, zero_seg());

    playback_fake::enabled[0] = false;  // force the poll-time enable
    playback_fake::enable_calls = 0;
    playback_fake::now_us = 100000;
    playback::poll();
    ASSERT(playback::active());
    ASSERT(playback_fake::enable_calls == 1);
    ASSERT(playback_fake::enabled[0]);
    ASSERT(playback_fake::timed_calls == 1);  // only axis 0 in the mask
    return 0;
}

static int reg_pm9 = add_test("PM9", test_faulted_ignores_input);
static int reg_pm10 = add_test("PM10", test_invalid_sync_faults);
static int reg_pm11 = add_test("PM11", test_motion_overflow_faults_and_poll_noop);
static int reg_pm12 = add_test("PM12", test_depth_clamp);
static int reg_pm13 = add_test("PM13", test_one_axis_chunk_enables);

/* todo/34: a window carries one frame per axis, so window 0 delivers four
 * tag-0 frames — the group must finalize once per 8-window cycle (when an
 * axis wraps 7 -> 0), not once per tag-0 frame. The old code finalized on
 * every tag-0 frame: window 0's second-to-fourth axis finalized the group
 * three times, each with a single-axis mask; the bogus reports triggered
 * resends (including tag-0 frames that finalized again) — the resend storm
 * of the 30 Dec bench shows. A clean show must emit no any_miss report; a
 * genuinely dropped frame must be reported with its exact mask. */

// Drive one full group cycle: window 0 (tag 0, all four axes), then
// windows 1-7 (tags 1-7). drop_axis/drop_tag withhold one frame (-1 none).
void drive_group_cycle(int drop_axis, int drop_tag) {
    for (int axis = 0; axis < 4; ++axis) {
        if (axis == drop_axis && drop_tag == 0) continue;
        playback::on_motion(axis, 0, zero_seg());
    }
    for (int tag = 1; tag < 8; ++tag) {
        for (int axis = 0; axis < 4; ++axis) {
            if (axis == drop_axis && tag == drop_tag) continue;
            playback::on_motion(axis, (uint8_t)tag, zero_seg());
        }
    }
}

static int test_group_accounting_multi_axis(void) {
    /* Clean show: a full cycle finalizes nothing; the next window 0 wraps
     * and finalizes the first cycle exactly once, complete (no miss). */
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    drive_group_cycle(-1, -1);
    ASSERT(playback_fake::send_calls == 0);
    drive_group_cycle(-1, -1);
    ASSERT(playback_fake::send_calls == 1);
    ASSERT(playback_fake::last_out[0] == 0);       /* group 0 */
    ASSERT(playback_fake::last_out[6] == 0);       /* nothing missed */
    for (int i = 0; i < 4; ++i)
        ASSERT(playback_fake::last_out[2 + i] == 0xFF);

    /* A genuinely dropped frame (axis 2, tag 7): the wrap still finalizes
     * and the report carries the exact loss — the panel resends it. */
    playback_fake::reset();
    playback::begin();
    set_full_posmap();
    drive_group_cycle(2, 7);
    ASSERT(playback_fake::send_calls == 0);
    for (int axis = 0; axis < 4; ++axis)
        playback::on_motion(axis, 0, zero_seg());  /* next window 0 wraps */
    ASSERT(playback_fake::send_calls == 1);
    ASSERT(playback_fake::last_out[6] == 1);        /* any_miss */
    ASSERT(playback_fake::last_out[2 + 0] == 0xFF);
    ASSERT(playback_fake::last_out[2 + 1] == 0xFF);
    ASSERT(playback_fake::last_out[2 + 2] == 0x7F); /* the dropped tag */
    ASSERT(playback_fake::last_out[2 + 3] == 0xFF);
    return 0;
}

static int reg_pm14 = add_test("PM14", test_group_accounting_multi_axis);
