/* test_playlist.cpp — todo/20 Phase D (D3, D5): the panel's ordered animation
 * queue.  Pure data flow, exercised here without any platform. */

#include "assert.h"
#include "playlist.h"
#include "test_list.h"

/* D3 — add appends in order; a duplicate and a full queue are refused. */
static int test_pl_add_order(void) {
    playlist_t pl;
    playlist_init(&pl);
    ASSERT(playlist_empty(&pl));
    ASSERT(playlist_add(&pl, 3));
    ASSERT(playlist_add(&pl, 1));
    ASSERT(playlist_add(&pl, 4));
    ASSERT(playlist_count(&pl) == 3);
    ASSERT(playlist_at(&pl, 0) == 3);
    ASSERT(playlist_at(&pl, 1) == 1);
    ASSERT(playlist_at(&pl, 2) == 4);
    ASSERT(playlist_at(&pl, 3) == -1);
    /* Already queued — refused, order untouched. */
    ASSERT(!playlist_add(&pl, 1));
    ASSERT(playlist_count(&pl) == 3);
    /* Fill to the cap, then refuse one more. */
    for (int i = 0; i < PANEL_PLAYLIST_MAX - 3; ++i)
        ASSERT(playlist_add(&pl, 100 + i));
    ASSERT(playlist_count(&pl) == PANEL_PLAYLIST_MAX);
    ASSERT(!playlist_add(&pl, 999));
    ASSERT(!playlist_add(&pl, -1));
    return 0;
}

/* D3 — remove closes the gap and keeps the order. */
static int test_pl_remove(void) {
    playlist_t pl;
    playlist_init(&pl);
    playlist_add(&pl, 5);
    playlist_add(&pl, 6);
    playlist_add(&pl, 7);
    playlist_add(&pl, 8);
    ASSERT(playlist_remove(&pl, 6));
    ASSERT(playlist_count(&pl) == 3);
    ASSERT(playlist_at(&pl, 0) == 5);
    ASSERT(playlist_at(&pl, 1) == 7);
    ASSERT(playlist_at(&pl, 2) == 8);
    ASSERT(!playlist_remove(&pl, 99));  /* not queued */
    /* Draining to empty resets the queue. */
    ASSERT(playlist_remove(&pl, 5));
    ASSERT(playlist_remove(&pl, 7));
    ASSERT(playlist_remove(&pl, 8));
    ASSERT(playlist_empty(&pl));
    ASSERT(!playlist_remove(&pl, 5));
    return 0;
}

/* D3 — remove shifts the cursor so it still names the same logical item. */
static int test_pl_remove_cursor(void) {
    playlist_t pl;
    playlist_init(&pl);
    playlist_add(&pl, 1);
    playlist_add(&pl, 2);
    playlist_add(&pl, 3);
    ASSERT(playlist_start(&pl));
    ASSERT(playlist_advance(&pl, false) == 2);  /* cursor at item 1 (anim 2) */
    ASSERT(playlist_current(&pl) == 2);
    /* Remove the item before the current one: the cursor shifts left and
     * still names anim 2. */
    ASSERT(playlist_remove(&pl, 1));
    ASSERT(playlist_current(&pl) == 2);
    /* Remove the current item: the cursor lands on the item that closes over
     * the gap (anim 3). */
    ASSERT(playlist_remove(&pl, 2));
    ASSERT(playlist_current(&pl) == 3);
    /* Remove the last remaining item: the queue is empty, nothing current. */
    ASSERT(playlist_remove(&pl, 3));
    ASSERT(playlist_empty(&pl));
    ASSERT(playlist_current(&pl) == -1);
    return 0;
}

/* D3/D4 — current and next name the playing item and the prefill target. */
static int test_pl_current_next(void) {
    playlist_t pl;
    playlist_init(&pl);
    ASSERT(playlist_current(&pl) == -1);
    ASSERT(playlist_next(&pl) == -1);
    playlist_add(&pl, 10);
    playlist_add(&pl, 20);
    playlist_add(&pl, 30);
    ASSERT(playlist_start(&pl));
    ASSERT(playlist_current(&pl) == 10);
    ASSERT(playlist_next(&pl) == 20);  /* prefill target while 10 plays */
    ASSERT(playlist_advance(&pl, false) == 20);
    ASSERT(playlist_current(&pl) == 20);
    ASSERT(playlist_next(&pl) == 30);
    ASSERT(playlist_advance(&pl, false) == 30);
    ASSERT(playlist_next(&pl) == -1);  /* end of queue, no cycle */
    ASSERT(playlist_next_or_wrap(&pl, false) == -1);
    return 0;
}

/* D5 — cycle wraps to the head after the last item; without cycle the queue
 * exhausts. */
static int test_pl_cycle_wrap(void) {
    playlist_t pl;
    playlist_init(&pl);
    playlist_add(&pl, 1);
    playlist_add(&pl, 2);
    ASSERT(playlist_start(&pl));
    ASSERT(playlist_current(&pl) == 1);
    /* next_or_wrap in cycle mode names the head once the tail is reached. */
    ASSERT(playlist_advance(&pl, true) == 2);
    ASSERT(playlist_next_or_wrap(&pl, true) == 1);  /* wraps to the head */
    ASSERT(playlist_advance(&pl, true) == 1);       /* wrapped */
    ASSERT(playlist_current(&pl) == 1);
    ASSERT(playlist_advance(&pl, true) == 2);
    /* Without cycle the queue exhausts after the last item. */
    playlist_init(&pl);
    playlist_add(&pl, 1);
    playlist_add(&pl, 2);
    ASSERT(playlist_start(&pl));
    ASSERT(playlist_advance(&pl, false) == 2);
    ASSERT(playlist_advance(&pl, false) == -1);  /* exhausted */
    ASSERT(playlist_current(&pl) == -1);
    return 0;
}

/* D4 — advance on an empty queue is a no-op; start on empty fails. */
static int test_pl_empty(void) {
    playlist_t pl;
    playlist_init(&pl);
    ASSERT(!playlist_start(&pl));
    ASSERT(playlist_advance(&pl, true) == -1);
    ASSERT(playlist_advance(&pl, false) == -1);
    ASSERT(playlist_current(&pl) == -1);
    return 0;
}

static int reg_pl1 = add_test("PL1 queue add/remove/order", test_pl_add_order);
static int reg_pl2 = add_test("PL2 remove closes the gap", test_pl_remove);
static int reg_pl3 = add_test("PL3 remove keeps the cursor", test_pl_remove_cursor);
static int reg_pl4 = add_test("PL4 current and prefill target", test_pl_current_next);
static int reg_pl5 = add_test("PL5 cycle wraps, no-cycle exhausts", test_pl_cycle_wrap);
static int reg_pl6 = add_test("PL6 empty queue", test_pl_empty);