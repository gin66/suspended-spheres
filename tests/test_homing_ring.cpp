/* test_homing_ring.cpp — the SG trace ring and CSV row formatter
 * (lib/homing_trace). Pure host tests. */

#include "assert.h"
#include "homing_trace.h"
#include "test_list.h"

#include <string.h>

static int test_ring_capacity_and_wrap(void) {
    homing_trace::Entry storage[4];
    homing_trace::Ring ring(storage, 4);
    ASSERT(ring.capacity() == 4);
    ASSERT(ring.total() == 0);
    ASSERT(ring.kept() == 0);

    for (int i = 0; i < 6; ++i) {
        ring.push(homing_trace::Entry{i, (uint16_t)(100 + i),
                                      (uint16_t)(200 + i)});
    }
    ASSERT(ring.total() == 6);
    ASSERT(ring.kept() == 4);
    // Oldest first: entries 2, 3, 4, 5.
    for (uint32_t i = 0; i < 4; ++i) {
        ASSERT(ring.at(i).traveled == (int32_t)(i + 2));
        ASSERT(ring.at(i).sg == (uint16_t)(100 + i + 2));
        ASSERT(ring.at(i).thr == (uint16_t)(200 + i + 2));
    }

    ring.clear();
    ASSERT(ring.total() == 0 && ring.kept() == 0);
    ring.push(homing_trace::Entry{9, 8, 7});
    ASSERT(ring.kept() == 1);
    ASSERT(ring.at(0).traveled == 9);
    return 0;
}

static int test_ring_less_than_capacity(void) {
    homing_trace::Entry storage[4];
    homing_trace::Ring ring(storage, 4);
    ring.push(homing_trace::Entry{-1, 1, 2});
    ring.push(homing_trace::Entry{-2, 3, 4});
    ASSERT(ring.total() == 2 && ring.kept() == 2);
    ASSERT(ring.at(0).traveled == -1);
    ASSERT(ring.at(1).traveled == -2);
    return 0;
}

static int test_ring_empty_capacity(void) {
    homing_trace::Entry storage[1];
    homing_trace::Ring zero(storage, 0);
    zero.push(homing_trace::Entry{1, 2, 3});
    ASSERT(zero.total() == 0 && zero.kept() == 0);

    homing_trace::Ring null_ring(nullptr, 4);
    null_ring.push(homing_trace::Entry{1, 2, 3});
    ASSERT(null_ring.total() == 0 && null_ring.kept() == 0);
    return 0;
}

static int test_format_row(void) {
    char out[32];
    homing_trace::Entry e{123, 456, 789};
    uint32_t n = homing_trace::format_row(e, out, sizeof(out));
    ASSERT(n == 11);
    ASSERT(strcmp(out, "123,456,789") == 0);

    e = homing_trace::Entry{-5, 1, 2};
    n = homing_trace::format_row(e, out, sizeof(out));
    ASSERT(n == 6);
    ASSERT(strcmp(out, "-5,1,2") == 0);

    e = homing_trace::Entry{0, 0, 0};
    n = homing_trace::format_row(e, out, sizeof(out));
    ASSERT(n == 5);
    ASSERT(strcmp(out, "0,0,0") == 0);

    // cap must hold the text plus the terminator.
    e = homing_trace::Entry{123, 456, 789};
    ASSERT(homing_trace::format_row(e, out, 11) == 0);
    ASSERT(out[0] == '\0');
    ASSERT(homing_trace::format_row(e, out, 12) == 11);

    ASSERT(homing_trace::format_row(e, nullptr, 16) == 0);
    ASSERT(homing_trace::format_row(e, out, 0) == 0);
    return 0;
}

static int reg_hr1 = add_test("HR1", test_ring_capacity_and_wrap);
static int reg_hr2 = add_test("HR2", test_ring_less_than_capacity);
static int reg_hr3 = add_test("HR3", test_ring_empty_capacity);
static int reg_hr4 = add_test("HR4", test_format_row);
