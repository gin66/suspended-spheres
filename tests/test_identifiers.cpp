/* test_identifiers.cpp — §3 of motion_streaming_tdd.md (I1–I10).
 *
 * Contract: Fly_Micro4_addressing.md §2 and §4.
 *   id = (field << 4) | type, 11-bit standard identifier only.
 *   Motor fields 0–62 and 64–120; board IDs 0–29; field 127 addresses all
 *   boards.  Field 63 belongs to Katapult's admin identifier 0x3F0.
 */

#include "assert.h"
#include "motion_core.h"
#include "test_list.h"

#include <initializer_list>

/* I1 — id construction, the bit-10 split and the 0…0x7FF domain. */
static int test_i1_make_and_range(void) {
    /* Control types: bit 10 = 0, type in [9:6], board in [5:1]. */
    for (int type : {1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14}) {
        const int id = mc_id_make(0, type);
        ASSERT(id >= 0 && (id & MC_MOTION_BIT) == 0);
        ASSERT(mc_id_type(id) == type);
        ASSERT(mc_id_valid(id) == 1);
    }
    /* Motion: bit 10 = 1. */
    ASSERT(mc_id_make(0, 0) == MC_MOTION_BIT);
    ASSERT(mc_id_motion(0, 0) == MC_MOTION_BIT);
    ASSERT(mc_id_motion(0, 7) == MC_MOTION_BIT + 7);
    ASSERT(mc_id_type(mc_id_make(0, 0)) == 0);
    /* Reserved types and out-of-map motion fields are rejected. */
    for (int type : {7, 15})
        ASSERT(mc_id_make(0, type) == -1);

    ASSERT(mc_id_make(5, 0) == (MC_MOTION_BIT | (5 << 3)));
    ASSERT(mc_id_make(120, 0) == (MC_MOTION_BIT | (120 << 3)));
    ASSERT(mc_id_make(63, 0) == -1);         /* Katapult 0x3F0 field */
    ASSERT(mc_id_make(29, 3) == ((3 << 6) | (29 << 1)));

    /* every constructed id stays in the 0…0x7FF 11-bit domain */
    for (int field = 0; field <= 127; field += 7)
        for (int type = 0; type <= 15; ++type)
            if (mc_id_make(field, type) >= 0)
                ASSERT(mc_id_make(field, type) <= 0x7FF);

    ASSERT(mc_id_valid(0x800) == 0);
    ASSERT(mc_id_valid(0xFFFFF) == 0);
    return 0;
}

/* I2 — type 0 carries a motor field 0…62 and 64…120; motor 0 is legal;
 * type 1 is the node-to-master SPAN_REPORT; field 63 and 121…127 are
 * rejected. */
static int test_i2_motion_field_rules(void) {
    ASSERT(mc_id_make(0, 0) == MC_MOTION_BIT);
    ASSERT(mc_id_valid(MC_MOTION_BIT) == 1);
    ASSERT(mc_id_make(1, 0) == (MC_MOTION_BIT | (1 << 3)));
    ASSERT(mc_id_valid(mc_id_make(62, 0)) == 1);
    ASSERT(mc_id_make(63, 0) == -1);
    ASSERT(mc_id_valid(0x3F0) == 0);         /* the Katapult admin id */
    ASSERT(mc_id_make(64, 0) == (MC_MOTION_BIT | (64 << 3)));
    ASSERT(mc_id_valid(mc_id_make(120, 0)) == 1);
    ASSERT(mc_id_make(121, 0) == -1);
    ASSERT(mc_id_make(127, 0) == -1);
    ASSERT(mc_id_make(0, 1) == (1 << 6));
    ASSERT(mc_id_make(5, 1) == ((1 << 6) | (5 << 1)));
    ASSERT(mc_id_make(30, 1) == -1);
    ASSERT(mc_id_make(MC_BOARD_ALL, 1) == -1);
    ASSERT(mc_id_valid(0x11) == 0);          /* control type 0 is reserved */
    ASSERT(mc_id_window(mc_id_motion(5, 3)) == 3);
    ASSERT(mc_id_motion(5, 8) == -1);
    ASSERT(mc_id_window(mc_id_make(5, 0)) == 0);
    return 0;
}

/* I3 — sync (type 2) requires field 0. */
static int test_i3_sync_field_zero(void) {
    ASSERT(mc_id_make(0, 2) == (2 << 6));
    ASSERT(mc_id_valid(2 << 6) == 1);
    ASSERT(mc_id_make(1, 2) == -1);
    ASSERT(mc_id_make(5, 2) == -1);
    return 0;
}

/* I4 — types 3–6 carry board 0…29 or 31 for every board; type 7 reserved. */
static int test_i4_board_types(void) {
    for (int type = 3; type <= 6; ++type) {
        ASSERT(mc_id_valid(mc_id_make(0, type)) == 1);     /* board 0 */
        ASSERT(mc_id_valid(mc_id_make(29, type)) == 1);    /* board 29 */
        ASSERT(mc_id_valid(mc_id_make(MC_BOARD_ALL, type)) == 1);
        ASSERT(mc_id_make(30, type) == -1);
    }
    ASSERT(mc_id_make(0, 7) == -1);
    ASSERT(mc_id_make(29, 7) == -1);
    return 0;
}

/* I5 — DISC/ASK require field 0; ASSIGN and MISS carry board 0…29. */
static int test_i5_commissioning_types(void) {
    ASSERT(mc_id_make(0, 8) == (8 << 6));
    ASSERT(mc_id_make(0, 11) == (11 << 6));
    ASSERT(mc_id_make(1, 8) == -1);
    ASSERT(mc_id_make(1, 11) == -1);

    ASSERT(mc_id_make(0, 10) == (10 << 6));
    ASSERT(mc_id_valid(mc_id_make(29, 10)) == 1);
    ASSERT(mc_id_make(30, 10) == -1);
    ASSERT(mc_id_make(MC_BOARD_ALL, 10) == -1);

    ASSERT(mc_id_make(0, 9) == (9 << 6));
    ASSERT(mc_id_make(5, 9) == ((9 << 6) | (5 << 1)));
    ASSERT(mc_id_make(29, 9) == ((9 << 6) | (29 << 1)));
    ASSERT(mc_id_make(30, 9) == -1);
    ASSERT(mc_id_make(MC_BOARD_ALL, 9) == -1);
    return 0;
}

/* I6 — types 12 and 13 carry board 0…29 or 127; types 1 and 14 carry board
 * 0…29; type 15 is reserved. */
static int test_i6_reserved_types(void) {
    /* VERSION_REQ reaches one board or all; the response and health do not. */
    ASSERT(mc_id_valid(mc_id_make(0, MC_TYPE_VERSION_REQ)) == 1);
    ASSERT(mc_id_valid(mc_id_make(29, MC_TYPE_VERSION_REQ)) == 1);
    ASSERT(mc_id_valid(mc_id_make(MC_BOARD_ALL, MC_TYPE_VERSION_REQ)) == 1);
    ASSERT(mc_id_make(30, MC_TYPE_VERSION_REQ) == -1);

    for (int type : {MC_TYPE_VERSION_RSP, MC_TYPE_HEALTH, MC_TYPE_SPAN_REPORT}) {
        ASSERT(mc_id_valid(mc_id_make(0, type)) == 1);
        ASSERT(mc_id_valid(mc_id_make(29, type)) == 1);
        ASSERT(mc_id_make(30, type) == -1);
        ASSERT(mc_id_make(MC_BOARD_ALL, type) == -1);
    }
    ASSERT(mc_id_make(0, 15) == -1);
    ASSERT(mc_id_make(5, 15) == -1);
    return 0;
}

/* I7 — motor 5/type 0 and board 5/type 3 are different identifiers; the
 * decoder reports the right entity kind. */
static int test_i7_decoder_entities(void) {
    int motor_id = mc_id_make(5, 0);
    int board_id = mc_id_make(5, 3);
    ASSERT(motor_id != board_id);

    ASSERT(mc_id_motor(motor_id) == 5);
    ASSERT(mc_id_motor(mc_id_make(0, 0)) == 0);
    ASSERT(mc_id_motor(mc_id_make(62, 0)) == 62);
    ASSERT(mc_id_motor(mc_id_make(64, 0)) == 64);
    ASSERT(mc_id_motor(mc_id_make(120, 0)) == 120);
    ASSERT(mc_id_motor(mc_id_make(63, 0)) == -1);
    ASSERT(mc_id_motor(board_id) == -1);

    ASSERT(mc_id_board(board_id) == 5);
    ASSERT(mc_id_board(mc_id_make(29, 6)) == 29);
    ASSERT(mc_id_board(mc_id_make(MC_BOARD_ALL, 4)) == MC_BOARD_ALL);
    ASSERT(mc_id_board(mc_id_make(5, 10)) == 5);
    ASSERT(mc_id_board(mc_id_make(5, MC_TYPE_VERSION_RSP)) == 5);
    ASSERT(mc_id_board(mc_id_make(5, MC_TYPE_HEALTH)) == 5);
    ASSERT(mc_id_board(motor_id) == -1);
    ASSERT(mc_id_board(mc_id_make(5, MC_TYPE_MISS)) == 5);
    ASSERT(mc_id_node(board_id) == 5);
    return 0;
}

/* I8 — board b owns the four motor fields for raw 4b … 4b+3.  The field
 * skips 63.  Boards outside 0–29 own nothing. */
static int test_i8_ownership_table(void) {
    for (int board = 0; board < 30; ++board)
        ASSERT(mc_board_first_motor(board) ==
               mc_raw_to_motor_field(4 * board));
    for (int m = 0; m <= 127; ++m) {
        int owners = 0;
        for (int board = 0; board < 30; ++board)
            if (mc_board_owns_motor(board, m))
                ++owners;
        ASSERT(owners == (mc_motor_field_valid(m) ? 1 : 0));
    }
    ASSERT(mc_board_first_motor(-1) == -1);
    ASSERT(mc_board_first_motor(30) == -1);
    ASSERT(mc_board_owns_motor(30, 0) == 0);
    ASSERT(mc_board_first_motor(0) == 0);
    ASSERT(mc_board_first_motor(15) == 60);
    ASSERT(mc_board_first_motor(29) == 117);
    ASSERT(mc_board_owns_motor(15, 60) == 1);
    ASSERT(mc_board_owns_motor(15, 61) == 1);
    ASSERT(mc_board_owns_motor(15, 62) == 1);
    ASSERT(mc_board_owns_motor(15, 64) == 1);
    ASSERT(mc_board_owns_motor(15, 63) == 0);
    ASSERT(mc_board_owns_motor(29, 120) == 1);
    ASSERT(mc_node_first_motor(0) == 0);
    ASSERT(mc_node_owns_motor(29, 120) == 1);
    return 0;
}

/* I9 — board b accepts motion for its four motors, frames addressed to
 * board b, field 127 on types 3–7 and 12, and field 0 on types 2, 8 and 11. */
static int test_i9_acceptance(void) {
    const int board = 3;
    const int first_raw = 4 * board;         /* 12, 13, 14, 15 */

    for (int m = 0; m <= 127; ++m) {
        int own = 0;
        for (int axis = 0; axis < 4; ++axis)
            if (mc_raw_to_motor_field(first_raw + axis) == m)
                own = 1;
        if (!mc_motor_field_valid(m))
            continue;
        ASSERT(mc_board_accepts_id(board, mc_id_make(m, 0)) == own);
    }
    ASSERT(mc_board_accepts_id(board, mc_id_make(12, 1)) == 0);

    for (int type = 3; type <= 6; ++type) {
        ASSERT(mc_board_accepts_id(board, mc_id_make(board, type)) == 1);
        ASSERT(mc_board_accepts_id(board, mc_id_make(MC_BOARD_ALL, type)) == 1);
        ASSERT(mc_board_accepts_id(board, mc_id_make(board + 1, type)) == 0);
        ASSERT(mc_board_accepts_id(board, mc_id_make(0, type)) ==
               (board == 0 ? 1 : 0));
    }

    for (int type : {2, 8, 11})
        ASSERT(mc_board_accepts_id(board, mc_id_make(0, type)) == 1);
    ASSERT(mc_board_accepts_id(board, mc_id_make(1, 2)) == 0);

    ASSERT(mc_board_accepts_id(board, mc_id_make(board, 10)) == 1);
    ASSERT(mc_board_accepts_id(board, mc_id_make(board + 1, 10)) == 0);

    ASSERT(mc_board_accepts_id(board, mc_id_make(board, 12)) == 1);
    ASSERT(mc_board_accepts_id(board, mc_id_make(MC_BOARD_ALL, 12)) == 1);
    ASSERT(mc_board_accepts_id(board, mc_id_make(board + 1, 12)) == 0);

    /* Type 14 is node → master telemetry; a board ignores received frames. */
    ASSERT(mc_board_accepts_id(board, mc_id_make(board, MC_TYPE_HEALTH)) == 0);

    ASSERT(mc_board_accepts_id(board, 0x800) == 0);
    ASSERT(mc_board_accepts_id(board, mc_id_make(5, 1)) == 0);
    ASSERT(mc_board_accepts_id(board, mc_id_make(30, 4)) == 0);
    ASSERT(mc_node_accepts_id(board, mc_id_make(first_raw, 0)) == 1);
    return 0;
}

/* I10 — property: for every valid motor field (type 0) exactly one board
 * accepts the frame; field 63 is not a motor and is accepted by none. */
static int test_i10_unique_acceptor_property(void) {
    for (int motor = 0; motor <= 127; ++motor) {
        int id = mc_id_make(motor, 0);
        int acceptors = 0;
        for (int board = 0; board < 30; ++board)
            if (mc_board_accepts_id(board, id))
                ++acceptors;
        ASSERT(acceptors == (mc_motor_field_valid(motor) ? 1 : 0));
    }
    return 0;
}

/* I11 — the canonical MC_TYPE_* constants are the wire type field, so the node
 * can decode with mc_id_type() and compare against them directly. */
static int test_i11_type_constants(void) {
    const int types[] = {
        MC_TYPE_MOTION,      MC_TYPE_SPAN_REPORT, MC_TYPE_SYNC,
        MC_TYPE_STATUS,      MC_TYPE_COMMAND,     MC_TYPE_HOME,
        MC_TYPE_PARAM,       MC_TYPE_FAULT,       MC_TYPE_DISC,
        MC_TYPE_MISS,        MC_TYPE_ASSIGN,      MC_TYPE_ASK,
        MC_TYPE_VERSION_REQ, MC_TYPE_VERSION_RSP, MC_TYPE_HEALTH,
    };
    const int expected[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
    for (unsigned i = 0; i < sizeof(types) / sizeof(types[0]); ++i) {
        ASSERT(types[i] == expected[i]);
        const int id = mc_id_make(0, types[i]);
        if (id >= 0) ASSERT(mc_id_type(id) == types[i]);
    }
    return 0;
}

static int reg_i1 = add_test("I1", test_i1_make_and_range);
static int reg_i2 = add_test("I2", test_i2_motion_field_rules);
static int reg_i3 = add_test("I3", test_i3_sync_field_zero);
static int reg_i4 = add_test("I4", test_i4_board_types);
static int reg_i5 = add_test("I5", test_i5_commissioning_types);
static int reg_i6 = add_test("I6", test_i6_reserved_types);
static int reg_i7 = add_test("I7", test_i7_decoder_entities);
static int reg_i8 = add_test("I8", test_i8_ownership_table);
static int reg_i9 = add_test("I9", test_i9_acceptance);
static int reg_i10 = add_test("I10", test_i10_unique_acceptor_property);
static int reg_i11 = add_test("I11", test_i11_type_constants);
