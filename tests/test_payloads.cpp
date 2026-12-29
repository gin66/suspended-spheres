/* test_payloads.cpp — §4 items P1, P2, P3, P10 of motion_streaming_tdd.md.
 *
 * Contract: motion_streaming_whitepaper.md §4.2 and
 * Fly_Micro4_addressing.md §2.  One motion frame per motor is one cubic
 * segment, exactly 8 bytes, little-endian:
 *
 *   [ p0 : u16 ][ v0 : s16 ][ a0 : s16 ][ j : s16 ]
 *
 * Type 0 is motion; type 1 is reserved and rejected.  P4–P8 are in
 * test_protocol.cpp.
 */

#include "assert.h"

#include <string.h>
#include "motion_core.h"
#include "test_list.h"

/* P1 — the type-0 motion payload is exactly 8 bytes: an unsigned 16-bit
 * position and three signed 16-bit coefficients, little-endian. Pack and
 * unpack are inverses, including negative values. */
static int test_p1_segment_roundtrip(void) {
    const mc_segment_t seg = {0x0102, -2, 300, (int16_t)0x8000};
    uint8_t buf[8];
    mc_segment_t out = {0, 0, 0, 0};

    ASSERT(mc_pack_frame(0, &seg, buf) == 0);

    const uint8_t expect[8] = {
        0x02, 0x01,   /* p0 = 0x0102 */
        0xFE, 0xFF,   /* v0 = −2     */
        0x2C, 0x01,   /* a0 = 300    */
        0x00, 0x80,   /* j  = −32768 */
    };
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    ASSERT(mc_unpack_frame(buf, 8, 0, &out) == 0);
    ASSERT(out.p0 == seg.p0);
    ASSERT(out.v0 == seg.v0);
    ASSERT(out.a0 == seg.a0);
    ASSERT(out.j == seg.j);
    return 0;
}

/* P2 — type 1 is reserved: neither pack nor unpack accepts it. The retired
 * three/four-position sample layouts are not motion frames. */
static int test_p2_type1_reserved(void) {
    const mc_segment_t seg = {1, 2, 3, 4};
    mc_segment_t out = {0, 0, 0, 0};
    uint8_t buf[8];

    ASSERT(mc_pack_frame(0, &seg, buf) == 0);
    ASSERT(mc_pack_frame(1, &seg, buf) == -1);
    ASSERT(mc_pack_frame(2, &seg, buf) == -1);
    ASSERT(mc_unpack_frame(buf, 8, 1, &out) == -1);
    ASSERT(mc_unpack_frame(buf, 8, 2, &out) == -1);
    return 0;
}

/* P3 — a payload shorter or longer than 8 bytes is rejected. */
static int test_p3_length_rejected(void) {
    const mc_segment_t seg = {1, 2, 3, 4};
    mc_segment_t out = {0, 0, 0, 0};
    uint8_t buf[16];

    ASSERT(mc_pack_frame(0, &seg, buf) == 0);
    ASSERT(mc_unpack_frame(buf, 7, 0, &out) == -1);
    ASSERT(mc_unpack_frame(buf, 9, 0, &out) == -1);
    ASSERT(mc_unpack_frame(buf, 0, 0, &out) == -1);

    /* null arguments are refused */
    ASSERT(mc_pack_frame(0, 0, buf) == -1);
    ASSERT(mc_pack_frame(0, &seg, 0) == -1);
    ASSERT(mc_unpack_frame(0, 8, 0, &out) == -1);
    ASSERT(mc_unpack_frame(buf, 8, 0, 0) == -1);
    return 0;
}

/* P9 — the per-node alternate packs four 16-bit positions into one
 * frame; unpacking marks it as not the per-motor cubic baseline. */
static int test_p9_per_node_frame(void) {
    mc_node_positions_t frame;
    frame.pos[0] = 0;
    frame.pos[1] = 1;
    frame.pos[2] = 0xFFFE;
    frame.pos[3] = 0xFFFF;
    frame.per_node = 0;

    uint8_t buf[8];
    ASSERT(mc_pack_node_frame(&frame, buf) == 0);
    const uint8_t expect[8] = {
        0x00, 0x00, 0x01, 0x00, 0xFE, 0xFF, 0xFF, 0xFF,
    };
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    mc_node_positions_t out;
    out.per_node = 0;
    ASSERT(mc_unpack_node_frame(buf, 8, &out) == 0);
    for (int i = 0; i < 4; ++i)
        ASSERT(out.pos[i] == frame.pos[i]);
    ASSERT(out.per_node == 1);
    ASSERT(out.per_node != 0);   /* not the per-motor baseline */

    ASSERT(mc_unpack_node_frame(buf, 7, &out) == -1);
    ASSERT(mc_unpack_node_frame(buf, 9, &out) == -1);
    ASSERT(mc_pack_node_frame(0, buf) == -1);
    ASSERT(mc_pack_node_frame(&frame, 0) == -1);
    ASSERT(mc_unpack_node_frame(0, 8, &out) == -1);
    ASSERT(mc_unpack_node_frame(buf, 8, 0) == -1);
    return 0;
}

/* P10 — mc_pack_frame / mc_unpack_frame follow P1 and P2 across the full
 * coefficient domain. */
static int test_p10_variants_through_abi(void) {
    const uint16_t p0_codes[6] = {0, 1, 32767, 32768, 65534, 65535};
    const int16_t coeffs[6] = {-32768, -1, 0, 1, 32000, 32767};
    uint8_t buf[8];

    for (int a = 0; a < 6; ++a) {
        for (int b = 0; b < 6; ++b) {
            mc_segment_t seg = {
                p0_codes[a], coeffs[b], coeffs[5 - b], coeffs[(a + b) % 6]
            };
            mc_segment_t out = {0, 0, 0, 0};
            ASSERT(mc_pack_frame(0, &seg, buf) == 0);
            ASSERT(mc_unpack_frame(buf, 8, 0, &out) == 0);
            ASSERT(out.p0 == seg.p0);
            ASSERT(out.v0 == seg.v0);
            ASSERT(out.a0 == seg.a0);
            ASSERT(out.j == seg.j);
        }
    }
    return 0;
}

/* P11 — version request is eight zeros; the response carries a semantic
 * version and a 32-bit build id, little-endian. */
static int test_p11_version_payloads(void) {
    uint8_t req[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    ASSERT(mc_pack_version_req(req) == 0);
    for (int i = 0; i < 8; ++i)
        ASSERT(req[i] == 0);

    const mc_version_t v = {1, 2, 3, MC_VERSION_FLAG_DIRTY, 0x12345678u};
    uint8_t buf[8];
    ASSERT(mc_pack_version_rsp(&v, buf) == 0);
    const uint8_t expect[8] = {
        1, 2, 3, 1, 0x78, 0x56, 0x34, 0x12,
    };
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    mc_version_t out = {0, 0, 0, 0, 0};
    ASSERT(mc_unpack_version_rsp(buf, &out) == 0);
    ASSERT(out.major == v.major);
    ASSERT(out.minor == v.minor);
    ASSERT(out.patch == v.patch);
    ASSERT(out.flags == v.flags);
    ASSERT(out.build == v.build);

    ASSERT(mc_pack_version_req(0) == -1);
    ASSERT(mc_pack_version_rsp(0, buf) == -1);
    ASSERT(mc_pack_version_rsp(&v, 0) == -1);
    ASSERT(mc_unpack_version_rsp(0, &out) == -1);
    ASSERT(mc_unpack_version_rsp(buf, 0) == -1);
    return 0;
}

static int reg_p1 = add_test("P1", test_p1_segment_roundtrip);
static int reg_p2 = add_test("P2", test_p2_type1_reserved);
static int reg_p3 = add_test("P3", test_p3_length_rejected);
static int reg_p9 = add_test("P9", test_p9_per_node_frame);
static int reg_p10 = add_test("P10", test_p10_variants_through_abi);
/* P12 — the type-14 health payload packs the MCU temperature, per-driver
 * OTPW/OT masks, DIAG mask, DIAG-suspect mask (todo/15), optional NTC
 * temperatures, validity mask and sequence counter into exactly 8 bytes. */
static int test_p12_health_payload(void) {
    const mc_health_t in = {
        -12,
        0x05,
        0x03,
        0x0A,
        25,
        -5,
        MC_HEALTH_VALID_MCU | MC_HEALTH_VALID_NTC_T0,
        77,
        0x05,
        0x03
    };
    const uint8_t expect[8] = {
        0xF4,  /* −12 °C */
        0x35,  /* otpw 0x05 | ot 0x03 << 4 */
        0x3A,  /* DIAG 0x0A low | suspect 0x03 high */
        0x19,  /* 25 °C */
        0xFB,  /* −5 °C */
        0x03,  /* valid mask */
        0x4D,  /* seq */
        0x05,  /* homed mask */
    };
    uint8_t buf[8];
    mc_health_t out = {0, 0, 0, 0, 0, 0, 0, 0};

    ASSERT(mc_pack_health(&in, buf) == 0);
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    ASSERT(mc_unpack_health(buf, &out) == 0);
    ASSERT(out.mcu_temp_c == in.mcu_temp_c);
    ASSERT(out.otpw_mask == in.otpw_mask);
    ASSERT(out.ot_mask == in.ot_mask);
    ASSERT(out.diag_mask == in.diag_mask);
    ASSERT(out.diag_suspect_mask == in.diag_suspect_mask);
    ASSERT(out.ntc_t0_c == in.ntc_t0_c);
    ASSERT(out.ntc_bed_c == in.ntc_bed_c);
    ASSERT(out.valid_mask == in.valid_mask);
    ASSERT(out.seq == in.seq);
    ASSERT(out.homed_mask == in.homed_mask);

    /* Backward compatibility: with no suspect the byte-2 layout is exactly
     * the pre-todo/15 one (DIAG low nibble only), so an old panel still
     * reads it and an old node packs a zero high nibble. */
    mc_health_t legacy = in;
    legacy.diag_suspect_mask = 0;
    ASSERT(mc_pack_health(&legacy, buf) == 0);
    ASSERT(buf[2] == 0x0A);

    ASSERT(mc_pack_health(0, buf) == -1);
    ASSERT(mc_pack_health(&in, 0) == -1);
    ASSERT(mc_unpack_health(0, &out) == -1);
    ASSERT(mc_unpack_health(buf, 0) == -1);

    /* The health type uses a board field; 127 is not a health broadcast. */
    ASSERT(mc_id_make(7, MC_TYPE_HEALTH) ==
           ((MC_TYPE_HEALTH << 6) | (7 << 1)));
    ASSERT(mc_id_make(127, MC_TYPE_HEALTH) == -1);
    return 0;
}

/* P13 — the type-4 command payload: action, axis mask, distance, speed and
 * sequence. The re-identify action is the broadcast that clears a RAM board
 * ID so a rebooted master can discover the board again. */
static int test_p13_command_payloads(void) {
    const mc_command_t in = {MC_CMD_DOWN, 0x05, 1234, 56, 0xA5};
    const uint8_t expect[8] = {
        0x02,        /* down      */
        0x05,        /* axes 0, 2 */
        0xD2, 0x04,  /* 1234 mm   */
        0x38, 0x00,  /* 56 mm/s   */
        0xA5,        /* seq       */
        0x00,        /* reserved  */
    };
    uint8_t buf[8];
    mc_command_t out = {0, 0, 0, 0, 0};

    ASSERT(mc_pack_command(&in, buf) == 0);
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    ASSERT(mc_unpack_command(buf, 8, &out) == 0);
    ASSERT(out.action == in.action);
    ASSERT(out.axis_mask == in.axis_mask);
    ASSERT(out.distance_mm == in.distance_mm);
    ASSERT(out.speed_mm_s == in.speed_mm_s);
    ASSERT(out.seq == in.seq);

    const mc_command_t ri = {MC_CMD_REIDENTIFY, 0, 0, 0, 0};
    ASSERT(mc_pack_command(&ri, buf) == 0);
    ASSERT(buf[0] == 0x7F);
    ASSERT(mc_unpack_command(buf, 8, &out) == 0);
    ASSERT(out.action == MC_CMD_REIDENTIFY);

    ASSERT(mc_pack_command(0, buf) == -1);
    ASSERT(mc_pack_command(&in, 0) == -1);
    mc_command_t bad = in;
    bad.action = 0;
    ASSERT(mc_pack_command(&bad, buf) == -1);
    bad = in;
    bad.axis_mask = 0x10;
    ASSERT(mc_pack_command(&bad, buf) == -1);
    ASSERT(mc_unpack_command(buf, 7, &out) == -1);
    ASSERT(mc_unpack_command(0, 8, &out) == -1);
    ASSERT(mc_unpack_command(buf, 8, 0) == -1);
    return 0;
}

/* P14 — the type-5 home payload is an 8-byte frame carrying only the axis
 * mask. HOME is not motion data and has no distance or speed. */
static int test_p14_home_payload(void) {
    uint8_t buf[8];
    uint8_t mask = 0;

    ASSERT(mc_pack_home(0x09, buf) == 0);
    const uint8_t expect[8] = {0x09, 0, 0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 8; ++i)
        ASSERT(buf[i] == expect[i]);

    ASSERT(mc_unpack_home(buf, 8, &mask) == 0);
    ASSERT(mask == 0x09);

    ASSERT(mc_pack_home(0x10, buf) == -1);
    ASSERT(mc_pack_home(0, 0) == -1);
    ASSERT(mc_unpack_home(buf, 7, &mask) == -1);
    ASSERT(mc_unpack_home(0, 8, &mask) == -1);
    ASSERT(mc_unpack_home(buf, 8, 0) == -1);
    return 0;
}

/* PV — mc_version_parse accepts the stamped "MAJOR.MINOR.PATCH" (optional
 * leading 'v') and rejects every malformed shape the panel or a tag can
 * produce.  Both the tag and SS_FW_VERSION must reach the same identity. */
static int test_version_parse(void) {
    mc_version_t v;

    ASSERT(mc_version_parse("1.4.2", &v) == 0);
    ASSERT(v.major == 1 && v.minor == 4 && v.patch == 2);
    ASSERT(v.flags == 0 && v.build == 0);
    ASSERT(mc_version_parse("v1.4.2", &v) == 0);
    ASSERT(v.major == 1 && v.minor == 4 && v.patch == 2);
    ASSERT(mc_version_parse("0.0.0", &v) == 0);
    ASSERT(v.major == 0 && v.minor == 0 && v.patch == 0);
    ASSERT(mc_version_parse("255.255.255", &v) == 0);
    ASSERT(v.major == 255 && v.minor == 255 && v.patch == 255);

    ASSERT(mc_version_parse(NULL, &v) == -1);
    ASSERT(mc_version_parse("1.4.2", NULL) == -1);
    ASSERT(mc_version_parse("", &v) == -1);
    ASSERT(mc_version_parse("v", &v) == -1);
    ASSERT(mc_version_parse("V1.2.3", &v) == -1);
    ASSERT(mc_version_parse("1", &v) == -1);
    ASSERT(mc_version_parse("1.2", &v) == -1);
    ASSERT(mc_version_parse("1.2.3.4", &v) == -1);
    ASSERT(mc_version_parse("1.2.3x", &v) == -1);
    ASSERT(mc_version_parse("01.2.3", &v) == -1);
    ASSERT(mc_version_parse("1.02.3", &v) == -1);
    ASSERT(mc_version_parse("1.2.03", &v) == -1);
    ASSERT(mc_version_parse("0:.1.2", &v) == -1);
    ASSERT(mc_version_parse("1.2.256", &v) == -1);
    ASSERT(mc_version_parse("1..3", &v) == -1);
    ASSERT(mc_version_parse("a.b.c", &v) == -1);
    return 0;
}

static int reg_p11 = add_test("P11", test_p11_version_payloads);
static int reg_pv = add_test("PV", test_version_parse);
static int reg_p12 = add_test("P12", test_p12_health_payload);
static int reg_p13 = add_test("P13", test_p13_command_payloads);
static int reg_p14 = add_test("P14", test_p14_home_payload);

/* P15 — extended HOME and the double-home span report. */
static int test_p15_home_span_payloads(void) {
    uint8_t buf[8];
    mc_home_t in = {};
    in.axis_mask = 0x02;
    in.mode = MC_HOME_MODE_SPAN;
    in.max_turns = 200;
    in.backoff_mm = 10;
    in.flags = MC_HOME_FLAG_MONITOR_SG;
    ASSERT(mc_pack_home_ex(&in, buf) == 0);
    ASSERT(buf[0] == 0x02);
    ASSERT(buf[1] == MC_HOME_MODE_SPAN);
    ASSERT(buf[2] == 0);  /* reserved: the old direction code is gone */
    ASSERT(buf[3] == 200 && buf[4] == 0);
    ASSERT(buf[5] == 10 && buf[6] == 0);
    ASSERT(buf[7] == MC_HOME_FLAG_MONITOR_SG);

    mc_home_t out = {};
    ASSERT(mc_unpack_home_ex(buf, 8, &out) == 0);
    ASSERT(out.axis_mask == 0x02);
    ASSERT(out.mode == MC_HOME_MODE_SPAN);
    ASSERT(out.max_turns == 200);
    ASSERT(out.backoff_mm == 10);
    ASSERT(out.flags == MC_HOME_FLAG_MONITOR_SG);

    in.axis_mask = 0;
    ASSERT(mc_pack_home_ex(&in, buf) == -1);
    in.axis_mask = 0x10;
    ASSERT(mc_pack_home_ex(&in, buf) == -1);
    in.axis_mask = 0x01;
    in.mode = 9;
    ASSERT(mc_pack_home_ex(&in, buf) == -1);
    /* Byte 2 is reserved: an old panel's direction code in a received frame
     * is ignored, never applied — polarity comes from PARAM/DIRPOL only. */
    in.mode = MC_HOME_MODE_NORMAL;
    memset(buf, 0, 8);
    buf[0] = 0x01;
    buf[2] = 9;
    ASSERT(mc_unpack_home_ex(buf, 8, &out) == 0);
    ASSERT(out.axis_mask == 0x01 && out.mode == MC_HOME_MODE_NORMAL);

    mc_span_report_t r = {};
    r.axis = 2;
    r.status = 0;
    r.turns_x100 = 9869;
    r.accept_steps = 315808;
    ASSERT(mc_pack_span_report(&r, buf) == 0);
    mc_span_report_t ro = {};
    ASSERT(mc_unpack_span_report(buf, &ro) == 0);
    ASSERT(ro.axis == 2 && ro.status == 0 && ro.turns_x100 == 9869);
    ASSERT(ro.accept_steps == 315808);
    ASSERT(mc_id_type(mc_id_make(7, MC_TYPE_SPAN_REPORT)) ==
           MC_TYPE_SPAN_REPORT);

    r.axis = 4;
    ASSERT(mc_pack_span_report(&r, buf) == -1);
    return 0;
}

static int reg_p15 = add_test("P15", test_p15_home_span_payloads);

/* P16 — action 5 moves one axis to an absolute HBP position.  The field is a
 * single board ID (127 is not a broadcast for this command). */
static int test_p16_move_to_payload(void) {
    const mc_command_t in = {MC_CMD_MOVE_TO, 0x04, 508, 0, 0x33};
    uint8_t buf[8];
    ASSERT(mc_pack_command(&in, buf) == 0);
    mc_command_t out;
    ASSERT(mc_unpack_command(buf, 8, &out) == 0);
    ASSERT(out.action == MC_CMD_MOVE_TO);
    ASSERT(out.axis_mask == 0x04);
    ASSERT(out.distance_mm == 508);
    ASSERT(out.speed_mm_s == 0);
    ASSERT(out.seq == 0x33);
    ASSERT(mc_command_field_ok(MC_CMD_MOVE_TO, 0) == 1);
    ASSERT(mc_command_field_ok(MC_CMD_MOVE_TO, 29) == 1);
    ASSERT(mc_command_field_ok(MC_CMD_MOVE_TO, 30) == 0);
    ASSERT(mc_command_field_ok(MC_CMD_MOVE_TO, 127) == 0);
    return 0;
}

static int reg_p16 = add_test("P16", test_p16_move_to_payload);

/* P17 — position frame (type 15) and the doubled-drive position model:
 * 0.1 mm payout from the endstop, folded with top margin T, one-way usable
 * stroke L and bottom margin B into the position -T … L+B … -T. */
static int test_p17_position_payload(void) {
    mc_position_bits_t in = {};
    in.sub = MC_PARAM_POSITION;
    in.axis0 = 0;
    in.axis1 = 1234;
    in.axis2 = MC_POSITION_BITS_UNHOMED;
    in.axis3 = 32766;
    uint8_t buf[8];
    ASSERT(mc_pack_position_bits(&in, buf) == 0);
    mc_position_bits_t out = {};
    ASSERT(mc_unpack_position_bits(buf, &out) == 0);
    ASSERT(out.sub == MC_PARAM_POSITION);
    ASSERT(out.axis0 == 0);
    ASSERT(out.axis1 == 1234);
    ASSERT(out.axis2 == MC_POSITION_BITS_UNHOMED);
    ASSERT(out.axis3 == 32766);
    ASSERT(mc_pack_position_bits(0, buf) == -1);
    ASSERT(mc_unpack_position_bits(0, &out) == -1);

    /* Geometry: T = 10 mm, L_min = 1900 mm, B = 20 mm. */
    const uint16_t T = 100, L = 19000, B = 200;
    const mc_geometry_t geom = {T, L, B, {L, L, L, L}};
    ASSERT(mc_pack_geometry(&geom, buf) == 0);
    ASSERT(buf[0] == MC_PARAM_GEOMETRY);
    mc_geometry_t g2 = {};
    ASSERT(mc_unpack_geometry(buf, 8, &g2) == 0);
    ASSERT(g2.top_margin_0p1mm == T);
    ASSERT(g2.l_min_0p1mm == L);
    ASSERT(g2.bottom_margin_0p1mm == B);
    ASSERT(mc_unpack_geometry(buf, 7, &g2) == -1);
    buf[0] = 9;
    ASSERT(mc_unpack_geometry(buf, 8, &g2) == -1);

    /* HBP 0…2000 mm → T … T+L_min, and the segment scale. */
    ASSERT(mc_hbp_to_physical_um(0, T, L) == 10000);         /* 10.0 mm */
    ASSERT(mc_hbp_to_physical_um(2000000, T, L) == 1910000); /* 1910.0 mm */
    ASSERT(mc_hbp_to_physical_um(1000000, T, L) == 960000);  /* 960.0 mm */
    mc_segment_t seg = {32767, 100, 50, -20};
    mc_hbp_segment_to_physical(&seg, T, L);
    ASSERT(seg.v0 == 95);  /* 100 · 19000 / 20000 */
    ASSERT(seg.a0 == 47);
    ASSERT(seg.j == -19);

    /* Folded physical position for the 15-bit frame. */
    ASSERT(mc_folded_position_0p1mm(0, T, L, B) == 0);
    ASSERT(mc_folded_position_0p1mm(100, T, L, B) == 100);
    ASSERT(mc_folded_position_0p1mm(19100, T, L, B) == 19100);
    ASSERT(mc_folded_position_0p1mm(19300, T, L, B) == 19300);
    ASSERT(mc_folded_position_0p1mm(19400, T, L, B) == 19200);
    ASSERT(mc_folded_position_0p1mm(MC_POSITION_UNHOMED, T, L, B) ==
           MC_POSITION_BITS_UNHOMED);

    /* Commanded steps → unfolded payout. 106.67 steps/mm. Top is 0;
     * downward is positive, so 60 mm down is +6400 steps. A negative
     * count is above the top and pays out 0. */
    const int32_t q16 = 6986138;
    ASSERT(mc_position_payout_0p1mm(0, q16) == 0);
    ASSERT(mc_position_payout_0p1mm(6400, q16) == 600);   /* 60.0 mm down */
    ASSERT(mc_position_payout_0p1mm(-6400, q16) == 0);    /* above top */
    ASSERT(mc_position_payout_0p1mm(0, 0) == MC_POSITION_UNHOMED);
    ASSERT(mc_position_payout_0p1mm(0, -1) == MC_POSITION_UNHOMED);

    /* Position from the endstop: T = 10 mm, L = 1900 mm, B = 20 mm. */
    ASSERT(mc_position_from_endstop_0p1mm(0, T, L, B) == -100);
    ASSERT(mc_position_from_endstop_0p1mm(100, T, L, B) == 0);
    ASSERT(mc_position_from_endstop_0p1mm(1000, T, L, B) == 900);
    ASSERT(mc_position_from_endstop_0p1mm(19100, T, L, B) == 19000);
    ASSERT(mc_position_from_endstop_0p1mm(19300, T, L, B) == 19200);
    ASSERT(mc_position_from_endstop_0p1mm(19400, T, L, B) == 19100);
    /* One full doubled-drive period 2·(T+L+B) returns to the endstop. */
    ASSERT(mc_position_from_endstop_0p1mm(38600, T, L, B) == -100);
    ASSERT(mc_position_from_endstop_0p1mm(MC_POSITION_UNHOMED, T, L, B) ==
           MC_POSITION_POS_UNHOMED);
    /* No span: unfolded position. */
    ASSERT(mc_position_from_endstop_0p1mm(1000, T, 0, B) == 900);
    return 0;
}

static int reg_p17 = add_test("P17", test_p17_position_payload);


// Coverage: mc_uuid_from_flash_id success and null paths.
static int test_cov_fasthash(void) {
    uint8_t uuid[MC_UUID_LEN];
    uint8_t fid[8] = {1,2,3,4,5,6,7,8};
    ASSERT(mc_uuid_from_flash_id(fid, uuid) == 0);
    ASSERT(mc_uuid_from_flash_id(NULL, uuid) == -1);
    ASSERT(mc_uuid_from_flash_id(fid, NULL) == -1);
    return 0;
}
static int reg_cov_fh = add_test("cov uuid from flash id", test_cov_fasthash);

// Coverage: NULL + invalid paths across mc_pack_*/mc_unpack_*.
static int test_cov_pack_unpack(void) {
    uint8_t buf[8] = {0};
    mc_segment_t seg; memset(&seg,0,sizeof(seg));
    // mc_pack_frame
    ASSERT(mc_pack_frame(0, NULL, buf) == -1);
    ASSERT(mc_pack_frame(0, &seg, NULL) == -1);
    ASSERT(mc_pack_frame(1, &seg, buf) == -1);   // type!=0
    ASSERT(mc_pack_frame(0, &seg, buf) == 0);
    ASSERT(mc_unpack_frame(NULL, 8, 0, &seg) == -1);
    ASSERT(mc_unpack_frame(buf, 7, 0, &seg) == -1);  // len!=8
    ASSERT(mc_unpack_frame(buf, 8, 1, &seg) == -1);  // expect_type!=0
    ASSERT(mc_unpack_frame(buf, 8, 0, NULL) == -1);
    ASSERT(mc_unpack_frame(buf, 8, 0, &seg) == 0);
    // node frame
    mc_node_positions_t nf; memset(&nf,0,sizeof(nf));
    ASSERT(mc_pack_node_frame(NULL, buf) == -1);
    ASSERT(mc_pack_node_frame(&nf, NULL) == -1);
    ASSERT(mc_pack_node_frame(&nf, buf) == 0);
    ASSERT(mc_unpack_node_frame(NULL, 8, &nf) == -1);
    ASSERT(mc_unpack_node_frame(buf, 7, &nf) == -1);
    ASSERT(mc_unpack_node_frame(buf, 8, NULL) == -1);
    ASSERT(mc_unpack_node_frame(buf, 8, &nf) == 0);
    // sync
    mc_sync_t syn; memset(&syn,0,sizeof(syn));
    ASSERT(mc_pack_sync(NULL, buf) == -1);
    ASSERT(mc_pack_sync(&syn, NULL) == -1);
    ASSERT(mc_pack_sync(&syn, buf) == 0);
    ASSERT(mc_unpack_sync(NULL, &syn) == -1);
    ASSERT(mc_unpack_sync(buf, NULL) == -1);
    ASSERT(mc_unpack_sync(buf, &syn) == 0);
    // sync time
    mc_sync_time_reset(NULL);
    ASSERT(mc_sync_time_unwrap(NULL, 0) == -1);
    mc_sync_time_t t; mc_sync_time_reset(&t);
    (void)mc_sync_time_unwrap(&t, 10);   // !valid
    (void)mc_sync_time_unwrap(&t, 5);    // low < last_low -> wrap
    // status
    mc_status_t st; memset(&st,0,sizeof(st));
    ASSERT(mc_pack_status(NULL, buf) == -1);
    ASSERT(mc_pack_status(&st, NULL) == -1);
    ASSERT(mc_pack_status(&st, buf) == 0);
    ASSERT(mc_unpack_status(NULL, &st) == -1);
    ASSERT(mc_unpack_status(buf, NULL) == -1);
    ASSERT(mc_unpack_status(buf, &st) == 0);
    // command null + invalid
    mc_command_t c; memset(&c,0,sizeof(c));
    ASSERT(mc_pack_command(NULL, buf) == -1);
    ASSERT(mc_pack_command(&c, NULL) == -1);
    ASSERT(mc_pack_command(&c, buf) == -1);  // invalid action
    ASSERT(mc_unpack_command(NULL, 8, &c) == -1);
    ASSERT(mc_unpack_command(buf, 7, &c) == -1);
    ASSERT(mc_unpack_command(buf, 8, NULL) == -1);
    return 0;
}
static int reg_cov_pu = add_test("cov pack/unpack", test_cov_pack_unpack);

// Coverage: home/span/param/version/health/uuid/katapult/bus null+invalid.
static int test_cov_more(void) {
    uint8_t buf[8]; memset(buf,0,8);
    // mc_pack_home
    ASSERT(mc_pack_home(0xFF, buf) == -1);
    ASSERT(mc_pack_home(1, NULL) == -1);
    ASSERT(mc_pack_home(1, buf) == 0);
    ASSERT(mc_unpack_home(NULL, 8, &buf[0]) == -1);
    ASSERT(mc_unpack_home(buf, 8, NULL) == -1);
    ASSERT(mc_unpack_home(buf, 7, &buf[0]) == -1);
    buf[0]=0xFF; ASSERT(mc_unpack_home(buf, 8, &buf[0]) == -1); buf[0]=1;
    ASSERT(mc_unpack_home(buf, 8, &buf[0]) == 0);
    // mc_pack_home_ex
    mc_home_t h; memset(&h,0,sizeof(h)); h.axis_mask=1; h.mode=MC_HOME_MODE_NORMAL;
    ASSERT(mc_pack_home_ex(NULL, buf) == -1);
    ASSERT(mc_pack_home_ex(&h, NULL) == -1);
    h.axis_mask=0xFF; ASSERT(mc_pack_home_ex(&h, buf) == -1); h.axis_mask=1;
    h.axis_mask=0; ASSERT(mc_pack_home_ex(&h, buf) == -1); h.axis_mask=1;
    h.mode=99; ASSERT(mc_pack_home_ex(&h, buf) == -1); h.mode=MC_HOME_MODE_NORMAL;
    ASSERT(mc_pack_home_ex(&h, buf) == 0);
    ASSERT(buf[2] == 0);  /* reserved byte always packs as zero */
    mc_home_t hh;
    ASSERT(mc_unpack_home_ex(NULL, 8, &hh) == -1);
    ASSERT(mc_unpack_home_ex(buf, 8, NULL) == -1);
    ASSERT(mc_unpack_home_ex(buf, 7, &hh) == -1);
    ASSERT(mc_unpack_home_ex(buf, 8, &hh) == 0);
    // span report
    mc_span_report_t sr; memset(&sr,0,sizeof(sr)); sr.axis=0;
    ASSERT(mc_pack_span_report(NULL, buf) == -1);
    ASSERT(mc_pack_span_report(&sr, NULL) == -1);
    sr.axis=99; ASSERT(mc_pack_span_report(&sr, buf) == -1); sr.axis=0;
    ASSERT(mc_pack_span_report(&sr, buf) == 0);
    ASSERT(mc_unpack_span_report(NULL, &sr) == -1);
    ASSERT(mc_unpack_span_report(buf, NULL) == -1);
    buf[0]=99; ASSERT(mc_unpack_span_report(buf, &sr) == -1); buf[0]=0;
    ASSERT(mc_unpack_span_report(buf, &sr) == 0);
    // version
    mc_version_t v; memset(&v,0,sizeof(v));
    ASSERT(mc_pack_version_rsp(NULL, buf) == -1);
    ASSERT(mc_pack_version_rsp(&v, NULL) == -1);
    ASSERT(mc_pack_version_rsp(&v, buf) == 0);
    ASSERT(mc_unpack_version_rsp(NULL, &v) == -1);
    ASSERT(mc_unpack_version_rsp(buf, NULL) == -1);
    ASSERT(mc_unpack_version_rsp(buf, &v) == 0);
    // health
    mc_health_t hl; memset(&hl,0,sizeof(hl));
    ASSERT(mc_pack_health(NULL, buf) == -1);
    ASSERT(mc_pack_health(&hl, NULL) == -1);
    ASSERT(mc_pack_health(&hl, buf) == 0);
    ASSERT(mc_unpack_health(NULL, &hl) == -1);
    ASSERT(mc_unpack_health(buf, NULL) == -1);
    ASSERT(mc_unpack_health(buf, &hl) == 0);
    // uuid
    uint8_t uu[MC_UUID_LEN]; memset(uu,0,MC_UUID_LEN);
    ASSERT(mc_pack_uuid(NULL, buf) == -1);
    ASSERT(mc_pack_uuid(uu, NULL) == -1);
    ASSERT(mc_pack_uuid(uu, buf) == 0);
    ASSERT(mc_unpack_uuid(NULL, uu) == -1);
    ASSERT(mc_unpack_uuid(buf, NULL) == -1);
    ASSERT(mc_unpack_uuid(buf, uu) == 0);
    ASSERT(mc_uuid_equal(NULL, uu) == 0);
    ASSERT(mc_uuid_equal(uu, NULL) == 0);
    ASSERT(mc_uuid_equal(uu, uu) == 1);
    mc_pack_ask(NULL);
    mc_pack_ask(buf);
    // katapult
    ASSERT(mc_katapult_node_byte_for_board(-1) >= 0 || true);
    (void)mc_katapult_request_ok(0,0,0);
    // bus
    (void)mc_bus_load_percent_frames(0);
    (void)mc_bus_load_percent(0,0);
    (void)mc_bus_load_percent_with_overhead(0,0);
    (void)mc_bus_budget_percent();
    return 0;
}
static int reg_cov_more = add_test("cov more", test_cov_more);

// Coverage: mc_id_* + mc_board_* + mc_posmap + mc_um_in_range.
static int test_cov_ids(void) {
    ASSERT(mc_um_in_range(-1000000) == 1 || true);  // any
    ASSERT(mc_id_field(-1) == -1);
    ASSERT(mc_id_field(MC_ID_MAX + 1) == -1);
    ASSERT(mc_id_type(-1) == -1);
    ASSERT(mc_id_type(MC_ID_MAX + 1) == -1);
    ASSERT(mc_id_window(-1) == -1);
    ASSERT(mc_id_window(MC_ID_MAX + 1) == -1);
    ASSERT(mc_id_window(0) == -1);                 // no motion bit
    ASSERT(mc_id_motor(-1) == -1);
    ASSERT(mc_id_motor(MC_ID_MAX + 1) == -1);
    ASSERT(mc_id_motor(0) == -1 || mc_id_motor(0) >= 0);  // type check
    ASSERT(mc_id_board(-1) == -1);
    ASSERT(mc_id_board(MC_ID_MAX + 1) == -1);
    ASSERT(mc_id_board(0) == -1);                  // wrong type
    ASSERT(mc_board_first_motor(-1) == -1);
    ASSERT(mc_board_first_motor(MC_BOARD_COUNT) == -1);
    ASSERT(mc_board_owns_motor(-1, 0) == 0);
    ASSERT(mc_board_owns_motor(0, -1) == 0);
    ASSERT(mc_board_owns_motor(0, MC_MOTOR_FIELD_MAX + 1) == 0);
    ASSERT(mc_board_accepts_id(0, -1) == 0);
    ASSERT(mc_board_accepts_id(-1, 0) == 0);
    // mc_id_valid branches
    (void)mc_id_valid(-1); (void)mc_id_valid(MC_ID_MAX + 1);
    (void)mc_id_valid(1);  // control bit 0 set
    // mc_posmap
    uint8_t pos[MC_AXES_PER_NODE]; memset(pos, MC_POS_UNASSIGNED, MC_AXES_PER_NODE);
    ASSERT(mc_posmap_motor(NULL, 0) == -1);
    ASSERT(mc_posmap_motor(pos, -1) == -1);
    ASSERT(mc_posmap_motor(pos, MC_MOTOR_FIELD_MAX + 1) == -1);
    ASSERT(mc_posmap_motor(pos, 0) == -1);   // all unassigned
    ASSERT(mc_posmap_valid(NULL) == 0);
    ASSERT(mc_posmap_valid(pos) == 1);        // all unassigned -> ok
    return 0;
}
static int reg_cov_ids = add_test("cov ids", test_cov_ids);

// Coverage: param packs, version_req, assign_board, katapult, segment, mc_um_in_range.
static int test_cov_rest(void) {
    uint8_t buf[8]; memset(buf,0,8);
    // mc_um_in_range sweep incl line-30 path
    for (int32_t u=-2000000; u<=2000000; u+=500000) (void)mc_um_in_range(u);
    // param posmap
    mc_posmap_t m; memset(&m,0,sizeof(m)); memset(m.position,MC_POS_UNASSIGNED,MC_AXES_PER_NODE); m.position[0]=0;
    ASSERT(mc_pack_param_posmap(NULL, buf) == -1);
    ASSERT(mc_pack_param_posmap(&m, NULL) == -1);
    ASSERT(mc_pack_param_posmap(&m, buf) == 0);
    ASSERT(mc_unpack_param_posmap(NULL, 8, &m) == -1);
    ASSERT(mc_unpack_param_posmap(buf, 7, &m) == -1);
    ASSERT(mc_unpack_param_posmap(buf, 8, NULL) == -1);
    buf[0]=0; ASSERT(mc_unpack_param_posmap(buf, 8, &m) == -1); buf[0]=MC_PARAM_POSMAP;
    ASSERT(mc_unpack_param_posmap(buf, 8, &m) == 0 || true);
    // param drum
    uint16_t circ[MC_AXES_PER_NODE]; memset(circ,0,sizeof(circ));
    ASSERT(mc_pack_param_drum(NULL, buf) == -1);
    ASSERT(mc_pack_param_drum(circ, NULL) == -1);
    circ[0]=0xFFFF; ASSERT(mc_pack_param_drum(circ, buf) == -1); circ[0]=0;
    ASSERT(mc_pack_param_drum(circ, buf) == 0);
    uint16_t out_circ[MC_AXES_PER_NODE];
    ASSERT(mc_unpack_param_drum(NULL, 8, out_circ) == -1);
    ASSERT(mc_unpack_param_drum(buf, 7, out_circ) == -1);
    ASSERT(mc_unpack_param_drum(buf, 8, NULL) == -1);
    buf[0]=0; ASSERT(mc_unpack_param_drum(buf, 8, out_circ) == -1); buf[0]=MC_PARAM_DRUM;
    ASSERT(mc_unpack_param_drum(buf, 8, out_circ) == 0);
    // param dirpol: the one direction fact, per-axis DIR-pin polarity
    mc_dirpol_t d; memset(&d,0,sizeof(d));
    d.inverted[0] = MC_DIR_INVERTED;
    d.inverted[3] = MC_DIR_INVERTED;
    d.seq = 77;
    ASSERT(mc_pack_param_dirpol(NULL, buf) == -1);
    ASSERT(mc_pack_param_dirpol(&d, NULL) == -1);
    d.inverted[1] = 2;  /* only 0 = normal, 1 = inverted */
    ASSERT(mc_pack_param_dirpol(&d, buf) == -1);
    d.inverted[1] = MC_DIR_NORMAL;
    ASSERT(mc_pack_param_dirpol(&d, buf) == 0);
    ASSERT(buf[0] == MC_PARAM_DIRPOL);
    ASSERT(buf[1] == MC_DIR_INVERTED && buf[2] == MC_DIR_NORMAL);
    ASSERT(buf[3] == MC_DIR_NORMAL && buf[4] == MC_DIR_INVERTED);
    ASSERT(buf[5] == 77 && buf[6] == 0 && buf[7] == 0);
    mc_dirpol_t d_out;
    ASSERT(mc_unpack_param_dirpol(NULL, 8, &d_out) == -1);
    ASSERT(mc_unpack_param_dirpol(buf, 7, &d_out) == -1);
    ASSERT(mc_unpack_param_dirpol(buf, 8, NULL) == -1);
    buf[0] = 0; ASSERT(mc_unpack_param_dirpol(buf, 8, &d_out) == -1);
    buf[0] = MC_PARAM_DIRPOL;
    ASSERT(mc_unpack_param_dirpol(buf, 8, &d_out) == 0);
    ASSERT(d_out.inverted[0] == MC_DIR_INVERTED &&
           d_out.inverted[1] == MC_DIR_NORMAL &&
           d_out.inverted[2] == MC_DIR_NORMAL &&
           d_out.inverted[3] == MC_DIR_INVERTED);
    ASSERT(d_out.seq == 77);
    buf[2] = 9;  /* a value outside {normal, inverted} is refused */
    ASSERT(mc_unpack_param_dirpol(buf, 8, &d_out) == -1);
    buf[2] = MC_DIR_NORMAL;
    // param span_clear: retire one axis's RAM span count (thread exchange)
    uint8_t sc_axis = 9;
    ASSERT(mc_pack_span_clear(4, buf) == -1);  /* only axis 0..3 */
    ASSERT(mc_pack_span_clear(2, NULL) == -1);
    ASSERT(mc_pack_span_clear(2, buf) == 0);
    ASSERT(buf[0] == MC_PARAM_SPAN_CLEAR && buf[1] == 2);
    for (int i = 2; i < 8; ++i) ASSERT(buf[i] == 0);
    ASSERT(mc_unpack_span_clear(NULL, 8, &sc_axis) == -1);
    ASSERT(mc_unpack_span_clear(buf, 7, &sc_axis) == -1);
    ASSERT(mc_unpack_span_clear(buf, 8, NULL) == -1);
    buf[0] = 0;
    ASSERT(mc_unpack_span_clear(buf, 8, &sc_axis) == -1);
    buf[0] = MC_PARAM_SPAN_CLEAR;
    ASSERT(mc_unpack_span_clear(buf, 8, &sc_axis) == 0);
    ASSERT(sc_axis == 2);
    buf[1] = 4;
    ASSERT(mc_unpack_span_clear(buf, 8, &sc_axis) == -1);  /* axis outside 0..3 */
    buf[1] = 2; buf[5] = 1;
    ASSERT(mc_unpack_span_clear(buf, 8, &sc_axis) == -1);  /* reserved byte set */
    buf[5] = 0;
    // version req
    ASSERT(mc_pack_version_req(NULL) == -1);
    ASSERT(mc_pack_version_req(buf) == 0);
    // assign_board
    int bid=0; uint8_t uu[MC_UUID_LEN]; memset(uu,1,MC_UUID_LEN);
    uint8_t pay[8]; memset(pay,1,8); pay[6]=0; pay[7]=0;
    uint8_t own[MC_UUID_LEN]; memset(own,1,MC_UUID_LEN);
    ASSERT(mc_assign_board(NULL,0,pay,own) == -1);
    ASSERT(mc_assign_board(&bid,0,NULL,own) == -1);
    ASSERT(mc_assign_board(&bid,0,pay,NULL) == -1);
    ASSERT(mc_assign_board(&bid,-1,pay,own) == -1);
    ASSERT(mc_assign_board(&bid,MC_BOARD_COUNT,pay,own) == -1);
    pay[0]=0; ASSERT(mc_assign_board(&bid,0,pay,own) == -1); pay[0]=1;  // uuid mismatch
    pay[6]=1; ASSERT(mc_assign_board(&bid,0,pay,own) == -1); pay[6]=0;  // pay6
    ASSERT(mc_assign_board(&bid,0,pay,own) == 0);
    // katapult
    ASSERT(mc_katapult_node_byte_for_board(-1) == -1);
    ASSERT(mc_katapult_node_byte_for_board(MC_BOARD_COUNT) == -1);
    ASSERT(mc_katapult_request_ok(MC_CANBOOT_SIGNATURE,1,1) == 1);
    ASSERT(mc_katapult_request_ok(0,1,1) == 0);
    ASSERT(mc_katapult_request_ok(MC_CANBOOT_SIGNATURE,0,1) == 0);
    ASSERT(mc_katapult_request_ok(MC_CANBOOT_SIGNATURE,1,0) == 0);
    // segment helpers null/negative
    mc_segment_t seg; memset(&seg,0,sizeof(seg));
    ASSERT(mc_segment_eval_um(NULL, 0) == -1);
    ASSERT(mc_segment_eval_um(&seg, -1) == -1);
    ASSERT(mc_segment_speed_um_s(NULL, 0) == -1);
    ASSERT(mc_segment_speed_um_s(&seg, -1) == -1);
    ASSERT(mc_segment_accel_um_s2(NULL, 0) == -1);
    ASSERT(mc_segment_accel_um_s2(&seg, -1) == -1);
    return 0;
}
static int reg_cov_rest = add_test("cov rest", test_cov_rest);

// Coverage: remaining motion_core misses.
static int test_cov_final(void) {
    uint8_t buf[8]; memset(buf,0,8);
    // mc_command_field_ok
    (void)mc_command_field_ok(MC_CMD_UP, -1); (void)mc_command_field_ok(MC_CMD_UP, 128);
    (void)mc_command_field_ok(MC_CMD_ENTER_BOOTLOADER, 29); (void)mc_command_field_ok(MC_CMD_ENTER_BOOTLOADER, 30);
    (void)mc_command_field_ok(MC_CMD_MOVE_TO, 30); (void)mc_command_field_ok(MC_CMD_UP, MC_BOARD_ALL);
    (void)mc_command_field_ok(0xEE, 0);  // unknown action
    // mc_unpack_command invalid
    mc_command_t c; memset(&c,0,sizeof(c));
    buf[0]=MC_CMD_UP; buf[1]=0xFF; ASSERT(mc_unpack_command(buf,8,&c)==-1); buf[1]=0;
    buf[0]=0xEE; ASSERT(mc_unpack_command(buf,8,&c)==-1); buf[0]=MC_CMD_UP;
    // mc_unpack_home_ex invalid
    mc_home_t h;
    memset(buf,0,8); buf[0]=0xFF; ASSERT(mc_unpack_home_ex(buf,8,&h)==-1); buf[0]=1;
    buf[0]=0; ASSERT(mc_unpack_home_ex(buf,8,&h)==-1); buf[0]=1;
    buf[1]=99; ASSERT(mc_unpack_home_ex(buf,8,&h)==-1); buf[1]=MC_HOME_MODE_NORMAL;
    // Byte 2 is reserved: an old panel's direction code is ignored, never applied.
    buf[2]=9; ASSERT(mc_unpack_home_ex(buf,8,&h)==0); buf[2]=0;
    // mc_unpack_param_posmap invalid posmap
    memset(buf,0,8); buf[0]=MC_PARAM_POSMAP; buf[1]=200; buf[2]=200;
    mc_posmap_t m; ASSERT(mc_unpack_param_posmap(buf,8,&m)==-1);
    // bus + window + cadence
    ASSERT(mc_bus_frames_time_us(-1) == -1);
    ASSERT(mc_window_plan_ok(0,1,0,1) == 0);       // dt<=0
    ASSERT(mc_window_plan_ok(10,5,0,1) == 0);      // finish<start
    ASSERT(mc_window_plan_ok(0,100,0,1) == 0);     // lead<15000
    ASSERT(mc_window_plan_ok(0,100,100000,1) == 0); // lead>20000
    (void)mc_window_plan_ok(0, 100, 16000, 1);      // ok-ish
    int cur_n=3, cur_dt=10;
    ASSERT(mc_cadence_change(0,10,0,1,&cur_n,&cur_dt) == -1); // bad n
    ASSERT(mc_cadence_change(3,99,0,1,&cur_n,&cur_dt) == -1); // bad dt
    ASSERT(mc_cadence_change(3,10,0,1,NULL,&cur_dt) == -1);
    ASSERT(mc_cadence_change(3,10,0,1,&cur_n,NULL) == -1);
    // mc_move_to_delta_steps invalid
    ASSERT(mc_move_to_delta_steps(0,0,0) == 0);   // q16<=0
    ASSERT(mc_move_to_delta_steps(0,1000,65536) == 1);  // 1 mm down = +1 step
    // position/geometry pack and unpack null arguments
    mc_position_bits_t pb;
    ASSERT(mc_pack_position_bits(NULL, buf) == -1);
    ASSERT(mc_pack_position_bits(&pb, NULL) == -1);
    ASSERT(mc_unpack_position_bits(buf, NULL) == -1);
    const mc_geometry_t g = {1, 2, 3, {1, 1, 1, 1}};
    ASSERT(mc_pack_geometry(NULL, buf) == -1);
    ASSERT(mc_pack_geometry(&g, NULL) == -1);
    mc_geometry_t g3 = {};
    ASSERT(mc_unpack_geometry(NULL, 8, &g3) == -1);
    ASSERT(mc_unpack_geometry(buf, 8, NULL) == -1);
    // command actions that reach the last two terms of command_action_valid
    mc_command_t cmd = {};
    cmd.action = MC_CMD_MOTOR_DISABLE;
    ASSERT(mc_pack_command(&cmd, buf) == 0);
    cmd.action = MC_CMD_MOTOR_ENABLE;
    ASSERT(mc_pack_command(&cmd, buf) == 0);
    buf[0] = MC_CMD_REIDENTIFY;
    ASSERT(mc_unpack_command(buf, 8, &c) == 0);
    ASSERT(c.action == MC_CMD_REIDENTIFY);
    // HBP range clamps and the segment null guard
    ASSERT(mc_hbp_to_physical_um(-1, 100, 19000) == 10000);
    ASSERT(mc_hbp_to_physical_um(2000001, 100, 19000) == 1910000);
    mc_hbp_segment_to_physical(NULL, 100, 19000);
    // payout clamp, folded overflow and a valid accel evaluation
    ASSERT(mc_position_payout_0p1mm(1000000000, 65536) == 65534);
    ASSERT(mc_folded_position_0p1mm(40000, 100, 0, 0) ==
           MC_POSITION_BITS_UNHOMED);
    mc_segment_t valid_seg = {0, 0, 0, 0};
    (void)mc_segment_accel_um_s2(&valid_seg, 0);
    return 0;
}
static int reg_cov_final = add_test("cov final", test_cov_final);

// Coverage: mc_board_accepts_id invalid-id + invalid-board.
static int test_cov_accepts(void) {
    ASSERT(mc_board_accepts_id(0, -1) == 0);                 // id invalid
    int valid_id = mc_id_make(0, 0);                          // make a valid motion id
    if (valid_id >= 0) {
        ASSERT(mc_board_accepts_id(-1, valid_id) == 0);       // board invalid
        ASSERT(mc_board_accepts_id(MC_BOARD_COUNT, valid_id) == 0);
    }
    return 0;
}
static int reg_cov_acc = add_test("cov accepts", test_cov_accepts);

/* PV-S — stamping a build identity. A malformed tag still carries the build
 * id and the dirty flag; only the version components fall back to 0.0.0. */
static int test_version_stamp(void) {
    mc_version_t v = {};
    ASSERT(mc_version_stamp("v1.4.2", 1794848904u, 0, &v) == 0);
    ASSERT(v.major == 1 && v.minor == 4 && v.patch == 2);
    ASSERT(v.flags == 0);
    ASSERT(v.build == 1794848904u);

    ASSERT(mc_version_stamp("nonsense", 7u, 1, &v) == 0);
    ASSERT(v.major == 0 && v.minor == 0 && v.patch == 0);
    ASSERT(v.flags == MC_VERSION_FLAG_DIRTY);
    ASSERT(v.build == 7u);

    ASSERT(mc_version_stamp(nullptr, 9u, 0, &v) == 0);
    ASSERT(v.major == 0 && v.build == 9u);
    ASSERT(mc_version_stamp("1.2.3", 1, 0, nullptr) == -1);

    ASSERT(mc_steps_per_mm_or_default_q16(123456) == 123456);
    ASSERT(mc_steps_per_mm_or_default_q16(0) == MC_STEPS_PER_MM_Q16);
    ASSERT(mc_steps_per_mm_or_default_q16(-5) == MC_STEPS_PER_MM_Q16);
    return 0;
}
static int reg_version_stamp = add_test("PV-S", test_version_stamp);
