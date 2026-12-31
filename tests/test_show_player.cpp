/* test_show_player.cpp — todo/20 Phase D source contracts.
 *
 * show_player.cpp is ESP32-only (FreeRTOS, NVS, commission, CAN) and is not
 * compiled on the host; like test_workflow.cpp and the OTA/platformio scans
 * it is read here as text and its start contract asserted.  The behavioural
 * side of the change — a gapped first window converging from the seeded step
 * counter — is covered by the C1 and B-suite tests; what is asserted here is
 * that START stops pre-positioning the grid and instead hands a homed grid to
 * the Fly's general rule. */

#include "assert.h"
#include "test_list.h"

#include <fstream>
#include <string>

#ifndef SHOW_PLAYER_CPP
#define SHOW_PLAYER_CPP "esp32gui/src/show_player.cpp"
#endif

static std::string read_show_player(void) {
    std::ifstream f(SHOW_PLAYER_CPP, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

static bool has(const std::string &s, const char *needle) {
    return s.find(needle) != std::string::npos;
}

/* The body of start_transitions, from its signature to the next function. */
static std::string start_transitions_body(const std::string &src) {
    const size_t begin = src.find("bool start_transitions(void)");
    if (begin == std::string::npos) return std::string();
    const size_t end = src.find("void start_show(", begin);
    if (end == std::string::npos) return std::string();
    return src.substr(begin, end - begin);
}

/* D1 — START no longer pre-positions the grid.  The first-generation path
 * moved every ball to the HBP's first absolute position with a MOVE_TO per
 * axis and then blind-waited 2.2 s for the 2 s profile.  The general rule
 * (todo/20) converges from wherever the axis is, seeded from the step
 * counter, so START only has to confirm the grid is homed and begin
 * streaming window 0 with its sync. */
static int test_d1_no_move_to_start(void) {
    const std::string body = start_transitions_body(read_show_player());
    ASSERT(!body.empty());
    ASSERT(!has(body, "commission_move_to"));
    ASSERT(!has(body, "MC_CMD_MOVE_TO"));
    /* No blind wait for a pre-position profile. */
    ASSERT(!has(body, "pdMS_TO_TICKS(2200)"));
    /* The homing gate stays: an unhomed or unhealthy node still refuses the
     * start — the Fly seeds only homed axes (D5 / C1). */
    ASSERT(has(body, "homed_mask"));
    ASSERT(has(body, "start refused"));
    return 0;
}

/* D2 — the feed depth.  The node evaluates buffered frames D seconds ahead
 * (D3, D ≈ 4 s), so the panel must stream at least that far ahead; 5 s at the
 * 30 ms house window is ≈ 167 windows, under the Fly's 256-entry pending ring
 * and under the panel's own send-ahead cap. */
static int test_d2_feed_depth(void) {
    const std::string src = read_show_player();
    ASSERT(has(src, "kLookaheadUs = 5000000"));
    ASSERT(has(src, "kMaxAheadWindows = 192"));
    return 0;
}

static int reg_d1 = add_test("D1 start sends no MOVE_TO and no blind wait",
                             test_d1_no_move_to_start);
static int reg_d2 = add_test("D2 feed depth 5 s under the pending ring",
                             test_d2_feed_depth);

/* D3 — repeated takes stream continuously across the loop boundary, and the
 * panel makes no decision from loopability.  The old path tested whether the
 * take ended where it started (show_hbp_loopable): a non-loopable take was
 * reported "CYCLE ignored", and looping broadcast STOP and restarted after a
 * refill gap.  Now the panel streams the take with absolute window indices and
 * wraps the file window index; a take that does not end where it starts
 * crosses the boundary through the node's adjustment rule (the B-suite covers
 * that correction), so the panel neither gates nor warns on it. */
static int test_d3_repeat_no_stop_gap(void) {
    const std::string src = read_show_player();
    /* No STOP-based restart and no "CYCLE ignored" gating. */
    ASSERT(!has(src, "cycle restart"));
    ASSERT(!has(src, "CYCLE ignored"));
    /* The panel does not evaluate loopability at all. */
    ASSERT(!has(src, "show_hbp_loopable"));
    ASSERT(!has(src, "s_loopable"));
    /* Continuous streaming across the boundary. */
    ASSERT(has(src, "s_stream_limit"));
    ASSERT(has(src, "% s_hbp.window_count"));
    ASSERT(has(src, "repeat_same_take"));
    ASSERT(has(src, "s_next_frames & MC_WINDOW_MAX"));
    return 0;
}

static int reg_d3 = add_test("D3 repeat crosses the loop boundary without STOP or a loopability gate",
                             test_d3_repeat_no_stop_gap);

/* D4 — the motion feed sends every planned position (all 120 balls), not
 * only the assigned/owned ones, so the bench exercises the full 120-motor
 * CAN load. The active set still gates the homing check, seeding and resend. */
static int test_d4_all_positions_on_bus(void) {
    const std::string src = read_show_player();
    const size_t begin = src.find("/* 1. Send motion frames");
    const size_t end = src.find("/* 2. Send the sync", begin);
    ASSERT(begin != std::string::npos);
    ASSERT(end != std::string::npos);
    const std::string loop = src.substr(begin, end - begin);
    ASSERT(has(loop, "show_plan_window"));
    ASSERT(has(loop, "for (int i = 1; i < count; ++i)"));
    ASSERT(!has(loop, "ball_active"));
    return 0;
}

static int reg_d4 = add_test("D4 motion feed sends all 120 positions",
                             test_d4_all_positions_on_bus);