/* test_panel_stroke.cpp — todo/40 item 3 and todo/41 item 1: the panel
 * contract for the stroke rule.
 *
 * show_player.cpp and commission.cpp are ESP32-only (FreeRTOS, NVS,
 * commission, CAN) and are not compiled on the host; like test_show_player.cpp
 * they are read here as text and their load/start contract asserted. The
 * behavioural side of the rule lives in the shared cores: the span gate is
 * panel_core's pc_play_spans_complete (behaviour-tested in test_panel_core.cpp)
 * and the take extent comes from show_core's show_hbp_position_range
 * (behaviour-tested in test_show.cpp). What is asserted here is the wiring:
 *
 *   PS1 the panel still refuses a show when a motor it would move has no
 *       stored range (the todo/18 pre-play gate stays).
 *   PS2 a too-large take is no longer refused at the panel: the refusal is
 *       replaced by reporting the take extent to the fly, which scales the
 *       take down to the stroke (todo/41: the HBP file stays as authored).
 *   PS3 the gate is show-path only: a single-motor manual command (the MOTOR
 *       screen jog and move-to in commission.cpp) never consults it — with
 *       no range it runs as requested and a person supervises it.
 */

#include "assert.h"
#include "test_list.h"

#include <fstream>
#include <string>

#ifndef SHOW_PLAYER_CPP
#define SHOW_PLAYER_CPP "esp32gui/src/show_player.cpp"
#endif

#ifndef COMMISSION_CPP
#define COMMISSION_CPP "esp32gui/src/commission.cpp"
#endif

#ifndef MAIN_CPP
#define MAIN_CPP "esp32gui/src/main.cpp"
#endif

static std::string read_file(const char* path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

static bool has(const std::string& s, const char* needle) {
    return s.find(needle) != std::string::npos;
}

/* The body of load_file, from its signature to the next function. */
static std::string load_file_body(const std::string& src) {
    const size_t begin = src.find("bool load_file(const char *path");
    if (begin == std::string::npos) return std::string();
    const size_t end = src.find("bool start_transitions(", begin);
    if (end == std::string::npos) return std::string();
    return src.substr(begin, end - begin);
}

/* PS1 — the range refusal stays: every assigned motor needs the span the
 * last double-home stored; without it the run does not start. */
static int test_ps1_panel_refuses_without_range(void) {
    const std::string body = load_file_body(read_file(SHOW_PLAYER_CPP));
    ASSERT(!body.empty());
    ASSERT(has(body, "pc_play_spans_complete"));
    ASSERT(has(body, "double-home"));
    ASSERT(has(body, "run HOME x2"));
    return 0;
}

/* PS2 — the too-large-take refusal is replaced by the take extent report.
 * The fly owns the scale (motion_streaming_whitepaper.md, geometry): the
 * panel computes the take's true extent and sends it as PARAM/TAKE; it does
 * not refuse the load because the take is larger than the stroke. */
static int test_ps2_take_extent_reported_not_refused(void) {
    const std::string src = read_file(SHOW_PLAYER_CPP);
    const std::string body = load_file_body(src);
    ASSERT(!body.empty());
    /* The old refusal is gone. */
    ASSERT(!has(body, "show_hbp_fits_span"));
    ASSERT(!has(body, "outside span"));
    /* The take extent is computed and reported to the fly. */
    ASSERT(has(body, "show_hbp_position_range"));
    ASSERT(has(src, "commission_send_take_extent"));
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!comm.empty());
    ASSERT(has(comm, "commission_send_take_extent"));
    ASSERT(has(comm, "MC_PARAM_TAKE"));
    ASSERT(has(comm, "mc_pack_param_take"));
    return 0;
}

/* PS3 — the gate is show-path only. The single-motor manual commands of the
 * MOTOR screen (jog and move-to in commission.cpp) never consult the span
 * gate: with no range they run as requested and a person supervises them. */
static int test_ps3_manual_path_ungated(void) {
    const std::string src = read_file(SHOW_PLAYER_CPP);
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!src.empty() && !comm.empty());
    /* The gate appears once, in the show load path. */
    const std::string body = load_file_body(src);
    ASSERT(!body.empty());
    ASSERT(has(body, "pc_play_spans_complete"));
    /* Count its occurrences in show_player.cpp: exactly the one in load_file. */
    int count = 0;
    size_t at = 0;
    while ((at = src.find("pc_play_spans_complete", at)) != std::string::npos) {
        ++count;
        at += 1;
    }
    ASSERT(count == 1);
    /* The manual command path never sees it. */
    ASSERT(!has(comm, "pc_play_spans_complete"));
    return 0;
}

/* PS4 — thread exchange (NFR-MAINT-002): the MOTOR-screen clear removes one
 * axis's stored turn count, retires the node's RAM count and re-pushes the
 * geometry.  The geometry push must never substitute the global span for a
 * missing stored span — that would turn the clear into a 2000 mm stroke
 * (FR-MOT-017).  Red against a tree that deletes the panel number and then
 * pushes the global span as this axis's stroke. */
static int test_ps4_clear_span_pushes_no_range(void) {
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!comm.empty());
    /* The per-axis range decision is the host-tested panel_core function,
     * and the l_axis field carries its result — no l_min fallback. */
    ASSERT(has(comm, "pc_axis_range_0p1mm"));
    ASSERT(!has(comm, ": g.l_min_0p1mm"));
    /* The clear frame is sent to the node. */
    ASSERT(has(comm, "commission_clear_span"));
    ASSERT(has(comm, "mc_pack_span_clear"));
    /* The MOTOR-screen action clears the stored count, retires the node
     * count and re-pushes the geometry. */
    const std::string main_cpp = read_file(MAIN_CPP);
    ASSERT(!main_cpp.empty());
    ASSERT(has(main_cpp, "case 6:"));
    ASSERT(has(main_cpp, "span_store_set(node.board_id, (uint8_t)axis, 0)"));
    ASSERT(has(main_cpp, "commission_clear_span(node.board_id"));
    return 0;
}

/* PS5 — DISENGAGE: de-energise the selected axis so the operator can turn
 * the sphere by hand while aligning the grid, and retire the stored zero
 * behind it.  The hand-turned axis must end up with no range until a new
 * HOME / HOME x2 (FR-MOT-017): the same no-range chain as the CLEAR action.
 * Red against a tree that disables the motor but keeps the stored turn
 * count (the node would keep capping a home at a stale measurement), or
 * that disables every axis of the board instead of the selected one. */
static int test_ps5_disengage_clears_zero(void) {
    const std::string main_cpp = read_file(MAIN_CPP);
    ASSERT(!main_cpp.empty());
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!comm.empty());
    /* The MOTOR-screen action stops the axis first (a jog or home in
     * flight decelerates before the driver loses torque), de-energises the
     * selected axis only, then clears the stored turn count, retires the
     * node's RAM count and re-pushes the geometry. */
    const size_t begin = main_cpp.find("case 7:");
    ASSERT(begin != std::string::npos);
    const size_t end = main_cpp.find("default:", begin);
    ASSERT(end != std::string::npos && end > begin);
    const std::string body = main_cpp.substr(begin, end - begin);
    ASSERT(has(body, "commission_test_motor(node.uuid, (uint8_t)axis, SS_MOTOR_STOP"));
    ASSERT(has(body, "commission_disengage_axis(node.uuid"));
    ASSERT(has(body, "span_store_set(node.board_id, (uint8_t)axis, 0)"));
    ASSERT(has(body, "commission_clear_span(node.board_id"));
    ASSERT(has(body, "commission_send_geometry(node.board_id)"));
    /* The disengage frame is a single-axis MOTOR_DISABLE: the fly's
     * DisableAxes effect frees exactly the masked axis (host-proven in
     * test_fly_iterate.cpp FT3); the board's other axes stay energised. */
    ASSERT(has(comm, "commission_disengage_axis"));
    ASSERT(has(comm, "MC_CMD_MOTOR_DISABLE"));
    ASSERT(has(comm, "cmd.axis_mask = (uint8_t)(1u << axis)"));
    /* The panel's disengaged record is set on a sent frame and cleared
     * when the axis is re-energised (HOME, HOME x2, jog, move-to, PWR ON). */
    ASSERT(has(comm, "disengaged_mask"));
    ASSERT(has(comm, "commission_clear_disengaged"));
    return 0;
}

static int reg_ps1 = add_test(
    "PS1 panel refuses a show when a motor has no stored range",
    test_ps1_panel_refuses_without_range);
static int reg_ps2 = add_test(
    "PS2 a larger take is reported as take extent, not refused",
    test_ps2_take_extent_reported_not_refused);
static int reg_ps3 = add_test(
    "PS3 the span gate is show-path only; manual commands are ungated",
    test_ps3_manual_path_ungated);
static int reg_ps4 = add_test(
    "PS4 clearing a turn count pushes no range, never the global span",
    test_ps4_clear_span_pushes_no_range);
static int reg_ps5 = add_test(
    "PS5 disengage de-energises one axis and clears its stored zero",
    test_ps5_disengage_clears_zero);

/* PS6 — todo 42: the global L_min pushed in geometry and shown on SHOW is
 * the derived effective minimum, never the raw configured cap. */
static int test_ps6_effective_l_min_source(void) {
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!comm.empty());
    ASSERT(has(comm, "commission_effective_l_min_0p1mm"));
    ASSERT(has(comm, "pc_effective_l_min_0p1mm"));
    ASSERT(!has(comm, "g.l_min_0p1mm = (uint16_t)(span_store_span_mm()"));
    const std::string main_cpp = read_file(MAIN_CPP);
    ASSERT(has(main_cpp, "commission_effective_l_min_0p1mm"));
    ASSERT(has(main_cpp, "effective_l_min_cap_clamped"));
    return 0;
}
static int reg_ps6 = add_test(
    "PS6 effective L_min derived and shown from the pushed value",
    test_ps6_effective_l_min_source);
/* PS7 — todo 39: a node with no HOME ALL session must not claim an axis is
 * actively homing.  axis_active is 0xFF ("none") for every node at init and
 * when a node is discovered; otherwise axis 0 looks yellow (HOMING) and
 * masks a green homed tile after a serial double-home. */
static int test_ps7_axis_active_defaults_none(void) {
    const std::string comm = read_file(COMMISSION_CPP);
    ASSERT(!comm.empty());
    ASSERT(has(comm, "s_nodes[idx].board_id = -1;\n    s_nodes[idx].axis_active = 0xFF;"));
    ASSERT(has(comm, "std::memset(s_nodes, 0, sizeof(s_nodes));\n  s_count = 0;\n  for (int i = 0; i < SS_MAX_BOARDS; ++i) s_nodes[i].axis_active = 0xFF;"));
    return 0;
}
static int reg_ps7 = add_test(
    "PS7 axis_active defaults to none outside a HOME ALL session",
    test_ps7_axis_active_defaults_none);
