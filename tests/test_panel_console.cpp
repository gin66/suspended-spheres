/* test_panel_console.cpp — todo/35 bench-console source contract.
 *
 * panel_console.cpp is ESP32-only (Arduino Serial, FreeRTOS, the show player)
 * and is not compiled on the host; like test_show_player.cpp it is read here
 * as text and its bench contract asserted.  The verbs that drive a show from
 * serial — play, stop, cycle and the script runner — must exist and route to
 * the show player, and the whole console (them included) must stay behind
 * SS_BENCH_CONSOLE so the production image carries no replay code. */

#include "assert.h"
#include "test_list.h"

#include <fstream>
#include <string>

#ifndef PANEL_CONSOLE_CPP
#define PANEL_CONSOLE_CPP "esp32gui/src/panel_console.cpp"
#endif

static std::string read_panel_console(void) {
    std::ifstream f(PANEL_CONSOLE_CPP, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

static bool has(const std::string &s, const char *needle) {
    return s.find(needle) != std::string::npos;
}

/* PC1 — the serial show-control verbs exist and route to the show player.
 * `stop` is the bench's only way to halt a running animation (`press stop`
 * stops a single motor), and `cycle` sets the loop mode a repeat play uses.
 * The host supplies the timing: it sends `play`, waits, then sends `stop`;
 * the panel never waits on its own. */
static int test_pc1_show_control_verbs(void) {
    const std::string src = read_panel_console();
    ASSERT(!src.empty());
    ASSERT(has(src, "strcmp(cmd, \"play\")"));
    ASSERT(has(src, "strcmp(cmd, \"stop\")"));
    ASSERT(has(src, "strcmp(cmd, \"cycle\")"));
    ASSERT(has(src, "show_player_start("));
    ASSERT(has(src, "show_player_stop()"));
    ASSERT(has(src, "show_player_set_cycle("));
    return 0;
}

/* PC2 — the script runner exists, reads a checked-in script from the SD card
 * and refuses to nest. */
static int test_pc2_replay_runner(void) {
    const std::string src = read_panel_console();
    ASSERT(has(src, "strcmp(cmd, \"replay\")"));
    ASSERT(has(src, "command_replay"));
    ASSERT(has(src, "s_replaying"));
    ASSERT(has(src, "/sdcard/scripts/"));
    return 0;
}

/* PC4 — the host-provided transfer: `put <name>` receives script lines over
 * serial into /sdcard/scripts/<name> until a lone '.' line, so a checked-in
 * script (tools/bench_scripts/) can be pushed verbatim and replayed without
 * opening the SD card. */
static int test_pc4_put_transfer(void) {
    const std::string src = read_panel_console();
    ASSERT(has(src, "strcmp(cmd, \"put\")"));
    ASSERT(has(src, "s_put_active"));
    ASSERT(has(src, "s_put_file"));
    ASSERT(has(src, "/sdcard/scripts/%s"));
    /* The terminator is a lone '.' line, and the received bytes are echoed
     * so the serial log reconstructs the transfer. */
    ASSERT(has(src, "s_line[0] == '.'"));
    ASSERT(has(src, "put %s done"));
    return 0;
}

/* PC3 — the entire console, bench verbs included, is behind SS_BENCH_CONSOLE:
 * the production build compiles only the no-op stubs, so the release image
 * carries no replay/stop/cycle code.  release_gate.h keeps the bench+release
 * pairing an error (covered by R7-S5). */
static int test_pc3_bench_only_gate(void) {
    const std::string src = read_panel_console();
    ASSERT(has(src, "#ifdef SS_BENCH_CONSOLE"));
    ASSERT(has(src, "#else"));
    /* The #else (production) branch is the inert stub pair. */
    ASSERT(has(src, "extern \"C\" void panel_console_begin(void) {}"));
    ASSERT(has(src, "extern \"C\" void panel_console_poll(void) {}"));
    return 0;
}

static int reg_pc1 = add_test("PC1 serial show control: play/stop/cycle",
                              test_pc1_show_control_verbs);
static int reg_pc2 = add_test("PC2 replay script runner", test_pc2_replay_runner);
static int reg_pc3 = add_test("PC3 console stays bench-only", test_pc3_bench_only_gate);
static int reg_pc4 = add_test("PC4 put host-provided script transfer", test_pc4_put_transfer);

/* PC5 — the bench touch command parses its coordinates/duration and feeds
 * the simulated pointer path (todo 67); it stays inside the bench gate. */
static int test_pc5_touch_command(void) {
    const std::string src = read_panel_console();
    ASSERT(has(src, "strcmp(cmd, \"touch\")"));
    ASSERT(has(src, "pc_touch_parse("));
    ASSERT(has(src, "bench_ui_touch_cmd("));
    ASSERT(has(src, "touch <x> <y> <ms>|release|cancel"));
    return 0;
}
static int reg_pc5 = add_test("PC5 touch simulation command",
                              test_pc5_touch_command);