/* test_bench_core.cpp — bench line parser. */

#include <string.h>

#include "assert.h"
#include "bench_core.h"
#include "bench_ops.h"
#include "fly_bsp_stub.h"
#include "homing.h"
#include "test_list.h"

using bench_core::Cmd;

static bench_core::ParseResult p(const char* line) {
    const uint16_t microsteps[bench_core::kAxisCount] = {16, 16, 16, 16};
    return bench_core::parse(line, microsteps);
}

static bool is(const char* line, Cmd cmd) {
    const bench_core::ParseResult r = p(line);
    return r.ok && r.command.cmd == cmd;
}

static bool bad(const char* line) {
    const bench_core::ParseResult r = p(line);
    return !r.ok;
}

static int test_bc1_lexing(void) {
    ASSERT(bad(nullptr));
    ASSERT(bad(""));
    ASSERT(bad("   "));
    ASSERT(bad("nope"));
    char long_line[200];
    for (int i = 0; i < 199; ++i) long_line[i] = 'a';
    long_line[199] = '\0';
    ASSERT(bad(long_line));
    ASSERT(is("help 1 2 3 4 5 6 7 8 9 10 11 12", Cmd::Help));
    ASSERT(is("  help   ", Cmd::Help));
    return 0;
}

static int test_bc2_simple(void) {
    ASSERT(is("help", Cmd::Help));
    ASSERT(is("?", Cmd::Help));
    ASSERT(is("bootsel", Cmd::Bootsel));
    ASSERT(is("reinit", Cmd::Reinit));
    ASSERT(is("selftest", Cmd::Selftest));
    ASSERT(is("scan", Cmd::Scan));
    ASSERT(is("help extra", Cmd::Help));
    return 0;
}

static int test_bc3_status(void) {
    ASSERT(is("status", Cmd::Status));
    ASSERT(is("pos", Cmd::Pos));
    ASSERT(is("stats", Cmd::Stats));
    ASSERT(is("status 3", Cmd::Status));
    ASSERT(is("pos 1", Cmd::Pos));
    ASSERT(is("stats 2", Cmd::Stats));
    ASSERT(bad("status 4"));
    ASSERT(bad("status x"));
    ASSERT(bad("read"));
    ASSERT(is("read 3", Cmd::Read));
    ASSERT(bad("read 9"));
    return 0;
}

static int test_bc4_cur(void) {
    ASSERT(bad("cur"));
    ASSERT(bad("cur 0"));
    ASSERT(bad("cur 4 300"));
    ASSERT(bad("cur 0 x"));
    bench_core::ParseResult r = p("cur 0 300");
    ASSERT(r.ok && r.command.body.cur.run_ma == 300 &&
           r.command.body.cur.hold_ma == 300);
    r = p("cur 0 300 200");
    ASSERT(r.ok && r.command.body.cur.hold_ma == 200);
    ASSERT(bad("cur 0 300 x"));
    ASSERT(bad("cur 0 -1"));
    ASSERT(bad("cur 0 1x"));
    return 0;
}

static int test_bc5_sg(void) {
    ASSERT(bad("sg"));
    ASSERT(bad("sg 0"));
    ASSERT(bad("sg 4 5"));
    bench_core::ParseResult r = p("sg 0 off");
    ASSERT(r.ok && r.command.body.sg.off);
    r = p("sg 0 90");
    ASSERT(r.ok && !r.command.body.sg.off && r.command.body.sg.value == 90);
    ASSERT(bad("sg 0 256"));
    ASSERT(bad("sg 0 x"));
    return 0;
}

static int test_bc6_mode_tcool(void) {
    ASSERT(bad("mode"));
    ASSERT(bad("mode 0"));
    ASSERT(bad("mode 4 spread"));
    bench_core::ParseResult r = p("mode 0 spread");
    ASSERT(r.ok && r.command.body.mode.spread);
    r = p("mode 0 stealth");
    ASSERT(r.ok && !r.command.body.mode.spread);
    ASSERT(bad("mode 0 fast"));
    ASSERT(bad("tcool"));
    ASSERT(bad("tcool 0"));
    ASSERT(bad("tcool 4 1"));
    r = p("tcool 0 400");
    ASSERT(r.ok && r.command.body.tcool.value == 400);
    ASSERT(bad("tcool 0 x"));
    ASSERT(bad("tcool 0 0x100000"));
    return 0;
}

static int test_bc7_micro_hex(void) {
    ASSERT(bad("micro"));
    ASSERT(bad("micro 0"));
    ASSERT(bad("micro 4 16"));
    ASSERT(bad("micro 0 1"));
    ASSERT(bad("micro 0 257"));
    bench_core::ParseResult r = p("micro 0 16");
    ASSERT(r.ok && r.command.body.micro.intpol);
    r = p("micro 0 16 0");
    ASSERT(r.ok && !r.command.body.micro.intpol);
    ASSERT(bad("micro 0 16 x"));

    ASSERT(bad("chop"));
    ASSERT(bad("chop 0"));
    ASSERT(bad("chop 4 0x1"));
    ASSERT(bad("chop 0 zz"));
    ASSERT(bad("chop 0 0x1z"));
    ASSERT(bad("chop 0 -1"));
    ASSERT(is("chop 0 0x1", Cmd::Chop));
    ASSERT(bad("pwm"));
    ASSERT(is("pwm 0 0xC10D0024", Cmd::Pwm));
    ASSERT(bad("pwm 0 zz"));

    ASSERT(bad("senddelay"));
    ASSERT(bad("senddelay 0"));
    ASSERT(bad("senddelay 4 1"));
    ASSERT(bad("senddelay 0 16"));
    ASSERT(is("senddelay 0 15", Cmd::SendDelay));
    return 0;
}

static int test_bc8_monitor(void) {
    ASSERT(bad("monitor"));
    ASSERT(bad("monitor 0"));
    ASSERT(bad("monitor 4 1"));
    ASSERT(bad("monitor 0 x"));
    bench_core::ParseResult r = p("monitor 0 3700");
    ASSERT(r.ok && r.command.body.monitor.seconds == 3600);
    r = p("monitor 0 1 50");
    ASSERT(r.ok && r.command.body.monitor.interval_ms == 50);
    ASSERT(bad("monitor 0 1 x"));

    ASSERT(bad("timeuart"));
    ASSERT(bad("timeuart 4"));
    r = p("timeuart 0");
    ASSERT(r.ok && r.command.body.time_uart.n == 20);
    ASSERT(is("timeuart 0 1000", Cmd::TimeUart));
    ASSERT(bad("timeuart 0 0"));
    ASSERT(bad("timeuart 0 1001"));
    ASSERT(bad("timeuart 0 x"));

    r = p("sample");
    ASSERT(r.ok && r.command.body.sample.query);
    r = p("sample 60");
    ASSERT(r.ok && !r.command.body.sample.query);
    ASSERT(bad("sample 59"));
    ASSERT(bad("sample 251"));
    ASSERT(bad("sample x"));

    r = p("line");
    ASSERT(r.ok && r.command.body.line.us == 0);
    r = p("line 5");
    ASSERT(r.ok && r.command.body.line.us == 5);
    ASSERT(bad("line x"));

    r = p("idle");
    ASSERT(r.ok && r.command.body.idle.query);
    r = p("idle 12");
    ASSERT(r.ok && !r.command.body.idle.query);
    ASSERT(bad("idle 13"));
    ASSERT(bad("idle x"));
    return 0;
}

static int test_bc9_raw(void) {
    ASSERT(bad("raw"));
    ASSERT(bad("raw 0"));
    ASSERT(bad("raw 4 0x00"));
    ASSERT(bad("raw 0 zz"));
    ASSERT(bad("raw 0 0x80"));
    bench_core::ParseResult r = p("raw 0 0x00");
    ASSERT(r.ok && !r.command.body.raw.write);
    r = p("raw 0 0x00 0x1");
    ASSERT(r.ok && r.command.body.raw.write);
    ASSERT(bad("raw 0 0x00 zz"));
    ASSERT(bad("raw 0 0x04 0x1"));
    return 0;
}

static int test_bc10_span(void) {
    bench_core::ParseResult r = p("span");
    ASSERT(r.ok && r.command.body.span.list);
    ASSERT(bad("span 0"));
    ASSERT(bad("span 4 1"));
    ASSERT(bad("span 0 4096"));
    ASSERT(bad("span 0 x"));
    r = p("span 0 4095");
    ASSERT(r.ok && !r.command.body.span.list &&
           r.command.body.span.turns == 4095);
    r = p("span run 2 50");
    ASSERT(r.ok && r.command.body.span.run &&
           r.command.body.span.axis == 2 &&
           r.command.body.span.turns == 50);
    ASSERT(bad("span run"));
    ASSERT(bad("span run 2"));
    return 0;
}

static int test_bc11_home(void) {
    bench_core::ParseResult r = p("home");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Status);
    r = p("home stop");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Stop);
    r = p("home status");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Status);
    r = p("home log");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Log);
    r = p("home log other");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Log);
    r = p("home log clear");
    ASSERT(r.ok && r.command.body.home.sub ==
                      bench_core::HomeArg::Sub::LogClear);
    ASSERT(bad("home 4"));
    r = p("home 0");
    ASSERT(r.ok && r.command.body.home.sub == bench_core::HomeArg::Sub::Start);
    ASSERT(bad("home 0 801"));
    r = p("home 0 800");
    ASSERT(r.ok && r.command.body.home.set_start_ma);
    ASSERT(bad("home 0 300 31"));
    ASSERT(bad("home 0 300 2000 256"));
    r = p("home 0 300 2000 255");
    ASSERT(r.ok && r.command.body.home.set_sgthrs);
    ASSERT(bad("home 0 300 2000 90 31"));
    ASSERT(bad("home 0 300 2000 90 1000001"));
    r = p("home 0 300 2000 90 5000");
    ASSERT(r.ok && r.command.body.home.set_accel);
    ASSERT(bad("home 0 300 2000 90 5000 60001"));
    r = p("home 0 300 2000 90 5000 60000");
    ASSERT(r.ok && r.command.body.home.set_settle);
    ASSERT(bad("home 0 300 2000 90 5000 1000 2"));
    ASSERT(bad("home 0 300 2000 90 5000 1000 x"));
    r = p("home 0 300 2000 90 5000 1000 0");
    ASSERT(r.ok && r.command.body.home.set_search_down);
    ASSERT(!r.command.body.home.search_down);
    r = p("home 0 300 2000 90 5000 1000 1");
    ASSERT(r.ok && r.command.body.home.search_down);
    ASSERT(bad("home 0 300 2000 90 5000 1000 1 1001 80"));
    ASSERT(bad("home 0 300 2000 90 5000 1000 1 60 0"));
    ASSERT(bad("home 0 300 2000 90 5000 1000 1 60 x"));
    ASSERT(bad("home 0 300 2000 90 5000 1000 1 x 80"));
    r = p("home 0 300 2000 90 5000 1000 1 60 80");
    ASSERT(r.ok && r.command.body.home.set_geometry);
    ASSERT(r.command.body.home.backoff_steps > 0);
    r = p("home 0 300 2000 90 5000 1000 1 0 80");
    ASSERT(r.ok && r.command.body.home.backoff_steps == 1);
    ASSERT(bad("home 0 300 2000 90 5000 1000 1 60 80 0"));
    r = p("home 0 300 2000 90 5000 1000 1 60 80 800");
    ASSERT(r.ok && r.command.body.home.set_cap);
    ASSERT(r.command.body.home.max_travel_steps == 800);
    return 0;
}

static int test_bc12_accel_cosine(void) {
    ASSERT(bad("accel"));
    ASSERT(bad("accel 0"));
    ASSERT(bad("accel 4 100"));
    ASSERT(bad("accel 0 0"));
    ASSERT(bad("accel 0 1000001"));
    ASSERT(is("accel 0 100", Cmd::Accel));

    bench_core::ParseResult r = p("cosine");
    ASSERT(r.ok && r.command.body.cosine.sub ==
                      bench_core::CosineArg::Sub::Status);
    r = p("cosine stop");
    ASSERT(r.ok && r.command.body.cosine.sub ==
                      bench_core::CosineArg::Sub::Stop);
    r = p("cosine status");
    ASSERT(r.ok && r.command.body.cosine.sub ==
                      bench_core::CosineArg::Sub::Status);
    ASSERT(bad("cosine 0"));
    ASSERT(bad("cosine 4 1 1 1"));
    ASSERT(bad("cosine 0 x 1 1"));
    ASSERT(bad("cosine 0 1 x 1"));
    ASSERT(bad("cosine 0 1 1 x"));
    r = p("cosine 0 5 1000 80");
    ASSERT(r.ok && !r.command.body.cosine.set_cycles &&
           r.command.body.cosine.cycles == 1);
    ASSERT(bad("cosine 0 5 1000 80 x"));
    ASSERT(bad("cosine 0 5 1000 80 -1"));
    r = p("cosine 0 5 1000 80 2");
    ASSERT(r.ok && r.command.body.cosine.set_cycles &&
           r.command.body.cosine.cycles == 2);
    return 0;
}

static int test_bc13_move_run_stop_enable(void) {
    ASSERT(bad("move"));
    ASSERT(bad("move 0"));
    ASSERT(bad("move 0 10"));
    ASSERT(bad("move 4 10 100"));
    ASSERT(bad("move 0 x 100"));
    ASSERT(bad("move 0 1x 100"));
    ASSERT(bad("move 0 10 0"));
    ASSERT(bad("move 0 10 x"));
    ASSERT(is("move 0 -10 100", Cmd::Move));

    ASSERT(bad("run"));
    ASSERT(bad("run 0"));
    ASSERT(bad("run 4 100"));
    ASSERT(bad("run 0 0"));
    ASSERT(bad("run 0 100 x"));
    bench_core::ParseResult r = p("run 0 100");
    ASSERT(r.ok && r.command.body.run.forward);
    r = p("run 0 100 0");
    ASSERT(r.ok && !r.command.body.run.forward);

    r = p("stop");
    ASSERT(r.ok && r.command.body.stop.all);
    ASSERT(bad("stop 4"));
    r = p("stop 2");
    ASSERT(r.ok && !r.command.body.stop.all);

    ASSERT(bad("enable"));
    ASSERT(bad("enable 0"));
    ASSERT(bad("enable 4 1"));
    ASSERT(bad("enable 0 x"));
    r = p("enable 0 1");
    ASSERT(r.ok && r.command.body.enable.enable);
    r = p("enable 0 0");
    ASSERT(r.ok && !r.command.body.enable.enable);
    return 0;
}

static int test_bc14_quiet_diag_bbprobe(void) {
    bench_core::ParseResult r = p("quiet");
    ASSERT(r.ok && !r.command.body.quiet.set);
    r = p("quiet on");
    ASSERT(r.ok && r.command.body.quiet.set && r.command.body.quiet.value);
    r = p("quiet 1");
    ASSERT(r.ok && r.command.body.quiet.value);
    r = p("quiet off");
    ASSERT(r.ok && r.command.body.quiet.set && !r.command.body.quiet.value);
    r = p("quiet 0");
    ASSERT(r.ok && !r.command.body.quiet.value);
    ASSERT(bad("quiet maybe"));

    r = p("diag");
    ASSERT(r.ok && !r.command.body.quiet.set);
    r = p("diag other");
    ASSERT(r.ok && !r.command.body.quiet.set);
    r = p("diag clear");
    ASSERT(r.ok && r.command.body.quiet.set);

    r = p("bbprobe");
    ASSERT(r.ok && r.command.body.bbprobe.all);
    r = p("bbprobe 3");
    ASSERT(r.ok && !r.command.body.bbprobe.all);
    ASSERT(bad("bbprobe 4"));
    ASSERT(bad("bbprobe x"));
    return 0;
}

/* BC15 — busy-owner gating. Execute every command so each switch arm is
 * taken, and spot-check the two membership sets. */
static int test_bc15_gating(void) {
    const bench_core::Cmd all[] = {
        bench_core::Cmd::Help,     bench_core::Cmd::Status,
        bench_core::Cmd::Pos,      bench_core::Cmd::Read,
        bench_core::Cmd::Stats,    bench_core::Cmd::Cur,
        bench_core::Cmd::Sg,       bench_core::Cmd::Mode,
        bench_core::Cmd::Tcool,    bench_core::Cmd::Micro,
        bench_core::Cmd::Chop,     bench_core::Cmd::Pwm,
        bench_core::Cmd::SendDelay, bench_core::Cmd::Monitor,
        bench_core::Cmd::TimeUart, bench_core::Cmd::Sample,
        bench_core::Cmd::Line,     bench_core::Cmd::Idle,
        bench_core::Cmd::Raw,      bench_core::Cmd::Span,
        bench_core::Cmd::Home,     bench_core::Cmd::Accel,
        bench_core::Cmd::Cosine,   bench_core::Cmd::Move,
        bench_core::Cmd::Run,      bench_core::Cmd::Stop,
        bench_core::Cmd::Enable,   bench_core::Cmd::Bootsel,
        bench_core::Cmd::Quiet,    bench_core::Cmd::Reinit,
        bench_core::Cmd::Selftest, bench_core::Cmd::Scan,
        bench_core::Cmd::Bbprobe,  bench_core::Cmd::Diag,
    };
    for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); ++i) {
        (void)bench_core::blocked_by_homing(all[i]);
        (void)bench_core::allowed_during_sine(all[i]);
    }
    ASSERT(bench_core::blocked_by_homing(bench_core::Cmd::Cur));
    ASSERT(bench_core::blocked_by_homing(bench_core::Cmd::Enable));
    ASSERT(!bench_core::blocked_by_homing(bench_core::Cmd::Status));
    ASSERT(!bench_core::blocked_by_homing(bench_core::Cmd::Cosine));
    ASSERT(bench_core::allowed_during_sine(bench_core::Cmd::Cosine));
    ASSERT(bench_core::allowed_during_sine(bench_core::Cmd::Stop));
    ASSERT(!bench_core::allowed_during_sine(bench_core::Cmd::Move));
    ASSERT(!bench_core::allowed_during_sine(bench_core::Cmd::Home));
    return 0;
}

/* BC16 — serial line assembly: terminator handling, empty lines, CRLF,
 * overlong discard, null/zero buffers and reset. */
static int test_bc16_line_reader(void) {
    char buf[4];
    bench_core::LineReader r(buf, sizeof(buf));
    ASSERT(!r.feed('a'));
    ASSERT(!r.feed('b'));
    ASSERT(!r.feed('c'));
    ASSERT(r.feed('\n'));
    ASSERT(strcmp(r.line(), "abc") == 0);

    ASSERT(!r.feed('\r'));       // empty line is ignored
    ASSERT(!r.feed('x'));
    ASSERT(r.feed('\r'));        // CR terminates
    ASSERT(strcmp(r.line(), "x") == 0);
    ASSERT(!r.feed('\n'));       // the LF half of CRLF is an empty line

    // A line one byte too long is discarded up to the terminator.
    ASSERT(!r.feed('a'));
    ASSERT(!r.feed('b'));
    ASSERT(!r.feed('c'));
    ASSERT(!r.feed('d'));
    ASSERT(!r.feed('e'));
    ASSERT(!r.feed('\n'));
    ASSERT(!r.feed('z'));
    ASSERT(r.feed('\n'));
    ASSERT(strcmp(r.line(), "z") == 0);

    r.reset();
    ASSERT(!r.feed('\n'));
    ASSERT(!r.feed('q'));
    ASSERT(r.feed('\n'));
    ASSERT(strcmp(r.line(), "q") == 0);

    // Null buffer and zero capacity never report a line.
    bench_core::LineReader null_reader(nullptr, 4);
    ASSERT(!null_reader.feed('a'));
    ASSERT(!null_reader.feed('\n'));
    bench_core::LineReader zero_reader(buf, 0);
    ASSERT(!zero_reader.feed('a'));
    ASSERT(!zero_reader.feed('\n'));
    return 0;
}

/* BC18 — console arming: a completed non-whitespace line arms and executes;
 * empty and whitespace-only lines stay disarmed; quiet never disarms; a
 * discarded over-long line never arms. */
static int test_bc18_console_arming(void) {
    char buf[32];
    bench_core::LineReader reader(buf, sizeof(buf));
    bench_core::ConsoleArmer armer;

    // Empty line: no completed line, never armed.
    ASSERT(!reader.feed('\n'));
    ASSERT(!armer.armed());

    // Whitespace-only line: completes but never arms and never executes.
    ASSERT(!reader.feed(' '));
    ASSERT(!reader.feed(' '));
    ASSERT(reader.feed('\n'));
    ASSERT(!armer.feed(reader.line()));
    ASSERT(!armer.armed());

    // First real line arms and executes.
    ASSERT(!reader.feed('h'));
    ASSERT(!reader.feed('e'));
    ASSERT(!reader.feed('l'));
    ASSERT(!reader.feed('p'));
    ASSERT(reader.feed('\n'));
    ASSERT(armer.feed(reader.line()));
    ASSERT(armer.armed());

    // Next line executes without re-arming.
    ASSERT(!reader.feed('s'));
    ASSERT(!reader.feed('t'));
    ASSERT(reader.feed('\n'));
    ASSERT(armer.feed(reader.line()));
    ASSERT(armer.armed());

    // quiet does not clear armed.
    ASSERT(armer.feed("quiet"));
    ASSERT(armer.armed());

    // Over-long discarded line never arms: LineReader reports nothing for it.
    bench_core::LineReader long_reader(buf, sizeof(buf));
    bench_core::ConsoleArmer long_armer;
    for (int i = 0; i < 40; ++i) ASSERT(!long_reader.feed('a'));
    ASSERT(!long_reader.feed('\n'));
    ASSERT(!long_armer.armed());

    // arm_line covers every whitespace class and a null line.
    ASSERT(!bench_core::arm_line(nullptr));
    ASSERT(!bench_core::arm_line(""));
    ASSERT(!bench_core::arm_line(" "));
    ASSERT(!bench_core::arm_line("\t"));
    ASSERT(!bench_core::arm_line("\r"));
    ASSERT(!bench_core::arm_line("\n"));
    ASSERT(!bench_core::arm_line(" \t\r\n"));
    ASSERT(bench_core::arm_line("x"));
    return 0;
}

/* BC17 — `home` argument mapping: only the fields the command set override
 * the base config; everything else is preserved. */
static int test_bc17_home_config(void) {
    homing_core::Config base;
    base.start_ma = 111;
    base.speed_hz = 222;
    base.sgthrs = 33;
    base.accel_hz2 = 444;
    base.settle_ms = 555;
    base.search_down = true;
    base.backoff_steps = 1;
    base.pre_down_steps = 2;
    base.settle_steps = 3;

    bench_core::HomeArg a = {};
    homing_core::Config c = bench_core::home_config(a, base);
    ASSERT(c.start_ma == 111 && c.speed_hz == 222 && c.sgthrs == 33);
    ASSERT(c.accel_hz2 == 444 && c.settle_ms == 555 && c.search_down == true);
    ASSERT(c.backoff_steps == 1 && c.pre_down_steps == 2 && c.settle_steps == 3);

    a.set_start_ma = true; a.start_ma = 300;
    a.set_speed = true; a.speed_hz = 2000;
    a.set_sgthrs = true; a.sgthrs = 90;
    a.set_accel = true; a.accel_hz2 = 2000;
    a.set_settle = true; a.settle_ms = 10000;
    a.set_search_down = true; a.search_down = false;
    a.set_geometry = true;
    a.backoff_steps = 10;
    a.pre_down_steps = 20;
    a.settle_steps = 30;
    c = bench_core::home_config(a, base);
    ASSERT(c.start_ma == 300 && c.speed_hz == 2000 && c.sgthrs == 90);
    ASSERT(c.accel_hz2 == 2000 && c.settle_ms == 10000 &&
           c.search_down == false);
    ASSERT(c.backoff_steps == 10 && c.pre_down_steps == 20 && c.settle_steps == 30);
    ASSERT(c.max_travel_steps == base.max_travel_steps);
    a.set_cap = true;
    a.max_travel_steps = 400;
    c = bench_core::home_config(a, base);
    ASSERT(c.max_travel_steps == 400);
    return 0;
}

static int reg_bc1 = add_test("BC1", test_bc1_lexing);
static int reg_bc2 = add_test("BC2", test_bc2_simple);
static int reg_bc3 = add_test("BC3", test_bc3_status);
static int reg_bc4 = add_test("BC4", test_bc4_cur);
static int reg_bc5 = add_test("BC5", test_bc5_sg);
static int reg_bc6 = add_test("BC6", test_bc6_mode_tcool);
static int reg_bc7 = add_test("BC7", test_bc7_micro_hex);
static int reg_bc8 = add_test("BC8", test_bc8_monitor);
static int reg_bc9 = add_test("BC9", test_bc9_raw);
static int reg_bc10 = add_test("BC10", test_bc10_span);
static int reg_bc11 = add_test("BC11", test_bc11_home);
static int reg_bc12 = add_test("BC12", test_bc12_accel_cosine);
static int reg_bc13 = add_test("BC13", test_bc13_move_run_stop_enable);
static int reg_bc14 = add_test("BC14", test_bc14_quiet_diag_bbprobe);
static int reg_bc15 = add_test("BC15", test_bc15_gating);
static int reg_bc16 = add_test("BC16", test_bc16_line_reader);
static int reg_bc18 = add_test("BC18", test_bc18_console_arming);
static int reg_bc17 = add_test("BC17", test_bc17_home_config);

/* BC19 — a parsed `home` line reaches homing::start through bench_ops with
 * the axis mask from the parser, over the BSP stub. No serial. */
namespace {
homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;
}  // namespace

static int test_bc19_home_command_effect(void) {
    stub::reset();
    stub::set_now_ms(0);
    homing::init(s_ctrl, homing::Config{}, s_trace);

    const bench_core::ParseResult r = p("home 1 250 1500");
    ASSERT(r.ok && r.command.cmd == Cmd::Home);
    ASSERT(r.command.body.home.axis == 1);

    ASSERT(bench_ops::homeStart(stub::ops(), s_ctrl,
                                r.command.body.home, (uint16_t)16));
    ASSERT(homing::busy(s_ctrl));
    ASSERT(homing::activeAxis(s_ctrl) == 1);
    ASSERT(stub::stepper_start_calls(1) == 1);
    ASSERT(stub::stepper_start_calls(0) == 0);
    bench_ops::homeCancel(stub::ops(), s_ctrl);
    return 0;
}

static int reg_bc19 = add_test("BC19", test_bc19_home_command_effect);

/* BC20 — bench command guards and the microstep steps/mm rescale are pure. */
static int test_bc20_guards(void) {
    using bench_core::Guard;
    ASSERT(bench_core::move_guard(false, true) == Guard::NotReady);
    ASSERT(bench_core::move_guard(true, false) == Guard::Disabled);
    ASSERT(bench_core::move_guard(true, true) == Guard::Ok);
    ASSERT(bench_core::enable_guard(false) == Guard::NotReady);
    ASSERT(bench_core::enable_guard(true) == Guard::Ok);
    ASSERT(bench_core::mode_guard(true) == Guard::Running);
    ASSERT(bench_core::mode_guard(false) == Guard::Ok);
    ASSERT(bench_core::micro_guard(false, false, false, false, false) ==
           Guard::Ok);
    ASSERT(bench_core::micro_guard(true, false, false, false, false) ==
           Guard::Busy);
    ASSERT(bench_core::micro_guard(false, true, false, false, false) ==
           Guard::Busy);
    ASSERT(bench_core::micro_guard(false, false, true, false, false) ==
           Guard::Busy);
    ASSERT(bench_core::micro_guard(false, false, false, true, false) ==
           Guard::Busy);
    ASSERT(bench_core::micro_guard(false, false, false, false, true) ==
           Guard::Busy);
    ASSERT(bench_core::sample_guard(true) == Guard::Running);
    ASSERT(bench_core::sample_guard(false) == Guard::Ok);
    ASSERT(bench_core::sweep_guard(false, false) == Guard::NoBaud);
    ASSERT(bench_core::sweep_guard(true, true) == Guard::Busy);
    ASSERT(bench_core::sweep_guard(true, false) == Guard::Ok);

    int32_t out = 0;
    ASSERT(bench_core::micro_rescale_steps_per_mm(1600000, 16, 32, &out));
    ASSERT(out == 3200000);
    ASSERT(bench_core::micro_rescale_steps_per_mm(1600000, 32, 16, &out));
    ASSERT(out == 800000);
    ASSERT(!bench_core::micro_rescale_steps_per_mm(1600000, 0, 16, &out));
    ASSERT(!bench_core::micro_rescale_steps_per_mm(1600000, 16, 0, &out));
    ASSERT(!bench_core::micro_rescale_steps_per_mm(0, 16, 32, &out));
    ASSERT(!bench_core::micro_rescale_steps_per_mm(19000000, 1, 4, &out));
    ASSERT(!bench_core::micro_rescale_steps_per_mm(1600000, 16, 32, nullptr));
    return 0;
}
static int test_bc21_thermal_lock(void) {
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Move));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Run));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Home));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Span));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Cosine));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Enable));
    ASSERT(bench_core::blocked_by_thermal_latch(bench_core::Cmd::Reinit));
    ASSERT(!bench_core::blocked_by_thermal_latch(bench_core::Cmd::Status));
    ASSERT(!bench_core::blocked_by_thermal_latch(bench_core::Cmd::Pos));
    ASSERT(!bench_core::blocked_by_thermal_latch(bench_core::Cmd::Stop));
    ASSERT(!bench_core::blocked_by_thermal_latch(bench_core::Cmd::Diag));
    ASSERT(!bench_core::blocked_by_thermal_latch(bench_core::Cmd::Bootsel));
    return 0;
}
static int reg_bc21 = add_test("BC21", test_bc21_thermal_lock);

// BC22: `quiet` mutes only the periodic CAN stats flood. Command-initiated
// output (status/stats/read, command and homing logs) must still print.
static int test_bc22_quiet_gates_only_can_stats(void) {
    // CAN stats: visible only when armed and not quiet.
    ASSERT(bench_core::can_stats_visible(true, false));
    ASSERT(!bench_core::can_stats_visible(false, false));
    ASSERT(!bench_core::can_stats_visible(true, true));
    // Other logs: visible whenever armed — quiet must not touch them.
    ASSERT(bench_core::console_log_visible(true, false));
    ASSERT(bench_core::console_log_visible(true, true));
    ASSERT(!bench_core::console_log_visible(false, false));
    return 0;
}
static int reg_bc22 = add_test("BC22", test_bc22_quiet_gates_only_can_stats);
