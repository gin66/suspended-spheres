#include "bench_core.h"

#include <stdlib.h>
#include <string.h>

#include "motion_core.h"

namespace bench_core {
namespace {

bool eq(const char* a, const char* b) {
    return strcmp(a, b) == 0;
}

bool u32_tok(const char* text, uint32_t* value) {
    if (*text == '-') {
        return false;
    }
    char* end = nullptr;
    const unsigned long parsed = strtoul(text, &end, 0);
    if (end == text || *end != '\0') {
        return false;
    }
    *value = (uint32_t)parsed;
    return true;
}

bool hex_tok(const char* text, uint32_t* value) {
    if (*text == '-') {
        return false;
    }
    char* end = nullptr;
    const unsigned long parsed = strtoul(text, &end, 16);
    if (end == text || *end != '\0') {
        return false;
    }
    *value = (uint32_t)parsed;
    return true;
}

bool i32_tok(const char* text, int32_t* value) {
    char* end = nullptr;
    const long parsed = strtol(text, &end, 0);
    if (end == text || *end != '\0') {
        return false;
    }
    *value = (int32_t)parsed;
    return true;
}

bool axis_tok(const char* text, uint8_t* axis) {
    uint32_t value = 0;
    if (!u32_tok(text, &value)) {
        return false;
    }
    if (value >= kAxisCount) {
        return false;
    }
    *axis = (uint8_t)value;
    return true;
}

bool u32_max(const char* text, uint32_t max, uint32_t* value) {
    uint32_t v = 0;
    if (!u32_tok(text, &v)) {
        return false;
    }
    if (v > max) {
        return false;
    }
    *value = v;
    return true;
}

bool u32_range(const char* text, uint32_t lo, uint32_t hi, uint32_t* value) {
    uint32_t v = 0;
    if (!u32_tok(text, &v)) {
        return false;
    }
    if (v < lo || v > hi) {
        return false;
    }
    *value = v;
    return true;
}

ParseResult fail(const char* error) {
    ParseResult r = {};
    r.ok = false;
    r.error = error;
    return r;
}

struct Name {
    const char* text;
    Cmd cmd;
};

const Name kNames[] = {
    {"help", Cmd::Help},       {"?", Cmd::Help},
    {"status", Cmd::Status},   {"pos", Cmd::Pos},
    {"read", Cmd::Read},       {"stats", Cmd::Stats},
    {"cur", Cmd::Cur},         {"sg", Cmd::Sg},
    {"mode", Cmd::Mode},       {"tcool", Cmd::Tcool},
    {"micro", Cmd::Micro},     {"chop", Cmd::Chop},
    {"pwm", Cmd::Pwm},         {"senddelay", Cmd::SendDelay},
    {"monitor", Cmd::Monitor}, {"timeuart", Cmd::TimeUart},
    {"sample", Cmd::Sample},   {"line", Cmd::Line},
    {"idle", Cmd::Idle},       {"raw", Cmd::Raw},
    {"span", Cmd::Span},       {"home", Cmd::Home},
    {"accel", Cmd::Accel},     {"cosine", Cmd::Cosine},
    {"sine", Cmd::Cosine},     {"move", Cmd::Move},
    {"run", Cmd::Run},         {"stop", Cmd::Stop},
    {"enable", Cmd::Enable},   {"bootsel", Cmd::Bootsel},
    {"quiet", Cmd::Quiet},     {"reinit", Cmd::Reinit},
    {"selftest", Cmd::Selftest}, {"scan", Cmd::Scan},
    {"bbprobe", Cmd::Bbprobe}, {"diag", Cmd::Diag},
    {"wiretime", Cmd::WireTime},
};

bool home_geometry(uint8_t axis, uint16_t microsteps, const char* backoff_text,
                   const char* circ_text, HomeArg* home) {
    (void)axis;
    uint32_t backoff_mm = 0;
    uint32_t circ_mm = 0;
    if (!u32_max(backoff_text, 1000, &backoff_mm) ||
        !u32_tok(circ_text, &circ_mm)) {
        return false;
    }
    if (circ_mm == 0) {
        return false;
    }
    const uint32_t spm = 200u * microsteps;
    home->backoff_steps =
        (int32_t)(((uint64_t)backoff_mm * spm + circ_mm / 2) / circ_mm);
    if (home->backoff_steps < 1) {
        home->backoff_steps = 1;
    }
    home->pre_down_steps =
        (int32_t)(((uint64_t)50u * spm + circ_mm / 2) / circ_mm);
    home->settle_steps =
        (int32_t)(((uint64_t)40u * spm + circ_mm / 2) / circ_mm);
    home->set_geometry = true;
    return true;
}

}  // namespace

ParseResult parse(const char* line, const uint16_t microsteps[kAxisCount]) {
    if (line == nullptr) {
        return fail("empty line");
    }
    char buffer[kLineLength];
    uint16_t n = 0;
    while (line[n] != '\0' && n + 1u < kLineLength) {
        buffer[n] = line[n];
        ++n;
    }
    buffer[n] = '\0';

    char* argv[kMaxArgs];
    uint8_t argc = 0;
    char* cursor = buffer;
    while (*cursor != '\0' && argc < kMaxArgs) {
        while (*cursor == ' ') {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        argv[argc++] = cursor;
        while (*cursor != '\0' && *cursor != ' ') {
            ++cursor;
        }
        if (*cursor != '\0') {
            *cursor++ = '\0';
        }
    }
    if (argc == 0) {
        return fail("empty line");
    }

    Cmd cmd = static_cast<Cmd>(255);
    for (uint32_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); ++i) {
        if (eq(argv[0], kNames[i].text)) {
            cmd = kNames[i].cmd;
            break;
        }
    }

    ParseResult result = {};
    result.ok = true;
    result.command.cmd = cmd;
    Command& c = result.command;

    switch (cmd) {
        case Cmd::Help:
        case Cmd::Bootsel:
        case Cmd::Reinit:
        case Cmd::Selftest:
        case Cmd::Scan:
            break;

        case Cmd::Status:
        case Cmd::Stats:
        case Cmd::Pos: {
            c.body.axis.all = true;
            c.body.axis.axis = 0;
            if (argc >= 2) {
                if (!axis_tok(argv[1], &c.body.axis.axis)) {
                    return fail("bad axis");
                }
                c.body.axis.all = false;
            }
            break;
        }

        case Cmd::Read: {
            if (argc < 2) {
                return fail("usage: read <axis>");
            }
            if (!axis_tok(argv[1], &c.body.axis.axis)) {
                return fail("bad axis");
            }
            c.body.axis.all = false;
            break;
        }

        case Cmd::Cur: {
            uint32_t run_ma = 0;
            uint32_t hold_ma = 0;
            if (argc < 3) {
                return fail("usage: cur <axis> <run_ma> [hold_ma]");
            }
            if (!axis_tok(argv[1], &c.body.cur.axis) ||
                !u32_tok(argv[2], &run_ma)) {
                return fail("bad argument");
            }
            hold_ma = run_ma;
            if (argc >= 4 && !u32_tok(argv[3], &hold_ma)) {
                return fail("bad hold_ma");
            }
            c.body.cur.run_ma = (uint16_t)run_ma;
            c.body.cur.hold_ma = (uint16_t)hold_ma;
            break;
        }

        case Cmd::Sg: {
            uint32_t value = 0;
            if (argc < 3) {
                return fail("usage: sg <axis> <0..255|off>");
            }
            if (!axis_tok(argv[1], &c.body.sg.axis)) {
                return fail("bad axis");
            }
            if (eq(argv[2], "off")) {
                c.body.sg.off = true;
                c.body.sg.value = 0;
                break;
            }
            if (!u32_max(argv[2], 255, &value)) {
                return fail("bad argument");
            }
            c.body.sg.off = false;
            c.body.sg.value = (uint8_t)value;
            break;
        }

        case Cmd::Mode: {
            if (argc < 3) {
                return fail("usage: mode <axis> <stealth|spread>");
            }
            if (!axis_tok(argv[1], &c.body.mode.axis)) {
                return fail("bad axis");
            }
            if (eq(argv[2], "spread")) {
                c.body.mode.spread = true;
            } else if (eq(argv[2], "stealth")) {
                c.body.mode.spread = false;
            } else {
                return fail("mode: stealth|spread");
            }
            break;
        }

        case Cmd::Tcool: {
            if (argc < 3) {
                return fail("usage: tcool <axis> <value>");
            }
            if (!axis_tok(argv[1], &c.body.tcool.axis) ||
                !u32_max(argv[2], 0xFFFFF, &c.body.tcool.value)) {
                return fail("bad argument");
            }
            break;
        }

        case Cmd::Micro: {
            uint32_t micro = 0;
            uint32_t intpol = 1;
            if (argc < 3) {
                return fail("usage: micro <axis> <2..256> [intpol 0|1]");
            }
            if (!axis_tok(argv[1], &c.body.micro.axis) ||
                !u32_range(argv[2], 2, 256, &micro)) {
                return fail("bad argument");
            }
            if (argc >= 4 && !u32_tok(argv[3], &intpol)) {
                return fail("bad intpol");
            }
            c.body.micro.microsteps = (uint16_t)micro;
            c.body.micro.intpol = intpol != 0;
            break;
        }

        case Cmd::Chop:
        case Cmd::Pwm: {
            if (argc < 3) {
                return fail("usage: chop|pwm <axis> <hex>");
            }
            if (!axis_tok(argv[1], &c.body.axis_hex.axis) ||
                !hex_tok(argv[2], &c.body.axis_hex.value)) {
                return fail("bad argument");
            }
            break;
        }

        case Cmd::SendDelay: {
            uint32_t delay = 0;
            if (argc < 3) {
                return fail("usage: senddelay <axis> <0..15>");
            }
            if (!axis_tok(argv[1], &c.body.send_delay.axis) ||
                !u32_max(argv[2], 15, &delay)) {
                return fail("bad argument");
            }
            c.body.send_delay.delay = (uint8_t)delay;
            break;
        }

        case Cmd::Monitor: {
            uint32_t interval_ms = 100;
            if (argc < 3) {
                return fail("usage: monitor <axis> <seconds> [interval_ms]");
            }
            if (!axis_tok(argv[1], &c.body.monitor.axis) ||
                !u32_tok(argv[2], &c.body.monitor.seconds)) {
                return fail("bad argument");
            }
            if (argc >= 4 && !u32_tok(argv[3], &interval_ms)) {
                return fail("bad interval");
            }
            if (c.body.monitor.seconds > 3600u) {
                c.body.monitor.seconds = 3600u;
            }
            c.body.monitor.interval_ms = interval_ms;
            break;
        }

        case Cmd::TimeUart: {
            uint32_t n = 20;
            if (argc < 2) {
                return fail("usage: timeuart <axis> [n]");
            }
            if (!axis_tok(argv[1], &c.body.time_uart.axis)) {
                return fail("bad axis");
            }
            if (argc >= 3 && !u32_range(argv[2], 1, 1000, &n)) {
                return fail("bad n");
            }
            c.body.time_uart.n = (uint16_t)n;
            break;
        }

        case Cmd::Sample: {
            c.body.sample.query = argc < 2;
            c.body.sample.cycles = 0;
            if (!c.body.sample.query &&
                !u32_range(argv[1], 60, 250, &c.body.sample.cycles)) {
                return fail("usage: sample <60..250>");
            }
            break;
        }

        case Cmd::Line: {
            c.body.line.us = 0;
            if (argc >= 2 && !u32_tok(argv[1], &c.body.line.us)) {
                return fail("bad argument");
            }
            break;
        }

        case Cmd::Idle: {
            c.body.idle.query = argc < 2;
            c.body.idle.bits = 0;
            if (!c.body.idle.query &&
                !u32_max(argv[1], 12, &c.body.idle.bits)) {
                return fail("usage: idle <0..12> bits");
            }
            break;
        }

        case Cmd::Raw: {
            uint32_t address = 0;
            uint32_t value = 0;
            if (argc < 3) {
                return fail("usage: raw <axis> <reg> [value]");
            }
            if (!axis_tok(argv[1], &c.body.raw.axis) ||
                !hex_tok(argv[2], &address) || address > 0x7F) {
                return fail("bad argument");
            }
            c.body.raw.reg = (uint8_t)address;
            c.body.raw.write = false;
            c.body.raw.value = 0;
            if (argc >= 4) {
                if (!hex_tok(argv[3], &value)) {
                    return fail("bad value");
                }
                if (address == 0x04) {
                    return fail("refusing OTP_PROG writes");
                }
                c.body.raw.write = true;
                c.body.raw.value = value;
            }
            break;
        }

        case Cmd::Span: {
            c.body.span.list = argc < 2;
            c.body.span.run = false;
            c.body.span.axis = 0;
            c.body.span.turns = 0;
            if (c.body.span.list) {
                break;
            }
            uint8_t argi = 1;
            if (eq(argv[1], "run")) {
                c.body.span.run = true;
                argi = 2;
            }
            if (argc <= (int)argi) {
                return fail("usage: span [run] <axis> <turns 0..4095>");
            }
            uint32_t turns = 0;
            if (!axis_tok(argv[argi], &c.body.span.axis)) {
                return fail("bad axis");
            }
            if (argc < (int)(argi + 2) || !u32_max(argv[argi + 1], 4095, &turns)) {
                return fail("usage: span [run] <axis> <turns 0..4095>");
            }
            c.body.span.turns = (uint16_t)turns;
            break;
        }

        case Cmd::Home: {
            HomeArg& h = c.body.home;
            h.sub = HomeArg::Sub::Status;
            h.set_start_ma = false;
            h.set_speed = false;
            h.set_sgthrs = false;
            h.set_accel = false;
            h.set_settle = false;
            h.set_sign = false;
            h.set_geometry = false;
            h.set_cap = false;
            if (argc < 2) {
                break;
            }
            if (eq(argv[1], "stop")) {
                h.sub = HomeArg::Sub::Stop;
                break;
            }
            if (eq(argv[1], "status")) {
                h.sub = HomeArg::Sub::Status;
                break;
            }
            if (eq(argv[1], "log")) {
                h.sub = (argc >= 3 && eq(argv[2], "clear"))
                            ? HomeArg::Sub::LogClear
                            : HomeArg::Sub::Log;
                break;
            }
            h.sub = HomeArg::Sub::Start;
            if (!axis_tok(argv[1], &h.axis)) {
                return fail("bad axis");
            }
            uint32_t value = 0;
            if (argc >= 3) {
                if (!u32_max(argv[2], 800, &value)) {
                    return fail("bad start_ma");
                }
                h.set_start_ma = true;
                h.start_ma = (uint16_t)value;
            }
            if (argc >= 4) {
                if (!u32_range(argv[3], 32, 0xFFFFFFFFu, &value)) {
                    return fail("bad speed_hz");
                }
                h.set_speed = true;
                h.speed_hz = value;
            }
            if (argc >= 5) {
                if (!u32_max(argv[4], 255, &value)) {
                    return fail("bad sgthrs");
                }
                h.set_sgthrs = true;
                h.sgthrs = (uint8_t)value;
            }
            if (argc >= 6) {
                if (!u32_range(argv[5], 32, 1000000u, &value)) {
                    return fail("bad accel");
                }
                h.set_accel = true;
                h.accel_hz2 = value;
            }
            if (argc >= 7) {
                if (!u32_max(argv[6], 60000u, &value)) {
                    return fail("bad settle_ms");
                }
                h.set_settle = true;
                h.settle_ms = value;
            }
            if (argc >= 8) {
                int32_t dir = 0;
                if (!i32_tok(argv[7], &dir) || (dir != 1 && dir != -1)) {
                    return fail("bad dir (1 or -1)");
                }
                h.set_sign = true;
                h.up_sign = (int8_t)dir;
            }
            if (argc >= 10) {
                if (!home_geometry(h.axis, microsteps[h.axis], argv[8], argv[9], &h)) {
                    return fail("bad backoff_mm/circ_mm");
                }
            }
            if (argc >= 11) {
                if (!u32_range(argv[10], 1, 4000000u, &value)) {
                    return fail("bad cap_steps");
                }
                h.set_cap = true;
                h.max_travel_steps = (int32_t)value;
            }
            break;
        }

        case Cmd::Accel: {
            if (argc < 3) {
                return fail("usage: accel <axis> <steps_s2>");
            }
            if (!axis_tok(argv[1], &c.body.accel.axis) ||
                !u32_range(argv[2], 1, 1000000u, &c.body.accel.steps_s2)) {
                return fail("bad argument");
            }
            break;
        }

        case Cmd::Cosine: {
            CosineArg& s = c.body.cosine;
            s.sub = CosineArg::Sub::Status;
            s.set_sign = false;
            s.set_cycles = false;
            if (argc < 2) {
                break;
            }
            if (eq(argv[1], "stop")) {
                s.sub = CosineArg::Sub::Stop;
                break;
            }
            if (eq(argv[1], "status")) {
                s.sub = CosineArg::Sub::Status;
                break;
            }
            s.sub = CosineArg::Sub::Start;
            if (argc < 5 || !axis_tok(argv[1], &s.axis) ||
                !u32_tok(argv[2], &s.amp_mm) ||
                !u32_tok(argv[3], &s.period_ms) ||
                !u32_tok(argv[4], &s.circ_mm)) {
                return fail("usage: cosine <axis> <amp_mm> <period_ms> <circ_mm> [up_sign] [cycles]");
            }
            int32_t sign = -1;
            if (argc >= 6) {
                if (!i32_tok(argv[5], &sign)) {
                    return fail("bad up_sign");
                }
                s.set_sign = true;
            }
            if (argc >= 7) {
                if (!u32_tok(argv[6], &s.cycles)) {
                    return fail("bad cycles");
                }
                s.set_cycles = true;
            }
            s.up_sign = (int8_t)sign;
            s.cycles = s.set_cycles ? s.cycles : 1;
            break;
        }

        case Cmd::Move: {
            if (argc < 4) {
                return fail("usage: move <axis> <steps> <hz>");
            }
            if (!axis_tok(argv[1], &c.body.move.axis) ||
                !i32_tok(argv[2], &c.body.move.steps) ||
                !u32_range(argv[3], 1, 0xFFFFFFFFu, &c.body.move.hz)) {
                return fail("bad argument");
            }
            break;
        }

        case Cmd::Run: {
            uint32_t forward = 1;
            if (argc < 3) {
                return fail("usage: run <axis> <hz> [0|1]");
            }
            if (!axis_tok(argv[1], &c.body.run.axis) ||
                !u32_range(argv[2], 1, 0xFFFFFFFFu, &c.body.run.hz)) {
                return fail("bad argument");
            }
            if (argc >= 4 && !u32_tok(argv[3], &forward)) {
                return fail("bad direction");
            }
            c.body.run.forward = forward != 0;
            break;
        }

        case Cmd::Stop: {
            c.body.stop.all = argc < 2;
            c.body.stop.axis = 0;
            if (!c.body.stop.all && !axis_tok(argv[1], &c.body.stop.axis)) {
                return fail("bad axis");
            }
            break;
        }

        case Cmd::Enable: {
            uint32_t enabled = 0;
            if (argc < 3) {
                return fail("usage: enable <axis> <0|1>");
            }
            if (!axis_tok(argv[1], &c.body.enable.axis) ||
                !u32_tok(argv[2], &enabled)) {
                return fail("bad argument");
            }
            c.body.enable.enable = enabled != 0;
            break;
        }

        case Cmd::Quiet: {
            c.body.quiet.set = false;
            c.body.quiet.value = false;
            if (argc >= 2) {
                if (eq(argv[1], "on") || eq(argv[1], "1")) {
                    c.body.quiet.set = true;
                    c.body.quiet.value = true;
                } else if (eq(argv[1], "off") || eq(argv[1], "0")) {
                    c.body.quiet.set = true;
                    c.body.quiet.value = false;
                } else {
                    return fail("usage: quiet [on|off]");
                }
            }
            break;
        }

        case Cmd::Bbprobe: {
            c.body.bbprobe.all = true;
            c.body.bbprobe.address = 0;
            if (argc >= 2) {
                uint32_t address = 0;
                if (!u32_max(argv[1], 3, &address)) {
                    return fail("bad bbprobe address");
                }
                c.body.bbprobe.all = false;
                c.body.bbprobe.address = (uint8_t)address;
            }
            break;
        }

        case Cmd::Diag: {
            c.body.diag.clear = argc >= 2 && eq(argv[1], "clear");
            c.body.diag.path = argc >= 2 && eq(argv[1], "path");
            break;
        }

        case Cmd::WireTime: {
            c.body.wiretime.reset = argc >= 2 && eq(argv[1], "reset");
            c.body.wiretime.set_thr = argc >= 2 && eq(argv[1], "thr");
            c.body.wiretime.set_en =
                argc >= 2 && (eq(argv[1], "on") || eq(argv[1], "off"));
            c.body.wiretime.enable = argc >= 2 && eq(argv[1], "on");
            if (c.body.wiretime.set_thr) {
                if (argc < 3 || !u32_tok(argv[2], &c.body.wiretime.thr_us)) {
                    return fail("usage: wiretime thr <us>");
                }
            } else if (argc >= 2 && !c.body.wiretime.reset &&
                       !c.body.wiretime.set_en) {
                return fail("usage: wiretime [reset | thr <us> | on | off]");
            }
            break;
        }
        default:
            return fail("unknown command");
    }
    return result;
}

homing_core::Config home_config(const HomeArg& arg,
                                const homing_core::Config& base) {
    homing_core::Config c = base;
    if (arg.set_start_ma) c.start_ma = arg.start_ma;
    if (arg.set_speed) c.speed_hz = arg.speed_hz;
    if (arg.set_sgthrs) c.sgthrs = arg.sgthrs;
    if (arg.set_accel) c.accel_hz2 = arg.accel_hz2;
    if (arg.set_settle) c.settle_ms = arg.settle_ms;
    if (arg.set_sign) c.up_sign = arg.up_sign;
    if (arg.set_geometry) {
        c.backoff_steps = arg.backoff_steps;
        c.pre_down_steps = arg.pre_down_steps;
        c.settle_steps = arg.settle_steps;
    }
    if (arg.set_cap) {
        c.max_travel_steps = arg.max_travel_steps;
    }
    return c;
}

bool blocked_by_homing(Cmd cmd) {
    switch (cmd) {
        case Cmd::Cur:
        case Cmd::Sg:
        case Cmd::Mode:
        case Cmd::Tcool:
        case Cmd::Micro:
        case Cmd::Chop:
        case Cmd::Pwm:
        case Cmd::Move:
        case Cmd::Run:
        case Cmd::Enable:
            return true;
        default:
            return false;
    }
}

bool blocked_by_thermal_latch(Cmd cmd) {
    switch (cmd) {
        case Cmd::Move:
        case Cmd::Run:
        case Cmd::Home:
        case Cmd::Span:
        case Cmd::Cosine:
        case Cmd::Enable:
        case Cmd::Reinit:
            return true;
        default:
            return false;
    }
}

bool allowed_during_sine(Cmd cmd) {
    switch (cmd) {
        case Cmd::Cosine:
        case Cmd::Status:
        case Cmd::Read:
        case Cmd::Stats:
        case Cmd::Diag:
        case Cmd::Quiet:
        case Cmd::Stop:
        case Cmd::Help:
            return true;
        default:
            return false;
    }
}

LineReader::LineReader(char* buffer, uint32_t capacity)
    : buffer_(buffer), capacity_(capacity), length_(0), discard_(false) {}

void LineReader::reset() {
    length_ = 0;
    discard_ = false;
}

bool LineReader::feed(int byte) {
    if (byte == '\r' || byte == '\n') {
        const bool ready = !discard_ && length_ > 0;
        if (ready) {
            buffer_[length_] = '\0';
        }
        reset();
        return ready;
    }
    if (discard_ || buffer_ == nullptr) {
        return false;
    }
    if (length_ + 1u < capacity_) {
        buffer_[length_++] = (char)byte;
    } else {
        length_ = 0;
        discard_ = true;
    }
    return false;
}

bool arm_line(const char* line) {
    if (line == nullptr) return false;
    for (const char* p = line; *p != '\0'; ++p) {
        const unsigned char c = (unsigned char)*p;
        if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return true;
    }
    return false;
}

// quiet mutes only the periodic CAN statistics; every other log follows
// arming alone.
bool can_stats_visible(bool armed, bool quiet) { return armed && !quiet; }

bool console_log_visible(bool armed, bool /*quiet*/) { return armed; }

bool ConsoleArmer::feed(const char* line) {
    if (!s_armed) {
        if (!arm_line(line)) return false;
        s_armed = true;
    }
    return true;
}

Guard move_guard(bool driver_ready, bool axis_enabled) {
    if (!driver_ready) return Guard::NotReady;
    if (!axis_enabled) return Guard::Disabled;
    return Guard::Ok;
}

Guard enable_guard(bool driver_ready) {
    return driver_ready ? Guard::Ok : Guard::NotReady;
}

Guard mode_guard(bool axis_running) {
    return axis_running ? Guard::Running : Guard::Ok;
}

Guard micro_guard(bool axis_running, bool homing_busy, bool playback_active,
                  bool sine_active, bool span_busy) {
    if (axis_running || homing_busy || playback_active || sine_active ||
        span_busy) {
        return Guard::Busy;
    }
    return Guard::Ok;
}

Guard sample_guard(bool any_axis_running) {
    return any_axis_running ? Guard::Running : Guard::Ok;
}

Guard sweep_guard(bool uart_baud_known, bool homing_busy) {
    if (!uart_baud_known) return Guard::NoBaud;
    if (homing_busy) return Guard::Busy;
    return Guard::Ok;
}

bool micro_rescale_steps_per_mm(int32_t old_q16, uint16_t old_micro,
                                uint16_t new_micro, int32_t* out) {
    if (out == nullptr || old_q16 <= 0 || old_micro == 0 || new_micro == 0) {
        return false;
    }
    const int64_t scaled =
        (int64_t)old_q16 * (int64_t)new_micro / (int64_t)old_micro;
    if (scaled < MC_STEPS_PER_MM_Q16_MIN ||
        scaled > MC_STEPS_PER_MM_Q16_MAX) {
        return false;
    }
    *out = (int32_t)scaled;
    return true;
}

}  // namespace bench_core
