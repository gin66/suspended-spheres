#include "bench_console.h"

#include <Arduino.h>
#include <pico/bootrom.h>
#include <string.h>

#include "bench_core.h"
#include "homing.h"
#include "sine.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace bench_console {
namespace {

constexpr size_t kLineLength = 96;
constexpr int32_t kBenchAccel = 2000;
int32_t s_move_accel[tmc2209::kDriverCount] = {kBenchAccel, kBenchAccel,
                                               kBenchAccel, kBenchAccel};

char s_line[kLineLength];
size_t s_length = 0;
bool s_discard = false;
bool s_quiet = false;
bool s_reinit_requested = false;

void print_result(bool ok) {
    Serial.println(ok ? "ok" : "FAILED");
}

void print_axes() {
    Serial.print("tmc");
    Serial.print(0);
    Serial.print("..");
    Serial.println((int)(tmc2209::kDriverCount - 1));
}

void print_help() {
    Serial.println("bench commands:");
    Serial.println("  status [axis]              read DRV_STATUS, SG_RESULT, TSTEP");
    Serial.println("  read <axis>                read all registers + expected init values");
    Serial.println("  stats [axis]               UART read/write/IFCNT health counters");
    Serial.println("  reinit                     stop, re-run TMC bring-up; axes stay disabled");
    Serial.println("  quiet [on|off]             silence periodic CAN stats and command logs");
    Serial.println("  bootsel                    reboot into the RP2040 USB boot ROM");
    Serial.println("  selftest                   bit-banged TX pad readback");
    Serial.println("  scan                       read GCONF at UART addresses 0..3");
    Serial.println("  bbprobe [addr]             pure bit-banged GCONF read + raw samples");
    Serial.println("  line [us]                  release GPIO9 and report bus level/edges");
    Serial.println("  idle [bits]                show/set idle high bits after request (0..12)");
    Serial.println("  senddelay <axis> <0..15>   SLAVECONF SENDDELAY reply gap");
    Serial.println("  monitor <axis> <s> [ms]    SG/PWM/current samples; 0 s = stop");
    Serial.println("  timeuart <axis> [n]        time one SG read and one refresh, us");
    Serial.println("  sample [cycles]            UART sample period, 60..250 clk cycles");
    Serial.println("  cur <axis> <run_ma> [hold_ma]");
    Serial.println("  sg <axis> <0..255|off>     SGTHRS; off closes TCOOLTHRS");
    Serial.println("  mode <axis> <stealth|spread>  chopper mode, axis stopped");
    Serial.println("  tcool <axis> <value>       TCOOLTHRS (20 bit)");
    Serial.println("  accel <axis> <steps_s2>    acceleration for move/run (default 2000)");
    Serial.println("  micro <axis> <2..256> [intpol 0|1]");
    Serial.println("  chop <axis> <hex>          raw CHOPCONF, e.g. 0x14020054");
    Serial.println("  pwm <axis> <hex>           raw PWMCONF, e.g. 0xC10D0024");
    Serial.println("  raw <axis> <reg> [value]   register access, hex e.g. 0x6C");
    Serial.println("  home <axis> [ma] [hz] [sg] [accel] [settle_ms] [dir] [backoff_mm] [circ_mm]  homing; true mm, current microsteps");
    Serial.println("  home stop                  cancel homing");
    Serial.println("  home log [clear]           dump the last search SG trace (traveled,sg,thr)");
    Serial.println("  span <axis> <turns>        full down+up excursion in turns; microstep-independent");
    Serial.println("  cosine <axis> <amp_mm> <period_ms> <circ_mm> [up_sign] [cycles]  start at upper crest; true mm");
    Serial.println("  cosine stop|status         stop or report local cosine playback (sine alias)");
    Serial.println("  move <axis> <steps> <hz>   finite move (requires enable)");
    Serial.println("  run <axis> <hz> [0|1]      continuous, 1 = forward (requires enable)");
    Serial.println("  stop [axis]");
    Serial.println("  enable <axis> <0|1>");
    Serial.println("  diag [clear]");
    print_axes();
}

void command_status(const bench_core::AxisArg& a) {
    if (!a.all) {
        tmc2209::refresh(a.axis);
        tmc2209::printDriver(a.axis);
        return;
    }
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        tmc2209::refresh(i);
        tmc2209::printDriver(i);
    }
}

void command_pos(const bench_core::AxisArg& a) {
    if (!a.all) {
        Serial.print("pos ");
        Serial.print(a.axis);
        Serial.print(" = ");
        Serial.println(stepper_axes::currentPosition(a.axis));
        return;
    }
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        Serial.print("pos ");
        Serial.print(i);
        Serial.print(" = ");
        Serial.println(stepper_axes::currentPosition(i));
    }
}

void command_read(const bench_core::AxisArg& a) {
    tmc2209::printRegisters(a.axis);
}

void command_stats(const bench_core::AxisArg& a) {
    if (a.all) {
        tmc2209::printStats();
        return;
    }
    tmc2209::checkIfcnt(a.axis);
    tmc2209::printStats(a.axis);
}

void command_current(const bench_core::CurArg& a) {
    const bool ok = tmc2209::setCurrents(a.axis, a.run_ma, a.hold_ma);
    if (!ok) {
        print_result(false);
        return;
    }
    tmc2209::refresh(a.axis);
    tmc2209::printDriver(a.axis);
}

void command_sg(const bench_core::SgArg& a) {
    if (a.off) {
        print_result(tmc2209::setTcoolthrs(a.axis, 0));
        return;
    }
    print_result(tmc2209::setStallGuard(a.axis, a.value));
}

void command_mode(const bench_core::ModeArg& a) {
    if (stepper_axes::isRunning(a.axis)) {
        Serial.println("stop the axis before changing mode");
        return;
    }
    print_result(tmc2209::setSpreadCycle(a.axis, a.spread));
}

void command_tcool(const bench_core::TcoolArg& a) {
    print_result(tmc2209::setTcoolthrs(a.axis, a.value));
}

void command_micro(const bench_core::MicroArg& a) {
    print_result(tmc2209::setMicrosteps(a.axis, a.microsteps, a.intpol));
}

void command_hex(const bench_core::AxisHexArg& a, bool pwm) {
    print_result(pwm ? tmc2209::setPwmConf(a.axis, a.value)
                     : tmc2209::setChopper(a.axis, a.value));
}

void command_senddelay(const bench_core::SendDelayArg& a) {
    print_result(tmc2209::setSendDelay(a.axis, a.delay));
}

void command_monitor(const bench_core::MonitorArg& a) {
    print_result(tmc2209::startMonitor(a.axis, a.seconds * 1000u,
                                       a.interval_ms));
}

void command_timeuart(const bench_core::TimeUartArg& a) {
    tmc2209::timeUart(a.axis, a.n);
}

void command_sample(const bench_core::SampleArg& a) {
    if (a.query) {
        Serial.print("sample ");
        Serial.print(tmc2209::sampleCycles());
        Serial.print(" cyc, ");
        Serial.print(tmc2209::uartBaud());
        Serial.println(" Baud");
        return;
    }
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        if (stepper_axes::isRunning(i)) {
            Serial.println("stop all axes before changing the sample rate");
            return;
        }
    }
    if (!tmc2209::setSampleCycles(a.cycles)) {
        Serial.println("usage: sample <60..250>");
        return;
    }
    Serial.print("sample ");
    Serial.print(tmc2209::sampleCycles());
    Serial.print(" cyc, ");
    Serial.print(tmc2209::uartBaud());
    Serial.println(" Baud");
}

void command_line(const bench_core::LineArg& a) {
    tmc2209::sampleLine(a.us);
}

void command_idle(const bench_core::IdleArg& a) {
    if (!a.query && !tmc2209::setIdleBits(a.bits)) {
        Serial.println("usage: idle <0..12> bits");
        return;
    }
    Serial.print("idle: ");
    Serial.print(tmc2209::idleBits());
    Serial.println(" bits");
}

void command_raw(const bench_core::RawArg& a) {
    if (a.write && !tmc2209::writeRegister(a.axis, a.reg, a.value)) {
        Serial.println("write refused");
        return;
    }
    uint32_t readback = 0;
    if (!tmc2209::readRegister(a.axis, a.reg, &readback)) {
        Serial.println("read FAILED");
        return;
    }
    Serial.print("0x");
    Serial.println(readback, HEX);
}

void command_span(const bench_core::SpanArg& a) {
    if (a.list) {
        for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
            Serial.print("span tmc");
            Serial.print(i);
            Serial.print("@");
            Serial.print(i);
            Serial.print(" turns=");
            Serial.println(homing::spanTurns(i));
        }
        return;
    }
    if (!homing::setSpanTurns(a.axis, a.turns)) {
        Serial.println("bad axis");
        return;
    }
    Serial.print("span tmc");
    Serial.print(a.axis);
    Serial.print("@");
    Serial.print(a.axis);
    Serial.print(" turns=");
    Serial.println(homing::spanTurns(a.axis));
}

void command_home(const bench_core::HomeArg& a) {
    if (a.sub == bench_core::HomeArg::Sub::Stop) {
        homing::cancel();
        Serial.println("home: cancel requested");
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::Status) {
        homing::printState();
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::Log) {
        if (homing::busy()) {
            Serial.println("home in progress");
        } else {
            homing::logPrint();
        }
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::LogClear) {
        homing::logClear();
        Serial.println("home log: cleared");
        return;
    }
    homing::Config config = homing::defaults();
    if (a.set_start_ma) config.start_ma = a.start_ma;
    if (a.set_speed) config.speed_hz = a.speed_hz;
    if (a.set_sgthrs) config.sgthrs = a.sgthrs;
    if (a.set_accel) config.accel_hz2 = a.accel_hz2;
    if (a.set_settle) config.settle_ms = a.settle_ms;
    if (a.set_sign) config.up_sign = a.up_sign;
    if (a.set_geometry) {
        config.backoff_steps = a.backoff_steps;
        config.pre_down_steps = a.pre_down_steps;
        config.settle_steps = a.settle_steps;
    }
    config.microsteps = tmc2209::microsteps(a.axis);
    if (!homing::start((uint8_t)(1u << a.axis), &config)) {
        Serial.println("home: rejected (busy, not ready, or axis running)");
    }
}

void command_accel(const bench_core::AccelArg& a) {
    s_move_accel[a.axis] = (int32_t)a.steps_s2;
    stepper_axes::setAcceleration(a.axis, s_move_accel[a.axis]);
    Serial.print("accel ");
    Serial.print(a.axis);
    Serial.print(" = ");
    Serial.println(a.steps_s2);
}

void command_cosine(const bench_core::CosineArg& a) {
    if (a.sub == bench_core::CosineArg::Sub::Stop) {
        sine::stop();
        Serial.println("sine: stopped");
        return;
    }
    if (a.sub == bench_core::CosineArg::Sub::Status) {
        sine::Snapshot st = {};
        sine::snapshot(&st);
        Serial.print("sine: state=");
        Serial.print(st.faulted ? "fault" : (st.active ? "running" : "idle"));
        if (st.axis < tmc2209::kDriverCount) {
            Serial.print(" ax=");
            Serial.print(st.axis);
            Serial.print(" amp=");
            Serial.print(st.amp_mm);
            Serial.print(" mm period=");
            Serial.print(st.period_ms);
            Serial.print(" ms chunk=");
            Serial.print(st.chunk_us);
            Serial.print(" us v_peak=");
            Serial.print(st.v_peak_mm_s);
            Serial.print(" mm/s a_peak=");
            Serial.print(st.a_peak_mm_s2);
            Serial.print(" mm/s2 chunk=");
            Serial.print(st.chunk_index);
            Serial.print("/");
            Serial.print(st.chunk_total);
        }
        Serial.println();
        return;
    }
    if (!sine::start(a.axis, a.amp_mm, a.period_ms, a.circ_mm, a.up_sign,
                     a.cycles)) {
        Serial.println("cosine: rejected");
    }
}

void command_move(const bench_core::MoveArg& a) {
    if (!tmc2209::ready(a.axis)) {
        Serial.println("driver not ready");
        return;
    }
    if (!stepper_axes::isAxisEnabled(a.axis)) {
        Serial.print("axis ");
        Serial.print(a.axis);
        Serial.print(" disabled; use enable ");
        Serial.print(a.axis);
        Serial.println(" 1");
        return;
    }
    stepper_axes::setSpeed(a.axis, a.hz);
    stepper_axes::setAcceleration(a.axis, s_move_accel[a.axis]);
    if (stepper_axes::move(a.axis, a.steps)) {
        Serial.print("queued ");
        Serial.print(a.steps);
        Serial.print(" steps at ");
        Serial.print(a.hz);
        Serial.println(" Hz");
    } else {
        print_result(false);
    }
}

void command_run(const bench_core::RunArg& a) {
    if (!tmc2209::ready(a.axis)) {
        Serial.println("driver not ready");
        return;
    }
    if (!stepper_axes::isAxisEnabled(a.axis)) {
        Serial.print("axis ");
        Serial.print(a.axis);
        Serial.print(" disabled; use enable ");
        Serial.print(a.axis);
        Serial.println(" 1");
        return;
    }
    stepper_axes::setSpeed(a.axis, a.hz);
    stepper_axes::setAcceleration(a.axis, s_move_accel[a.axis]);
    print_result(stepper_axes::run(a.axis, a.forward));
}

void command_stop(const bench_core::StopArg& a) {
    if (homing::busy()) {
        homing::cancel();
    }
    if (a.all) {
        stepper_axes::stopAll();
        Serial.println("stopped all");
        return;
    }
    stepper_axes::stop(a.axis);
    Serial.println("stopped");
}

void command_enable(const bench_core::EnableArg& a) {
    if (a.enable && !tmc2209::ready(a.axis)) {
        Serial.println("driver not ready");
        return;
    }
    stepper_axes::setAxisEnabled(a.axis, a.enable);
    print_result(true);
}

void command_diag(bool clear) {
    if (clear) {
        tmc2209::clearDiagEvents();
        Serial.println("diag events cleared");
        return;
    }
    Serial.print("diag=");
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        Serial.print(tmc2209::diagSticky(i) ? 1 : 0);
    }
    Serial.println();
}

void command_quiet(const bench_core::QuietArg& a) {
    if (a.set) {
        s_quiet = a.value;
    } else {
        s_quiet = !s_quiet;
    }
    Serial.print("logs ");
    Serial.println(s_quiet ? "off" : "on");
}

void command_bootsel() {
    Serial.println("rebooting into BOOTSEL (RPI-RP2)");
    Serial.flush();
    reset_usb_boot(0, 0);
}

bool homing_locked(bench_core::Cmd cmd) {
    return cmd == bench_core::Cmd::Cur || cmd == bench_core::Cmd::Sg ||
           cmd == bench_core::Cmd::Mode || cmd == bench_core::Cmd::Tcool ||
           cmd == bench_core::Cmd::Micro || cmd == bench_core::Cmd::Chop ||
           cmd == bench_core::Cmd::Pwm || cmd == bench_core::Cmd::Move ||
           cmd == bench_core::Cmd::Run || cmd == bench_core::Cmd::Enable;
}

bool sine_allows(bench_core::Cmd cmd) {
    return cmd == bench_core::Cmd::Cosine || cmd == bench_core::Cmd::Status ||
           cmd == bench_core::Cmd::Read || cmd == bench_core::Cmd::Stats ||
           cmd == bench_core::Cmd::Diag || cmd == bench_core::Cmd::Quiet ||
           cmd == bench_core::Cmd::Stop || cmd == bench_core::Cmd::Help;
}

void execute(char* line) {
    uint16_t microsteps[bench_core::kAxisCount];
    for (uint8_t i = 0; i < bench_core::kAxisCount; ++i) {
        microsteps[i] = tmc2209::microsteps(i);
    }
    const bench_core::ParseResult parsed =
        bench_core::parse(line, microsteps);
    if (!parsed.ok) {
        Serial.println(parsed.error);
        return;
    }
    const bench_core::Cmd cmd = parsed.command.cmd;
    if (homing::busy() && homing_locked(cmd)) {
        Serial.println("home in progress; use stop");
        return;
    }
    if (sine::active()) {
        if (!sine_allows(cmd)) {
            Serial.println("sine active; use sine stop");
            return;
        }
        if (cmd == bench_core::Cmd::Stop) {
            sine::stop();
        }
    }

    switch (cmd) {
        case bench_core::Cmd::Help:
            print_help();
            break;
        case bench_core::Cmd::Status:
            command_status(parsed.command.body.axis);
            break;
        case bench_core::Cmd::Pos:
            command_pos(parsed.command.body.axis);
            break;
        case bench_core::Cmd::Read:
            command_read(parsed.command.body.axis);
            break;
        case bench_core::Cmd::Stats:
            command_stats(parsed.command.body.axis);
            break;
        case bench_core::Cmd::Cur:
            command_current(parsed.command.body.cur);
            break;
        case bench_core::Cmd::Sg:
            command_sg(parsed.command.body.sg);
            break;
        case bench_core::Cmd::Mode:
            command_mode(parsed.command.body.mode);
            break;
        case bench_core::Cmd::Tcool:
            command_tcool(parsed.command.body.tcool);
            break;
        case bench_core::Cmd::Micro:
            command_micro(parsed.command.body.micro);
            break;
        case bench_core::Cmd::Chop:
            command_hex(parsed.command.body.axis_hex, false);
            break;
        case bench_core::Cmd::Pwm:
            command_hex(parsed.command.body.axis_hex, true);
            break;
        case bench_core::Cmd::SendDelay:
            command_senddelay(parsed.command.body.send_delay);
            break;
        case bench_core::Cmd::Monitor:
            command_monitor(parsed.command.body.monitor);
            break;
        case bench_core::Cmd::TimeUart:
            command_timeuart(parsed.command.body.time_uart);
            break;
        case bench_core::Cmd::Sample:
            command_sample(parsed.command.body.sample);
            break;
        case bench_core::Cmd::Line:
            command_line(parsed.command.body.line);
            break;
        case bench_core::Cmd::Idle:
            command_idle(parsed.command.body.idle);
            break;
        case bench_core::Cmd::Raw:
            command_raw(parsed.command.body.raw);
            break;
        case bench_core::Cmd::Span:
            command_span(parsed.command.body.span);
            break;
        case bench_core::Cmd::Home:
            command_home(parsed.command.body.home);
            break;
        case bench_core::Cmd::Accel:
            command_accel(parsed.command.body.accel);
            break;
        case bench_core::Cmd::Cosine:
            command_cosine(parsed.command.body.cosine);
            break;
        case bench_core::Cmd::Move:
            command_move(parsed.command.body.move);
            break;
        case bench_core::Cmd::Run:
            command_run(parsed.command.body.run);
            break;
        case bench_core::Cmd::Stop:
            command_stop(parsed.command.body.stop);
            break;
        case bench_core::Cmd::Enable:
            command_enable(parsed.command.body.enable);
            break;
        case bench_core::Cmd::Bootsel:
            command_bootsel();
            break;
        case bench_core::Cmd::Quiet:
            command_quiet(parsed.command.body.quiet);
            break;
        case bench_core::Cmd::Reinit:
            s_reinit_requested = true;
            Serial.println("reinit requested");
            break;
        case bench_core::Cmd::Selftest:
            tmc2209::selftest();
            break;
        case bench_core::Cmd::Scan:
            tmc2209::scanAddresses();
            break;
        case bench_core::Cmd::Bbprobe:
            if (parsed.command.body.bbprobe.all) {
                tmc2209::bbProbeAll();
            } else {
                tmc2209::bbProbe(parsed.command.body.bbprobe.address);
            }
            break;
        case bench_core::Cmd::Diag:
            command_diag(parsed.command.body.quiet.set);
            break;
    }
}

}  // namespace

void begin() {
    s_length = 0;
    s_discard = false;
    s_quiet = false;
    s_reinit_requested = false;
    Serial.println("bench console: type help");
}

bool take_reinit_request() {
    const bool requested = s_reinit_requested;
    s_reinit_requested = false;
    return requested;
}

bool logs_enabled() {
    return !s_quiet;
}

void poll() {
    while (Serial.available() > 0) {
        const int c = Serial.read();
        if (c < 0) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (!s_discard && s_length > 0) {
                s_line[s_length] = '\0';
                execute(s_line);
            }
            s_length = 0;
            s_discard = false;
            continue;
        }
        if (s_discard) {
            continue;
        }
        if (s_length + 1 < kLineLength) {
            s_line[s_length++] = (char)c;
        } else {
            s_length = 0;
            s_discard = true;
        }
    }
}

}  // namespace bench_console
