#include "bench_console.h"

#include <Arduino.h>
#include <pico/bootrom.h>
#include <stdlib.h>
#include <string.h>

#include "board_pins.h"
#include "homing.h"
#include "sine.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace bench_console {
namespace {

constexpr uint8_t kMaxArgs = 12;
constexpr size_t kLineLength = 96;
constexpr int32_t kBenchAccel = 2000;
int32_t s_move_accel[tmc2209::kDriverCount] = {kBenchAccel, kBenchAccel,
                                               kBenchAccel, kBenchAccel};

char s_line[kLineLength];
size_t s_length = 0;
bool s_discard = false;
bool s_quiet = false;
bool s_reinit_requested = false;

bool parse_u32(const char* text, uint32_t* value) {
    if (text == nullptr || *text == '\0' || *text == '-') {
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

bool parse_hex(const char* text, uint32_t* value) {
    if (text == nullptr || *text == '\0' || *text == '-') {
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

bool parse_i32(const char* text, int32_t* value) {
    if (text == nullptr || *text == '\0') {
        return false;
    }
    char* end = nullptr;
    const long parsed = strtol(text, &end, 0);
    if (end == text || *end != '\0') {
        return false;
    }
    *value = (int32_t)parsed;
    return true;
}

bool parse_axis(const char* text, uint8_t* axis) {
    uint32_t value = 0;
    if (!parse_u32(text, &value) || value >= tmc2209::kDriverCount) {
        return false;
    }
    *axis = (uint8_t)value;
    return true;
}

void print_result(bool ok) {
    Serial.println(ok ? "ok" : "FAILED");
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
    Serial.println("  home <axis> [ma] [hz] [sg] [accel] [settle_ms] [dir] [backoff_mm] [circ_mm] [mon]  homing; true mm, current microsteps");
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
}

void command_status(int argc, char** argv) {
    if (argc >= 2) {
        uint8_t axis = 0;
        if (!parse_axis(argv[1], &axis)) {
            Serial.println("bad axis");
            return;
        }
        tmc2209::refresh(axis);
        tmc2209::printDriver(axis);
        return;
    }
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        tmc2209::refresh(i);
        tmc2209::printDriver(i);
    }
}

void command_pos(int argc, char** argv) {
    if (argc < 2) {
        for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
            Serial.print("pos ");
            Serial.print(i);
            Serial.print(" = ");
            Serial.println(stepper_axes::currentPosition(i));
        }
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    Serial.print("pos ");
    Serial.print(axis);
    Serial.print(" = ");
    Serial.println(stepper_axes::currentPosition(axis));
}

void command_read(int argc, char** argv) {
    if (argc < 2) {
        Serial.println("usage: read <axis>");
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    tmc2209::printRegisters(axis);
}

void command_current(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: cur <axis> <run_ma> [hold_ma]");
        return;
    }
    uint8_t axis = 0;
    uint32_t run_ma = 0;
    uint32_t hold_ma = 0;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &run_ma)) {
        Serial.println("bad argument");
        return;
    }
    hold_ma = run_ma;
    if (argc >= 4 && !parse_u32(argv[3], &hold_ma)) {
        Serial.println("bad hold_ma");
        return;
    }
    const bool ok = tmc2209::setCurrents(axis, (uint16_t)run_ma,
                                         (uint16_t)hold_ma);
    if (!ok) {
        print_result(false);
        return;
    }
    tmc2209::refresh(axis);
    tmc2209::printDriver(axis);
}

void command_stats(int argc, char** argv) {
    if (argc < 2) {
        tmc2209::printStats();
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    tmc2209::checkIfcnt(axis);
    tmc2209::printStats(axis);
}

void command_sg(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: sg <axis> <0..255|off>");
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    if (strcmp(argv[2], "off") == 0) {
        // SGTHRS = 0 is not "off"; it sets the threshold to 0. Close the
        // velocity window instead so the StallGuard result cannot pulse DIAG.
        print_result(tmc2209::setTcoolthrs(axis, 0));
        return;
    }
    uint32_t value = 0;
    if (!parse_u32(argv[2], &value) || value > 255) {
        Serial.println("bad argument");
        return;
    }
    print_result(tmc2209::setStallGuard(axis, (uint8_t)value));
}

void command_mode(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: mode <axis> <stealth|spread>");
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    bool spread = false;
    if (strcmp(argv[2], "spread") == 0) {
        spread = true;
    } else if (strcmp(argv[2], "stealth") != 0) {
        Serial.println("mode: stealth|spread");
        return;
    }
    if (stepper_axes::isRunning(axis)) {
        Serial.println("stop the axis before changing mode");
        return;
    }
    print_result(tmc2209::setSpreadCycle(axis, spread));
}

void command_tcool(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: tcool <axis> <value>");
        return;
    }
    uint8_t axis = 0;
    uint32_t value = 0;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &value) ||
        value > 0xFFFFF) {
        Serial.println("bad argument");
        return;
    }
    print_result(tmc2209::setTcoolthrs(axis, value));
}

void command_micro(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: micro <axis> <2..256> [intpol 0|1]");
        return;
    }
    uint8_t axis = 0;
    uint32_t microsteps = 0;
    uint32_t intpol = 1;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &microsteps)) {
        Serial.println("bad argument");
        return;
    }
    if (argc >= 4 && !parse_u32(argv[3], &intpol)) {
        Serial.println("bad intpol");
        return;
    }
    print_result(tmc2209::setMicrosteps(axis, (uint16_t)microsteps,
                                        intpol != 0));
}

void command_chop(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: chop <axis> <hex>");
        return;
    }
    uint8_t axis = 0;
    uint32_t value = 0;
    if (!parse_axis(argv[1], &axis) || !parse_hex(argv[2], &value)) {
        Serial.println("bad argument");
        return;
    }
    print_result(tmc2209::setChopper(axis, value));
}

void command_senddelay(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: senddelay <axis> <0..15>");
        return;
    }
    uint8_t axis = 0;
    uint32_t value = 0;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &value) ||
        value > 15) {
        Serial.println("bad argument");
        return;
    }
    print_result(tmc2209::setSendDelay(axis, (uint8_t)value));
}

void command_monitor(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: monitor <axis> <seconds> [interval_ms]");
        return;
    }
    uint8_t axis = 0;
    uint32_t seconds = 0;
    uint32_t interval_ms = 100;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &seconds)) {
        Serial.println("bad argument");
        return;
    }
    if (argc >= 4 && !parse_u32(argv[3], &interval_ms)) {
        Serial.println("bad interval");
        return;
    }
    if (seconds > 3600u) {
        seconds = 3600u;
    }
    print_result(tmc2209::startMonitor(axis, seconds * 1000u, interval_ms));
}

void command_timeuart(int argc, char** argv) {
    if (argc < 2) {
        Serial.println("usage: timeuart <axis> [n]");
        return;
    }
    uint8_t axis = 0;
    uint32_t n = 20;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    if (argc >= 3 && (!parse_u32(argv[2], &n) || n == 0 || n > 1000)) {
        Serial.println("bad n");
        return;
    }
    tmc2209::timeUart(axis, (uint16_t)n);
}

void command_sample(int argc, char** argv) {
    if (argc < 2) {
        Serial.print("sample ");
        Serial.print(tmc2209::sampleCycles());
        Serial.print(" cyc, ");
        Serial.print(tmc2209::uartBaud());
        Serial.println(" Baud");
        return;
    }
    uint32_t cycles = 0;
    if (!parse_u32(argv[1], &cycles)) {
        Serial.println("usage: sample <60..250>");
        return;
    }
    for (uint8_t i = 0; i < board::kDriveCount; ++i) {
        if (stepper_axes::isRunning(i)) {
            Serial.println("stop all axes before changing the sample rate");
            return;
        }
    }
    if (!tmc2209::setSampleCycles(cycles)) {
        Serial.println("usage: sample <60..250>");
        return;
    }
    Serial.print("sample ");
    Serial.print(tmc2209::sampleCycles());
    Serial.print(" cyc, ");
    Serial.print(tmc2209::uartBaud());
    Serial.println(" Baud");
}

void command_line(int argc, char** argv) {
    uint32_t us = 0;
    if (argc >= 2 && !parse_u32(argv[1], &us)) {
        Serial.println("bad argument");
        return;
    }
    tmc2209::sampleLine(us);
}

void command_idle(int argc, char** argv) {
    if (argc >= 2) {
        uint32_t bits = 0;
        if (!parse_u32(argv[1], &bits) || !tmc2209::setIdleBits(bits)) {
            Serial.println("usage: idle <0..12> bits");
            return;
        }
    }
    Serial.print("idle: ");
    Serial.print(tmc2209::idleBits());
    Serial.println(" bits");
}

void command_pwm(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: pwm <axis> <hex>");
        return;
    }
    uint8_t axis = 0;
    uint32_t value = 0;
    if (!parse_axis(argv[1], &axis) || !parse_hex(argv[2], &value)) {
        Serial.println("bad argument");
        return;
    }
    print_result(tmc2209::setPwmConf(axis, value));
}

void command_raw(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: raw <axis> <reg> [value]");
        return;
    }
    uint8_t axis = 0;
    uint32_t address = 0;
    if (!parse_axis(argv[1], &axis) || !parse_hex(argv[2], &address) ||
        address > 0x7F) {
        Serial.println("bad argument");
        return;
    }
    if (argc >= 4) {
        uint32_t value = 0;
        if (!parse_hex(argv[3], &value)) {
            Serial.println("bad value");
            return;
        }
        // OTP is irreversible. The driver layer also refuses VACTUAL,
        // IHOLD_IRUN and unsafe GCONF bits.
        if (address == 0x04) {
            Serial.println("refusing OTP_PROG writes");
            return;
        }
        if (!tmc2209::writeRegister(axis, (uint8_t)address, value)) {
            Serial.println("write refused");
            return;
        }
    }
    uint32_t readback = 0;
    if (!tmc2209::readRegister(axis, (uint8_t)address, &readback)) {
        Serial.println("read FAILED");
        return;
    }
    Serial.print("0x");
    Serial.println(readback, HEX);
}

bool homing_locked_command(const char* command) {
    return strcmp(command, "cur") == 0 || strcmp(command, "sg") == 0 ||
           strcmp(command, "mode") == 0 || strcmp(command, "tcool") == 0 ||
           strcmp(command, "micro") == 0 || strcmp(command, "chop") == 0 ||
           strcmp(command, "pwm") == 0 || strcmp(command, "move") == 0 ||
           strcmp(command, "run") == 0 || strcmp(command, "enable") == 0;
}

void command_span(int argc, char** argv) {
    if (argc < 2) {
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
    uint8_t axis = 0;
    uint32_t turns = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    if (argc < 3 || !parse_u32(argv[2], &turns) || turns > 4095u) {
        Serial.println("usage: span <axis> <turns 0..4095>");
        return;
    }
    if (!homing::setSpanTurns(axis, (uint16_t)turns)) {
        Serial.println("bad axis");
        return;
    }
    Serial.print("span tmc");
    Serial.print(axis);
    Serial.print("@");
    Serial.print(axis);
    Serial.print(" turns=");
    Serial.println(homing::spanTurns(axis));
}

void command_home(int argc, char** argv) {
    if (argc < 2) {
        homing::printState();
        return;
    }
    if (strcmp(argv[1], "stop") == 0) {
        homing::cancel();
        Serial.println("home: cancel requested");
        return;
    }
    if (strcmp(argv[1], "status") == 0) {
        homing::printState();
        return;
    }
    if (strcmp(argv[1], "log") == 0) {
        if (argc >= 3 && strcmp(argv[2], "clear") == 0) {
            homing::logClear();
            Serial.println("home log: cleared");
        } else if (homing::busy()) {
            Serial.println("home in progress");
        } else {
            homing::logPrint();
        }
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    homing::Config config = homing::defaults();
    uint32_t value = 0;
    if (argc >= 3) {
        if (!parse_u32(argv[2], &value) || value > 800) {
            Serial.println("bad start_ma");
            return;
        }
        config.start_ma = (uint16_t)value;
    }
    if (argc >= 4) {
        if (!parse_u32(argv[3], &value) || value < 32) {
            Serial.println("bad speed_hz");
            return;
        }
        config.speed_hz = value;
    }
    if (argc >= 5) {
        if (!parse_u32(argv[4], &value) || value > 255) {
            Serial.println("bad sgthrs");
            return;
        }
        config.sgthrs = (uint8_t)value;
    }
    if (argc >= 6) {
        if (!parse_u32(argv[5], &value) || value < 32 || value > 1000000u) {
            Serial.println("bad accel");
            return;
        }
        config.accel_hz2 = value;
    }
    if (argc >= 7) {
        // Hold at the stop before the backoff, so the pendulum settles.
        if (!parse_u32(argv[6], &value) || value > 60000u) {
            Serial.println("bad settle_ms");
            return;
        }
        config.settle_ms = value;
    }
    if (argc >= 8) {
        int32_t dir = 0;
        if (!parse_i32(argv[7], &dir) || (dir != 1 && dir != -1)) {
            Serial.println("bad dir (1 or -1)");
            return;
        }
        config.up_sign = (int8_t)dir;
    }
    config.microsteps = tmc2209::microsteps(axis);
    if (argc >= 10) {
        uint32_t backoff_mm = 0, circ_mm = 0;
        if (!parse_u32(argv[8], &backoff_mm) || !parse_u32(argv[9], &circ_mm) ||
            circ_mm == 0 || backoff_mm > 1000) {
            Serial.println("bad backoff_mm/circ_mm");
            return;
        }
        /* The load travels C per motor turn, so steps/mm depends on both
         * the drum and the current microstep setting. */
        const uint32_t spm = 200u * tmc2209::microsteps(axis);
        config.backoff_steps =
            (int32_t)(((uint64_t)backoff_mm * spm + circ_mm / 2) / circ_mm);
        if (config.backoff_steps < 1) config.backoff_steps = 1;
        /* 50 mm free path before the up search and 40 mm of speed settle.
         * Keep r < b (the default backoff is 60 mm) for the double home. */
        config.pre_down_steps =
            (int32_t)(((uint64_t)50u * spm + circ_mm / 2) / circ_mm);
        /* Ignore DIAG to 40 mm and measure SG_RESULT over 30..40 mm. */
        config.settle_steps =
            (int32_t)(((uint64_t)40u * spm + circ_mm / 2) / circ_mm);
        config.cal_start_steps =
            (int32_t)(((uint64_t)30u * spm + circ_mm / 2) / circ_mm);
        config.cal_end_steps =
            (int32_t)(((uint64_t)40u * spm + circ_mm / 2) / circ_mm);
    }
    // The bench records the SG trace by default; `... <mon 0>` runs the
    // production path (calibration window only).
    config.monitor_sg = true;
    if (argc >= 11) {
        uint32_t mon = 1;
        if (!parse_u32(argv[10], &mon) || mon > 1) {
            Serial.println("bad mon (0|1)");
            return;
        }
        config.monitor_sg = mon != 0;
    }
    if (!homing::start((uint8_t)(1u << axis), &config)) {
        Serial.println("home: rejected (busy, not ready, or axis running)");
    }
}

void command_accel(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: accel <axis> <steps_s2>");
        return;
    }
    uint8_t axis = 0;
    uint32_t value = 0;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &value) ||
        value == 0 || value > 1000000u) {
        Serial.println("bad argument");
        return;
    }
    s_move_accel[axis] = (int32_t)value;
    stepper_axes::setAcceleration(axis, s_move_accel[axis]);
    Serial.print("accel ");
    Serial.print(axis);
    Serial.print(" = ");
    Serial.println(value);
}

void command_move(int argc, char** argv) {
    if (argc < 4) {
        Serial.println("usage: move <axis> <steps> <hz>");
        return;
    }
    uint8_t axis = 0;
    int32_t steps = 0;
    uint32_t hz = 0;
    if (!parse_axis(argv[1], &axis) || !parse_i32(argv[2], &steps) ||
        !parse_u32(argv[3], &hz) || hz == 0) {
        Serial.println("bad argument");
        return;
    }
    if (!tmc2209::ready(axis)) {
        Serial.println("driver not ready");
        return;
    }
    if (!stepper_axes::isAxisEnabled(axis)) {
        Serial.print("axis ");
        Serial.print(axis);
        Serial.print(" disabled; use enable ");
        Serial.print(axis);
        Serial.println(" 1");
        return;
    }
    stepper_axes::setSpeed(axis, hz);
    stepper_axes::setAcceleration(axis, s_move_accel[axis]);
    const bool ok = stepper_axes::move(axis, steps);
    if (ok) {
        Serial.print("queued ");
        Serial.print(steps);
        Serial.print(" steps at ");
        Serial.print(hz);
        Serial.println(" Hz");
    } else {
        print_result(false);
    }
}

void command_run(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: run <axis> <hz> [0|1]");
        return;
    }
    uint8_t axis = 0;
    uint32_t hz = 0;
    uint32_t forward = 1;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &hz) || hz == 0) {
        Serial.println("bad argument");
        return;
    }
    if (argc >= 4 && !parse_u32(argv[3], &forward)) {
        Serial.println("bad direction");
        return;
    }
    if (!tmc2209::ready(axis)) {
        Serial.println("driver not ready");
        return;
    }
    if (!stepper_axes::isAxisEnabled(axis)) {
        Serial.print("axis ");
        Serial.print(axis);
        Serial.print(" disabled; use enable ");
        Serial.print(axis);
        Serial.println(" 1");
        return;
    }
    stepper_axes::setSpeed(axis, hz);
    stepper_axes::setAcceleration(axis, s_move_accel[axis]);
    print_result(stepper_axes::run(axis, forward != 0));
}

void command_stop(int argc, char** argv) {
    if (homing::busy()) {
        homing::cancel();
    }
    if (argc < 2) {
        stepper_axes::stopAll();
        Serial.println("stopped all");
        return;
    }
    uint8_t axis = 0;
    if (!parse_axis(argv[1], &axis)) {
        Serial.println("bad axis");
        return;
    }
    stepper_axes::stop(axis);
    Serial.println("stopped");
}

void command_sine(int argc, char** argv) {
    if (argc < 2) {
        sine::printState();
        return;
    }
    if (strcmp(argv[1], "stop") == 0) {
        sine::stop();
        Serial.println("sine: stopped");
        return;
    }
    if (strcmp(argv[1], "status") == 0) {
        sine::printState();
        return;
    }
    uint8_t axis = 0;
    uint32_t amp_mm = 0, period_ms = 0, circ_mm = 0;
    if (argc < 5 || !parse_axis(argv[1], &axis) ||
        !parse_u32(argv[2], &amp_mm) || !parse_u32(argv[3], &period_ms) ||
        !parse_u32(argv[4], &circ_mm)) {
        Serial.println("usage: cosine <axis> <amp_mm> <period_ms> <circ_mm> [up_sign] [cycles]");
        return;
    }
    int32_t up_sign = -1;
    uint32_t cycles = 1;
    if (argc >= 6 && !parse_i32(argv[5], &up_sign)) {
        Serial.println("bad up_sign");
        return;
    }
    if (argc >= 7 && !parse_u32(argv[6], &cycles)) {
        Serial.println("bad cycles");
        return;
    }
    if (!sine::start(axis, amp_mm, period_ms, circ_mm, (int8_t)up_sign,
                     cycles)) {
        Serial.println("cosine: rejected");
    }
}

void command_enable(int argc, char** argv) {
    if (argc < 3) {
        Serial.println("usage: enable <axis> <0|1>");
        return;
    }
    uint8_t axis = 0;
    uint32_t enabled = 0;
    if (!parse_axis(argv[1], &axis) || !parse_u32(argv[2], &enabled)) {
        Serial.println("bad argument");
        return;
    }
    if (enabled != 0 && !tmc2209::ready(axis)) {
        Serial.println("driver not ready");
        return;
    }
    stepper_axes::setAxisEnabled(axis, enabled != 0);
    print_result(true);
}

void command_diag(int argc, char** argv) {
    if (argc >= 2 && strcmp(argv[1], "clear") == 0) {
        tmc2209::clearDiagEvents();
        Serial.println("diag events cleared");
        return;
    }
    Serial.print("diag=");
    for (uint8_t i = 0; i < board::kDriveCount; ++i) {
        Serial.print(digitalRead(board::kDrives[i].diag) ? 1 : 0);
    }
    Serial.println();
}

void command_quiet(int argc, char** argv) {
    if (argc < 2) {
        s_quiet = !s_quiet;
    } else if (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0) {
        s_quiet = true;
    } else if (strcmp(argv[1], "off") == 0 || strcmp(argv[1], "0") == 0) {
        s_quiet = false;
    } else {
        Serial.println("usage: quiet [on|off]");
        return;
    }
    Serial.print("logs ");
    Serial.println(s_quiet ? "off" : "on");
}

void command_bootsel() {
    Serial.println("rebooting into BOOTSEL (RPI-RP2)");
    Serial.flush();
    reset_usb_boot(0, 0);
}

void command_reinit() {
    s_reinit_requested = true;
    Serial.println("reinit requested");
}

void execute(char* line) {
    char* argv[kMaxArgs];
    uint8_t argc = 0;
    char* cursor = line;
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
        return;
    }

    const char* command = argv[0];
    if (homing::busy() && homing_locked_command(command)) {
        Serial.println("home in progress; use stop");
        return;
    }
    if (sine::active()) {
        const bool allowed =
            strcmp(command, "cosine") == 0 || strcmp(command, "sine") == 0 ||
            strcmp(command, "status") == 0 ||
            strcmp(command, "read") == 0 || strcmp(command, "stats") == 0 ||
            strcmp(command, "diag") == 0 || strcmp(command, "quiet") == 0 ||
            strcmp(command, "stop") == 0 || strcmp(command, "help") == 0 ||
            strcmp(command, "?") == 0;
        if (!allowed) {
            Serial.println("sine active; use sine stop");
            return;
        }
        if (strcmp(command, "stop") == 0) {
            sine::stop();
        }
    }
    if (strcmp(command, "help") == 0 || strcmp(command, "?") == 0) {
        print_help();
    } else if (strcmp(command, "status") == 0) {
        command_status(argc, argv);
    } else if (strcmp(command, "pos") == 0) {
        command_pos(argc, argv);
    } else if (strcmp(command, "read") == 0) {
        command_read(argc, argv);
    } else if (strcmp(command, "stats") == 0) {
        command_stats(argc, argv);
    } else if (strcmp(command, "cur") == 0) {
        command_current(argc, argv);
    } else if (strcmp(command, "sg") == 0) {
        command_sg(argc, argv);
    } else if (strcmp(command, "mode") == 0) {
        command_mode(argc, argv);
    } else if (strcmp(command, "tcool") == 0) {
        command_tcool(argc, argv);
    } else if (strcmp(command, "micro") == 0) {
        command_micro(argc, argv);
    } else if (strcmp(command, "chop") == 0) {
        command_chop(argc, argv);
    } else if (strcmp(command, "pwm") == 0) {
        command_pwm(argc, argv);
    } else if (strcmp(command, "senddelay") == 0) {
        command_senddelay(argc, argv);
    } else if (strcmp(command, "monitor") == 0) {
        command_monitor(argc, argv);
    } else if (strcmp(command, "timeuart") == 0) {
        command_timeuart(argc, argv);
    } else if (strcmp(command, "sample") == 0) {
        command_sample(argc, argv);
    } else if (strcmp(command, "line") == 0) {
        command_line(argc, argv);
    } else if (strcmp(command, "idle") == 0) {
        command_idle(argc, argv);
    } else if (strcmp(command, "raw") == 0) {
        command_raw(argc, argv);
    } else if (strcmp(command, "span") == 0) {
        command_span(argc, argv);
    } else if (strcmp(command, "home") == 0) {
        command_home(argc, argv);
    } else if (strcmp(command, "accel") == 0) {
        command_accel(argc, argv);
    } else if (strcmp(command, "cosine") == 0 ||
               strcmp(command, "sine") == 0) {
        command_sine(argc, argv);
    } else if (strcmp(command, "move") == 0) {
        command_move(argc, argv);
    } else if (strcmp(command, "run") == 0) {
        command_run(argc, argv);
    } else if (strcmp(command, "stop") == 0) {
        command_stop(argc, argv);
    } else if (strcmp(command, "enable") == 0) {
        command_enable(argc, argv);
    } else if (strcmp(command, "bootsel") == 0) {
        command_bootsel();
    } else if (strcmp(command, "quiet") == 0) {
        command_quiet(argc, argv);
    } else if (strcmp(command, "reinit") == 0) {
        command_reinit();
    } else if (strcmp(command, "selftest") == 0) {
        tmc2209::selftest();
    } else if (strcmp(command, "scan") == 0) {
        tmc2209::scanAddresses();
    } else if (strcmp(command, "bbprobe") == 0) {
        const int address = argc > 1 ? atoi(argv[1]) : -1;
        if (address >= 0 && address < 4) {
            tmc2209::bbProbe((uint8_t)address);
        } else {
            tmc2209::bbProbeAll();
        }
    } else if (strcmp(command, "diag") == 0) {
        command_diag(argc, argv);
    } else {
        Serial.print("unknown command: ");
        Serial.println(command);
        print_help();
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
        // Accept CR, LF and CRLF. A CRLF produces an empty second line, which
        // is ignored because only non-empty lines execute.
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
            // Drop an overlong line instead of splitting it into commands.
            s_length = 0;
            s_discard = true;
        }
    }
}

}  // namespace bench_console
