#include "bench_console.h"

#include <Arduino.h>
#include <pico/bootrom.h>
#include <string.h>

#include "bench_core.h"
#include "bench_ops.h"
#include "bsp.h"
#include "bus_sweep.h"
#include "fly_bsp_hw.h"
#include "fly_node.h"
#include "homing.h"
#include "homing_ctrl.h"
#include "motion_core.h"
#include "playback.h"
#include "sine.h"
#include "span_measure.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "tmc_wire.h"

#ifdef SS_GAP_RECORDER
#include "gap_recorder.h"
#endif

#ifndef SS_FW_VERSION
#define SS_FW_VERSION "0.0.0"
#endif
#ifndef SS_BUILD_ID
#define SS_BUILD_ID 0
#endif

namespace bench_console {

namespace {

constexpr size_t kLineLength = bench_core::kLineLength;
constexpr int32_t kBenchAccel = 2000;
int32_t s_move_accel[tmc2209::kDriverCount] = {kBenchAccel, kBenchAccel,
                                               kBenchAccel, kBenchAccel};

char s_line[kLineLength];
bench_core::LineReader s_reader(s_line, (uint32_t)kLineLength);
bench_core::ConsoleArmer s_armer;
bool s_quiet = false;
bool s_reinit_requested = false;
bool s_motion_locked = false;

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
    Serial.println("  quiet [on|off]             silence periodic CAN stats only");
    Serial.println("  bootsel                    reboot into the RP2040 USB boot ROM");
    Serial.println("  selftest                   bit-banged TX pad readback");
    Serial.println("  scan                       read GCONF at UART addresses 0..3");
    Serial.println("  bbprobe [addr]             pure bit-banged GCONF read + raw samples");
    Serial.println("  line [us]                  release GPIO9 and report bus level/edges");
    Serial.println("  idle [bits]                show/set idle high bits after request (0..12)");
    Serial.println("  senddelay <axis> <0..15>   SLAVECONF SENDDELAY reply gap");
    Serial.println("  monitor <axis> <s> [ms]    SG/PWM/current samples; 0 s = stop");
    Serial.println("  timeuart <axis> [n]        time one SG read and one refresh, us");
    Serial.println("  wiretime [reset]           masked bit-bang section timing, us (todo/24)");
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
    Serial.println("  home <axis> [ma] [hz] [sg] [accel] [settle_ms] [down] [backoff_mm] [circ_mm]  homing; true mm, current microsteps; down 1 = search down");
    Serial.println("  home stop                  cancel homing");
    Serial.println("  home log [clear]           dump the last search SG trace (traveled,sg,thr)");
    Serial.println("  span <axis> <turns>        set the stored span cap (turns)");
    Serial.println("  span run <axis> <turns>    run the down+up double-home and report turns");
    Serial.println("  cosine <axis> <amp_mm> <period_ms> <circ_mm> [cycles]  start at upper crest; true mm");
    Serial.println("  cosine stop|status         stop or report local cosine playback (sine alias)");
    Serial.println("  move <axis> <steps> <hz>   finite move (requires enable)");
    Serial.println("  run <axis> <hz> [0|1]      continuous, 1 = forward (requires enable)");
    Serial.println("  pos [axis]                 commanded step position; no arg = all axes");
    Serial.println("  stop [axis]");
    Serial.println("  enable <axis> <0|1>");
    Serial.println("  diag [clear|path]          levels; clear latches; path = end-to-end DIAG pin check");
    Serial.println("  sweep [axis]                bus timing sweep (SENDDELAY x hold)");
#ifdef SS_GAP_RECORDER
    Serial.println("  gaplog [axis] [gap_ms] [reg]  record one read on the wire (todo/24)");
#endif
    Serial.println("  version                     firmware tag and build id");
    Serial.println("  temp                        RP2040 die temperature, deg C");
#ifdef SS_BENCH_OUTPUTS_OFF
    Serial.println("  openrange                   mark homed and a 1-turn RAM span; outputs stay off");
#endif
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
    if (bench_core::mode_guard(stepper_axes::isRunning(a.axis)) ==
        bench_core::Guard::Running) {
        Serial.println("stop the axis before changing mode");
        return;
    }
    print_result(tmc2209::setSpreadCycle(a.axis, a.spread));
}

void command_tcool(const bench_core::TcoolArg& a) {
    print_result(tmc2209::setTcoolthrs(a.axis, a.value));
}

void command_micro(const bench_core::MicroArg& a) {
    if (bench_core::micro_guard(stepper_axes::isRunning(a.axis),
                                homing::busy(homing_ctrl), playback::active(),
                                sine::active(), span_measure::busy()) ==
        bench_core::Guard::Busy) {
        Serial.println("stop motion before changing microsteps");
        return;
    }
    const uint16_t old_micro = tmc2209::microsteps(a.axis);
    if (!tmc2209::setMicrosteps(a.axis, a.microsteps, a.intpol)) {
        print_result(false);
        return;
    }
    const uint16_t new_micro = tmc2209::microsteps(a.axis);
    if (old_micro > 0 && new_micro > 0) {
        const int32_t old_q = mc_axis_steps_per_mm_q16(a.axis);
        int32_t scaled = 0;
        if (!bench_core::micro_rescale_steps_per_mm(old_q, old_micro,
                                                    new_micro, &scaled) ||
            mc_set_axis_steps_per_mm_q16(a.axis, scaled) != 0) {
            Serial.println("ok; steps/mm model out of range");
            return;
        }
    }
    Serial.println("ok");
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

// todo/24 rich dump: per-kind phase split, outcome/armed counters, the
// inter-request spacing and the duration histogram. Means are sum/count over
// the sections of that kind; phases a kind never runs (write gap/replywait/rx)
// read 0.
static void print_wire_timing(void) {
    const tmc_wire::WireTiming t = tmc_wire::wire_timing();
    for (uint8_t k = 0; k < (uint8_t)tmc_wire::SectionKind::Count; ++k) {
        const auto& ks = t.kind[k];
        if (ks.count == 0) continue;
        Serial.print("wire: ");
        Serial.print(k == 0 ? "read " : "write");
        Serial.print(" n=");
        Serial.print(ks.count);
        Serial.print(" dur min=");
        Serial.print(ks.min_us);
        Serial.print(" max=");
        Serial.print(ks.max_us);
        Serial.print(" mean=");
        Serial.print(ks.sum_us / ks.count);
        Serial.print("us | tx ");
        Serial.print(ks.tx_sum_us / ks.count);
        Serial.print('/');
        Serial.print(ks.tx_max_us);
        Serial.print(" gap ");
        Serial.print(ks.gap_sum_us / ks.count);
        Serial.print('/');
        Serial.print(ks.gap_max_us);
        Serial.print(" rwait ");
        Serial.print(ks.replywait_sum_us / ks.count);
        Serial.print('/');
        Serial.print(ks.replywait_max_us);
        Serial.print(" rx ");
        Serial.print(ks.rx_sum_us / ks.count);
        Serial.print('/');
        Serial.print(ks.rx_max_us);
        Serial.println(" (mean/max us)");
    }
    Serial.print("wire: ok=");
    Serial.print(t.outcome_count[(uint8_t)tmc_wire::Fail::None]);
    Serial.print(" nostart=");
    Serial.print(t.outcome_count[(uint8_t)tmc_wire::Fail::NoStart]);
    Serial.print(" stoplow=");
    Serial.print(t.outcome_count[(uint8_t)tmc_wire::Fail::StopLow]);
    Serial.print(" diag=");
    Serial.print(t.outcome_count[(uint8_t)tmc_wire::Fail::Diag]);
    Serial.print(" armed=");
    Serial.println(t.armed_count);
    Serial.print("wire: spacing n=");
    Serial.print(t.spacing_count);
    Serial.print(" min=");
    Serial.print(t.spacing_min_us);
    Serial.print(" last=");
    Serial.print(t.spacing_last_us);
    Serial.print(" thr=");
    Serial.print(t.spacing_threshold_us);
    Serial.print(" under=");
    Serial.println(t.spacing_under_us);
    Serial.print("wire: hist(dur us, log2 bucket)=");
    bool any = false;
    for (uint32_t i = 0; i < 24; ++i) {
        if (t.hist[i] == 0) continue;
        Serial.print(" [2^");
        Serial.print(i);
        Serial.print(">");
        Serial.print(t.hist[i]);
        any = true;
    }
    if (!any) Serial.print(" none");
    Serial.println();
}

void command_wiretime(const bench_core::WireTimeArg& a) {
    if (a.reset) {
        tmc_wire::timing_reset();
        tmc_wire::wire_timing_reset();
        Serial.println("wire: timing cleared");
        return;
    }
    if (a.set_thr) {
        tmc_wire::wire_timing_set_spacing_threshold(a.thr_us);
        Serial.print("wire: spacing threshold=");
        Serial.print(a.thr_us);
        Serial.println("us");
        return;
    }
    if (a.set_en) {
        tmc_wire::wire_timing_enable(a.enable);
        Serial.print("wire: recorder ");
        Serial.println(a.enable ? "on" : "off");
        return;
    }
    Serial.print("wire: recorder ");
    Serial.println(tmc_wire::wire_timing_enabled() ? "on" : "off");
    // todo/24: start/finish are stamped inside the irq-masked bit-bang, so
    // these are the masked spans alone. over counts spans past the protocol
    // window — an overrun is a stretch from outside the wire engine.
    const tmc_wire::Timing t = tmc_wire::timing();
    Serial.print("wire: count=");
    Serial.print(t.count);
    Serial.print(" last=");
    Serial.print(t.last_us);
    Serial.print("us max=");
    Serial.print(t.max_us);
    Serial.print("us window=");
    Serial.print(t.window_us);
    Serial.print("us over=");
    Serial.println(t.over);
    print_wire_timing();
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
    bool any_running = false;
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        if (stepper_axes::isRunning(i)) {
            any_running = true;
            break;
        }
    }
    if (bench_core::sample_guard(any_running) == bench_core::Guard::Running) {
        Serial.println("stop all axes before changing the sample rate");
        return;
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
            Serial.println(homing::spanTurns(homing_ctrl, i));
        }
        return;
    }
    if (a.run) {
        if (bench_ops::spanRun(a.axis, a.turns)) {
            Serial.println("span: start");
        } else {
            Serial.println("span: rejected");
        }
        return;
    }
    if (!homing::setSpanTurns(homing_ctrl, a.axis, a.turns)) {
        Serial.println("bad axis");
        return;
    }
    Serial.print("span tmc");
    Serial.print(a.axis);
    Serial.print("@");
    Serial.print(a.axis);
    Serial.print(" turns=");
    Serial.println(homing::spanTurns(homing_ctrl, a.axis));
}

void command_home(const bench_core::HomeArg& a) {
    if (a.sub == bench_core::HomeArg::Sub::Stop) {
        bench_ops::homeCancel(fly_hw_bsp(), homing_ctrl);
        Serial.println("home: cancel requested");
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::Status) {
        char line[256];
        homing::format_state(homing_ctrl, line, sizeof(line));
        Serial.print(line);
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::Log) {
        if (homing::busy(homing_ctrl)) {
            Serial.println("home in progress");
        } else {
            char row[32];
            Serial.printf("home log: samples=%u kept=%u\n",
                          (unsigned)homing::logSamples(homing_ctrl),
                          (unsigned)homing::logKept(homing_ctrl));
            Serial.println("traveled,sg,thr");
            for (uint32_t i = 0; i < homing::logKept(homing_ctrl); ++i) {
                if (homing::formatLogRow(homing_ctrl, i, row, sizeof(row)) > 0) {
                    Serial.println(row);
                }
            }
            Serial.println("home log: end");
        }
        return;
    }
    if (a.sub == bench_core::HomeArg::Sub::LogClear) {
        homing::logClear(homing_ctrl);
        Serial.println("home log: cleared");
        return;
    }
    if (!bench_ops::homeStart(fly_hw_bsp(), homing_ctrl, a,
                              tmc2209::microsteps(a.axis))) {
        switch (homing::startReject(homing_ctrl)) {
            case homing::StartReject::Busy:
                Serial.println("home: rejected (busy)");
                break;
            case homing::StartReject::NotReady:
                Serial.printf("home: rejected (axis %u not ready)\n",
                              homing::startRejectAxis(homing_ctrl));
                break;
            case homing::StartReject::Running:
                Serial.printf("home: rejected (axis %u running)\n",
                              homing::startRejectAxis(homing_ctrl));
                break;
            default:
                Serial.println("home: rejected (invalid axis mask)");
        }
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
    if (!sine::start(a.axis, a.amp_mm, a.period_ms, a.circ_mm, a.cycles)) {
        Serial.println("cosine: rejected");
    }
}

void command_move(const bench_core::MoveArg& a) {
    switch (bench_core::move_guard(tmc2209::ready(a.axis),
                                   stepper_axes::isAxisEnabled(a.axis))) {
        case bench_core::Guard::NotReady:
            Serial.println("driver not ready");
            return;
        case bench_core::Guard::Disabled:
            Serial.print("axis ");
            Serial.print(a.axis);
            Serial.print(" disabled; use enable ");
            Serial.print(a.axis);
            Serial.println(" 1");
            return;
        case bench_core::Guard::Ok:
            break;
        default:
            return;
    }
    // playback::stop() decelerates every axis. Do that only while a show
    // is running, so a manual move on one axis does not abort the others.
    if (playback::active()) playback::stop();
    sine::stop();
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
    switch (bench_core::move_guard(tmc2209::ready(a.axis),
                                   stepper_axes::isAxisEnabled(a.axis))) {
        case bench_core::Guard::NotReady:
            Serial.println("driver not ready");
            return;
        case bench_core::Guard::Disabled:
            Serial.print("axis ");
            Serial.print(a.axis);
            Serial.print(" disabled; use enable ");
            Serial.print(a.axis);
            Serial.println(" 1");
            return;
        case bench_core::Guard::Ok:
            break;
        default:
            return;
    }
    stepper_axes::setSpeed(a.axis, a.hz);
    stepper_axes::setAcceleration(a.axis, s_move_accel[a.axis]);
    if (playback::active()) playback::stop();
    sine::stop();
    print_result(stepper_axes::run(a.axis, a.forward));
}

void command_stop(const bench_core::StopArg& a) {
    if (a.all) {
        bench_ops::stopAll(fly_hw_bsp(), homing_ctrl);
        Serial.println("stopped all");
        return;
    }
    if (homing::busy(homing_ctrl)) {
        bench_ops::homeCancel(fly_hw_bsp(), homing_ctrl);
    }
    span_measure::cancel();
    playback::stop();
    sine::stop();
    bench_ops::stopAxis(fly_hw_bsp(), a.axis);
    Serial.println("stopped");
}

void command_enable(const bench_core::EnableArg& a) {
#ifdef SS_BENCH_OUTPUTS_OFF
    if (a.enable) {
        Serial.println("outputs held off");
        return;
    }
#endif
    if (a.enable &&
        bench_core::enable_guard(tmc2209::ready(a.axis)) ==
            bench_core::Guard::NotReady) {
        Serial.println("driver not ready");
        return;
    }
    stepper_axes::setAxisEnabled(a.axis, a.enable);
    print_result(true);
}

void command_diag(bool clear, bool path) {
    if (path) {
        // Descriptive per-axis snapshot (IOIN, live level, sticky). Read-only:
        // it no longer rewrites SGTHRS, but homing owns the SG/DIAG UART
        // sampling, so a concurrent read would only add traffic and risk a
        // false comm fault. Refuse it while a home is running.
        if (homing::busy(homing_ctrl)) {
            Serial.println("diag path: rejected (homing busy)");
            return;
        }
        uint8_t mask = 0;
        for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
            if (!tmc2209::diagPathReport(i)) mask |= (uint8_t)(1u << i);
        }
        Serial.print("diag path report, IOIN comm-fault mask=0x");
        Serial.println(mask, HEX);
        return;
    }
    if (clear) {
        tmc2209::clearDiagEvents();
        Serial.println("diag events cleared");
        return;
    }
    // sticky = software latch set by takeDiag; lvl = live pin level now;
    // irq = IO_BANK0 edge bits still latched (read-only, not acked). Reading
    // all three without taking the latch keeps a running home's edge intact.
    const bsp::Ops& o = bsp::ops();
    Serial.print("diag=");
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        Serial.print(tmc2209::diagSticky(i) ? 1 : 0);
    }
    Serial.print(" lvl=");
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        const uint8_t pin = o.diag_pin(o.ctx, i);
        Serial.print(o.gpio_read(o.ctx, pin) ? 1 : 0);
    }
    Serial.print(" irq=");
    for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
        const uint8_t pin = o.diag_pin(o.ctx, i);
        Serial.print(o.gpio_irq_events(o.ctx, pin) != 0 ? 1 : 0);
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

static bool sweep_set_sd(void* ctx, uint8_t sd) {
    return tmc2209::setSendDelay((uint8_t)(uintptr_t)ctx, sd);
}

static void sweep_report(void*, uint8_t sd, int takeover_x10, int start_q) {
    if (takeover_x10 == -2) {
        Serial.print("sweep sd=");
        Serial.print(sd);
        Serial.println(" SLAVECONF write failed");
    } else if (takeover_x10 < 0) {
        Serial.print("sweep sd=");
        Serial.print(sd);
        Serial.println(" no takeover");
    } else {
        Serial.print("sweep sd=");
        Serial.print(sd);
        Serial.print(" takeover_x10=");
        Serial.print(takeover_x10);
        Serial.print(" start_q=");
        Serial.println(start_q);
    }
}

void command_sweep(const char* args) {
    while (*args == ' ') ++args;
    uint8_t axis = 0;
    if (*args >= '0' && *args <= '3') axis = (uint8_t)(*args - '0');
    switch (bench_core::sweep_guard(tmc2209::uartBaud() != 0,
                                    homing::busy(homing_ctrl))) {
        case bench_core::Guard::NoBaud:
            Serial.println("sweep: begin first");
            return;
        case bench_core::Guard::Busy:
            Serial.println("sweep: homing busy");
            return;
        case bench_core::Guard::Ok:
            break;
        default:
            return;
    }
    const bsp::Ops& o = bsp::ops();
    bus_sweep::Io io;
    io.ops = &o;
    io.ctx = (void*)(uintptr_t)axis;
    io.pin = o.tmc_uart_pin;
    io.bit_cycles = (uint16_t)(o.clock_hz(o.ctx) / tmc2209::uartBaud());
    io.address = o.uart_address(o.ctx, axis);
    io.set_send_delay = sweep_set_sd;
    bus_sweep::run(io, sweep_report);
    Serial.println("sweep done");
}

#ifdef SS_GAP_RECORDER
// todo/24 gap recorder: one production read, recorded by the PIO sampler on
// GPIO9. The capture covers the whole transaction (pre-idle, request, the
// reply gap, reply) plus the ~15 ms of idle before it: when gap_ms is given,
// the recorder re-arms after the delay, because the buffer (16 KiB, ~15.8 ms)
// would otherwise fill up during the delay and miss the read. The delay
// length itself is known from the command; what the capture shows is the line
// state when the read starts and everything the read does.
bool gaplog_u32(const char*& p, uint32_t& out) {
    while (*p == ' ') ++p;
    if (*p == 0) return false;
    char* end = nullptr;
    const unsigned long v = strtoul(p, &end, 0);  // base 0: 0x.. or decimal
    if (end == p) return false;
    out = (uint32_t)v;
    p = end;
    return true;
}

void print_hex8(uint32_t v) {
    static const char digits[] = "0123456789ABCDEF";
    for (int shift = 28; shift >= 0; shift -= 4) {
        Serial.print(digits[(v >> shift) & 0xFu]);
    }
}

// Compact 2-digit byte for the req= field: the decoder reads it as a list of
// two-digit hex bytes.
void print_hex2(uint32_t v) {
    static const char digits[] = "0123456789ABCDEF";
    Serial.print(digits[(v >> 4) & 0xFu]);
    Serial.print(digits[v & 0xFu]);
}

void command_gaplog(const char* args) {
    uint8_t axis = 0;
    uint32_t gap_ms = 0;
    uint32_t reg = 0x00;  // GCONF: the readable register bbprobe uses
    const char* p = args;
    uint32_t tok = 0;
    if (gaplog_u32(p, tok)) {
        if (tok > 3) {
            Serial.println("gaplog: axis 0..3");
            return;
        }
        axis = (uint8_t)tok;
    }
    if (gaplog_u32(p, tok)) gap_ms = tok;
    if (gaplog_u32(p, tok)) reg = tok;
    while (*p == ' ') ++p;
    if (*p != 0) {
        Serial.println("gaplog: usage: gaplog [axis 0..3] [gap_ms] [reg hex/dec]");
        return;
    }
    if (gap_ms > 60000) {
        Serial.println("gaplog: gap_ms > 60000 refused");
        return;
    }
    if (tmc2209::uartBaud() == 0) {
        Serial.println("gaplog: begin first (no baud)");
        return;
    }

    const bsp::Ops& o = bsp::ops();
    const uint8_t addr = o.uart_address(o.ctx, axis);
    uint8_t request[tmc_uart_bits::kReplyBytes];
    const uint32_t len = tmc_uart_bits::encode(addr, reg, 0, false, request);
    const tmc2209::UartStats before = tmc2209::uartStats(axis);

    if (!gap_recorder::arm()) return;
    if (gap_ms > 0) {
        delay(gap_ms);
        // Re-arm so the capture holds the idle tail plus the transaction
        // instead of 15.8 ms of idle from the start of the delay.
        if (!gap_recorder::arm()) return;
    }
    uint32_t value = 0;
    const bool ok = tmc2209::readRaw(axis, (uint8_t)reg, &value);
    const uint32_t words = gap_recorder::stop();
    const tmc2209::UartStats after = tmc2209::uartStats(axis);

    Serial.print("gaplog: hz=");
    Serial.print((unsigned)gap_recorder::sample_hz());
    Serial.print(" pio=");
    Serial.print((unsigned)gap_recorder::pio_index());
    Serial.print(" sm=");
    Serial.print((unsigned)gap_recorder::sm_offset());
    Serial.print(" idle=");
    Serial.print((unsigned)tmc2209::idleBits());
    Serial.print(" sd=");
    Serial.print((unsigned)tmc2209::sendDelay());
    Serial.print(" axis=");
    Serial.print((unsigned)axis);
    Serial.print(" addr=");
    Serial.print((unsigned)addr);
    Serial.print(" reg=");
    print_hex8(reg);
    Serial.print(" gap_ms=");
    Serial.print((unsigned)gap_ms);
    Serial.print(" req=");
    for (uint32_t i = 0; i < len; ++i) {
        if (i > 0) Serial.print(' ');
        print_hex2(request[i]);
    }
    Serial.print(" ok=");
    Serial.print(ok ? 1 : 0);
    Serial.print(" val=");
    print_hex8(value);
    Serial.print(" rf=");
    Serial.print((unsigned)(after.read_failures - before.read_failures));
    Serial.print(" dn=");
    Serial.print((unsigned)(after.read_nostart - before.read_nostart));
    Serial.print(" dl=");
    Serial.print((unsigned)(after.read_stoplow - before.read_stoplow));
    Serial.print(" db=");
    Serial.print((unsigned)(after.read_badframe - before.read_badframe));
    Serial.print(" words=");
    Serial.println((unsigned)words);

    const uint32_t* buf = gap_recorder::buffer();
    for (uint32_t i = 0; i < words; i += 8) {
        for (uint32_t j = 0; j < 8 && i + j < words; ++j) {
            if (j > 0) Serial.print(' ');
            print_hex8(buf[i + j]);
        }
        Serial.println();
    }
    Serial.println("gaplog end");
}
#endif  // SS_GAP_RECORDER

void execute(char* line) {
#ifdef SS_BENCH_OUTPUTS_OFF
    if (strcmp(line, "openrange") == 0) {
        // Bench gate key only, not a measured stroke. One round-trip turn
        // opens the node show gate when the panel has not pushed a range.
        // A range the panel pushes still wins. Lost on reboot.
        homing_ctrl.homed_mask = 0x0F;
        for (uint8_t i = 0; i < tmc2209::kDriverCount; ++i) {
            homing::setSpanTurns(homing_ctrl, i, 1);
        }
        Serial.println("openrange: homed=0x0F span_turns=1 outputs held off");
        return;
    }
#endif
    if (strcmp(line, "temp") == 0) {
        // Same sensor and rounding as the health frame's mcu_temp_c.
        Serial.print("mcu_temp_c=");
        Serial.println((int)fly_node::round_temp_c(analogReadTemp()));
        return;
    }
    if (strcmp(line, "version") == 0) {
        Serial.print("version ");
        Serial.print(SS_FW_VERSION);
        Serial.print(" build ");
        Serial.print((uint32_t)SS_BUILD_ID);
        Serial.print(" dirty ");
#ifdef SS_FW_DIRTY
        Serial.println((int)SS_FW_DIRTY);
#else
        Serial.println(0);
#endif
        return;
    }
    if (strncmp(line, "sweep", 5) == 0 && (line[5] == 0 || line[5] == ' ')) {
        command_sweep(line + 5);
        return;
    }
#ifdef SS_GAP_RECORDER
    if (strncmp(line, "gaplog", 6) == 0 && (line[6] == 0 || line[6] == ' ')) {
        command_gaplog(line + 6);
        return;
    }
#endif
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
    if (s_motion_locked && bench_core::blocked_by_thermal_latch(cmd)) {
        Serial.println("thermal latch: power cycle required");
        return;
    }
    if (homing::busy(homing_ctrl) && bench_core::blocked_by_homing(cmd)) {
        Serial.println("home in progress; use stop");
        return;
    }
    if (sine::active()) {
        if (!bench_core::allowed_during_sine(cmd)) {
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
        case bench_core::Cmd::WireTime:
            command_wiretime(parsed.command.body.wiretime);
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
            command_diag(parsed.command.body.diag.clear,
                         parsed.command.body.diag.path);
            break;
    }
}

}  // namespace

void begin() {
    s_reader.reset();
    s_armer.reset();
    s_quiet = false;
    s_reinit_requested = false;
    s_motion_locked = false;
}

bool take_reinit_request() {
    const bool requested = s_reinit_requested;
    s_reinit_requested = false;
    return requested;
}

void set_motion_locked(bool locked) { s_motion_locked = locked; }

bool motion_locked() { return s_motion_locked; }

bool logs_enabled() {
    return bench_core::console_log_visible(s_armer.armed(), s_quiet);
}

bool quiet() { return s_quiet; }

void poll() {
    // Bound the drain: an unbounded while could starve homing::poll() for as
    // long as the host streams. Whatever is left is read on the next pass.
    constexpr uint32_t kMaxBytesPerPoll = 64;
    for (uint32_t i = 0; i < kMaxBytesPerPoll && Serial.available() > 0; ++i) {
        const int c = Serial.read();
        if (c < 0) {
            break;
        }
        if (s_reader.feed(c) && s_armer.feed(s_line)) {
            execute(s_line);
        }
    }
}

}  // namespace bench_console

