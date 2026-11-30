#include "sine.h"

#include <Arduino.h>

#include "homing.h"
#include "playback.h"
#include "sine_core.h"
#include "stepper_axes.h"
#include "tmc2209.h"

// Hardware binding for the bench cosine. The waveform, validation and chunk
// timing live in lib/sine_core; this file supplies the stepper and the logs.

namespace sine {
namespace {

sine_core::Machine s_machine;

uint16_t op_microsteps(void*, uint8_t axis) { return tmc2209::microsteps(axis); }
bool op_ready(void*, uint8_t axis) { return tmc2209::ready(axis); }
bool op_running(void*, uint8_t axis) { return stepper_axes::isRunning(axis); }
int32_t op_position(void*, uint8_t axis) {
    return stepper_axes::currentPosition(axis);
}
void op_set_enabled(void*, uint8_t axis, bool enable) {
    stepper_axes::setAxisEnabled(axis, enable);
}
void op_abort_all(void*) { stepper_axes::abortAll(); }
int op_timed_chunk(void*, uint8_t axis, int16_t steps, uint16_t ticks) {
    return stepper_axes::timedChunk(axis, steps, ticks);
}
bool op_homing_busy(void*) { return homing::busy(); }
uint16_t op_span_turns(void*, uint8_t axis) { return homing::spanTurns(axis); }
bool op_playback_active(void*) { return playback::active(); }

const sine_core::Ops& ops() {
    static const sine_core::Ops s_ops = [] {
        sine_core::Ops o = {};
        o.ctx = nullptr;
        o.microsteps = op_microsteps;
        o.driver_ready = op_ready;
        o.axis_running = op_running;
        o.axis_position = op_position;
        o.set_axis_enabled = op_set_enabled;
        o.abort_all = op_abort_all;
        o.timed_chunk = op_timed_chunk;
        o.homing_busy = op_homing_busy;
        o.span_turns = op_span_turns;
        o.playback_active = op_playback_active;
        return o;
    }();
    return s_ops;
}

void print_rejection(sine_core::StartResult r, const sine_core::Machine& m) {
    switch (r) {
        case sine_core::StartResult::Busy:
            Serial.println("sine: busy; use sine stop");
            break;
        case sine_core::StartResult::BadArgument:
            Serial.println("sine: bad argument");
            break;
        case sine_core::StartResult::BadPeriod:
            Serial.println("sine: period 100..60000 ms");
            break;
        case sine_core::StartResult::HomingActive:
            Serial.println("sine: homing active");
            break;
        case sine_core::StartResult::PlaybackActive:
            Serial.println("sine: show playback active");
            break;
        case sine_core::StartResult::DriverNotReady:
            Serial.println("sine: driver not ready");
            break;
        case sine_core::StartResult::AxisRunning:
            Serial.println("sine: axis running");
            break;
        case sine_core::StartResult::AmplitudeTooSmall:
            Serial.println("sine: amplitude too small");
            break;
        case sine_core::StartResult::PeakTooHigh:
            Serial.print("sine: peak ");
            Serial.print((uint32_t)m.v_peak);
            Serial.println(" step/s exceeds the Pico ceiling");
            break;
        case sine_core::StartResult::TotalOverflow:
            Serial.println("sine: total time overflow");
            break;
        case sine_core::StartResult::StartNotBelowStop:
            Serial.println("sine: start is not below the top stop");
            break;
        case sine_core::StartResult::AmplitudeTooLarge:
            Serial.println("sine: amplitude too large at this position");
            break;
        case sine_core::StartResult::Ok:
            break;
    }
}

void print_fault(sine_core::FaultReason r) {
    Serial.print("sine: fault ");
    switch (r) {
        case sine_core::FaultReason::ChunkSteps:
            Serial.println("chunk steps");
            break;
        case sine_core::FaultReason::ChunkTicks:
            Serial.println("chunk ticks");
            break;
        case sine_core::FaultReason::TimedChunk:
            Serial.println("timed chunk");
            break;
        case sine_core::FaultReason::None:
            Serial.println("none");
            break;
    }
}

}  // namespace

void begin() {
    sine_core::init(&s_machine);
}

bool start(uint8_t axis, uint32_t amp_mm, uint32_t period_ms, uint32_t circ_mm,
           int8_t up_sign, uint32_t cycles) {
    const sine_core::StartResult r =
        sine_core::start(&s_machine, ops(), axis, amp_mm, period_ms, circ_mm,
                         up_sign, cycles);
    if (r != sine_core::StartResult::Ok) {
        print_rejection(r, s_machine);
        return false;
    }
    if (s_machine.span_unset) {
        Serial.println("sine: span unset; no travel check");
    }
    Serial.print("sine: ax=");
    Serial.print(axis);
    Serial.print(" amp=");
    Serial.print(amp_mm);
    Serial.print(" mm period=");
    Serial.print(period_ms);
    Serial.print(" ms chunk=");
    Serial.print(s_machine.chunk_us);
    Serial.print(" us v_peak=");
    Serial.print(s_machine.v_peak / s_machine.steps_per_mm);
    Serial.print(" mm/s a_peak=");
    Serial.print(s_machine.a_peak / s_machine.steps_per_mm);
    Serial.print(" mm/s2 steps=");
    Serial.print(s_machine.chunk_total);
    Serial.println(" chunks");
    return true;
}

void stop() {
    sine_core::stop(&s_machine, ops());
}

void poll() {
    sine_core::poll(&s_machine, ops());
    if (s_machine.fault_reason != sine_core::FaultReason::None) {
        print_fault(s_machine.fault_reason);
        s_machine.fault_reason = sine_core::FaultReason::None;
    }
    if (s_machine.done) {
        s_machine.done = false;
        Serial.println("sine: done");
    }
}

bool active() {
    return sine_core::active(s_machine);
}

uint8_t faultFlags() {
    return sine_core::fault_flags(s_machine);
}

void printState() {
    Serial.print("sine: state=");
    Serial.print(s_machine.faulted ? "fault"
                                   : (s_machine.active ? "running" : "idle"));
    if (s_machine.axis < sine_core::kDriverCount) {
        Serial.print(" ax=");
        Serial.print(s_machine.axis);
        Serial.print(" amp=");
        Serial.print(s_machine.amp_mm);
        Serial.print(" mm period=");
        Serial.print(s_machine.period_ms);
        Serial.print(" ms chunk=");
        Serial.print(s_machine.chunk_us);
        Serial.print(" us v_peak=");
        Serial.print(s_machine.v_peak / s_machine.steps_per_mm);
        Serial.print(" mm/s a_peak=");
        Serial.print(s_machine.a_peak / s_machine.steps_per_mm);
        Serial.print(" mm/s2 chunk=");
        Serial.print(s_machine.chunk_index);
        Serial.print("/");
        Serial.print(s_machine.chunk_total);
    }
    Serial.println();
}

}  // namespace sine
