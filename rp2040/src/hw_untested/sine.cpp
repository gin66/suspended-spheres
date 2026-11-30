#include "sine.h"

#include <Arduino.h>
#include <math.h>

#include "homing.h"
#include "playback.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace sine {
namespace {

constexpr float kPi = 3.14159265358979323846f;
// Practical Pico/PIO ceiling; the motor may be the real limit.
constexpr uint32_t kMaxStepHz = 200000;
// Keep a chunk inside the FasTimed step budget.
constexpr int32_t kMaxChunkSteps = 128;
constexpr uint32_t kMinChunkUs = 200;
constexpr uint32_t kMaxChunkUs = 2000;

bool s_active = false;
bool s_faulted = false;
uint8_t s_fault = 0;
uint8_t s_axis = 0xFF;
int8_t s_down_sign = 1;
int32_t s_start_steps = 0;
int32_t s_amp_steps = 0;
int32_t s_last_steps = 0;
uint32_t s_period_us = 0;
uint32_t s_chunk_us = 1000;
uint32_t s_total_us = 0;
uint32_t s_chunk_index = 0;
uint32_t s_chunk_total = 0;
float s_steps_per_mm = 64.0f;
float s_v_peak = 0.0f;
float s_a_peak = 0.0f;
uint32_t s_amp_mm = 0;
uint32_t s_period_ms = 0;

void fail(const char* reason) {
    stepper_axes::abortAll();
    s_faulted = true;
    s_active = false;
    s_fault = 1;
    Serial.print("sine: fault ");
    Serial.println(reason);
}

int32_t abs32(int32_t v) {
    return v < 0 ? -v : v;
}

int queueNext() {
    const uint32_t t0 = s_chunk_index * s_chunk_us;
    uint32_t t1 = t0 + s_chunk_us;
    if (t1 > s_total_us) t1 = s_total_us;
    const float angle = 2.0f * kPi * (float)t1 / (float)s_period_us;
    const int32_t target =
        s_start_steps + s_down_sign *
                            (int32_t)lroundf((float)s_amp_steps *
                                             (1.0f - cosf(angle)));
    const int32_t delta = target - s_last_steps;
    if (abs32(delta) > kMaxChunkSteps) {
        fail("chunk steps");
        return -1;
    }
    const uint32_t ticks = (t1 - t0) * 16u;
    if (ticks < 3200u || ticks > 65535u) {
        fail("chunk ticks");
        return -1;
    }
    const int rc = stepper_axes::timedChunk(
        s_axis, (int16_t)delta, (uint16_t)ticks);
    if (rc < 0) {
        fail("timed chunk");
        return -1;
    }
    if (rc == 0) {
        s_last_steps = target;
        ++s_chunk_index;
    }
    return rc;
}

}  // namespace

void begin() {
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_axis = 0xFF;
    s_chunk_index = 0;
    s_chunk_total = 0;
}

bool start(uint8_t axis, uint32_t amp_mm, uint32_t period_ms,
           uint32_t circ_mm, int8_t up_sign, uint32_t cycles) {
    if (s_active) {
        Serial.println("sine: busy; use sine stop");
        return false;
    }
    if (axis >= tmc2209::kDriverCount || amp_mm == 0 || period_ms == 0 ||
        circ_mm == 0 || cycles == 0 || cycles > 100 ||
        (up_sign != 1 && up_sign != -1)) {
        Serial.println("sine: bad argument");
        return false;
    }
    if (period_ms < 100 || period_ms > 60000) {
        Serial.println("sine: period 100..60000 ms");
        return false;
    }
    if (homing::busy()) {
        Serial.println("sine: homing active");
        return false;
    }
    if (playback::active()) {
        Serial.println("sine: show playback active");
        return false;
    }
    if (!tmc2209::ready(axis)) {
        Serial.println("sine: driver not ready");
        return false;
    }
    if (stepper_axes::isRunning(axis)) {
        Serial.println("sine: axis running");
        return false;
    }

    const float spm =
        200.0f * (float)tmc2209::microsteps(axis) / (float)circ_mm;
    const int32_t amp_steps = (int32_t)lroundf((float)amp_mm * spm);
    if (amp_steps < 1) {
        Serial.println("sine: amplitude too small");
        return false;
    }
    const float v_peak =
        2.0f * kPi * (float)amp_steps * 1000.0f / (float)period_ms;
    if (v_peak > (float)kMaxStepHz) {
        Serial.print("sine: peak ");
        Serial.print((uint32_t)v_peak);
        Serial.println(" step/s exceeds the Pico ceiling");
        return false;
    }

    const uint64_t total64 = (uint64_t)cycles * (uint64_t)period_ms * 1000u;
    if (total64 > 0xFFFFFFFFull) {
        Serial.println("sine: total time overflow");
        return false;
    }
    const uint32_t total_us = (uint32_t)total64;
    uint32_t chunk_us = (uint32_t)(1000000.0f * (float)kMaxChunkSteps / v_peak);
    if (chunk_us < kMinChunkUs) chunk_us = kMinChunkUs;
    if (chunk_us > kMaxChunkUs) chunk_us = kMaxChunkUs;
    if (chunk_us < 1) chunk_us = kMinChunkUs;

    const int32_t start_steps = stepper_axes::currentPosition(axis);
    const int8_t down_sign = (int8_t)-up_sign;
    const uint16_t span = homing::spanTurns(axis);
    if (span > 0) {
        // span is the full down-and-up excursion in turns; the one-way
        // stroke the cosine may use is half of it, in current-ustep steps.
        const int64_t stroke = (int64_t)span * 100 *
                               (int64_t)tmc2209::microsteps(axis);
        const int64_t start_down = (int64_t)down_sign * start_steps;
        if (start_down < 0 || start_down >= stroke) {
            Serial.println("sine: start is not below the top stop");
            return false;
        }
        const int64_t available = stroke - start_down;
        if ((int64_t)amp_steps * 2 > available) {
            Serial.print("sine: amplitude ");
            Serial.print(amp_mm);
            Serial.print(" mm; max ");
            Serial.print((uint32_t)(available / 2 / (int64_t)spm));
            Serial.println(" mm at this position");
            return false;
        }
    } else {
        Serial.println("sine: span unset; no travel check");
    }

    stepper_axes::setAxisEnabled(axis, true);

    s_axis = axis;
    s_down_sign = down_sign;
    s_start_steps = start_steps;
    s_last_steps = start_steps;
    s_amp_steps = amp_steps;
    s_steps_per_mm = spm;
    s_period_us = period_ms * 1000u;
    s_total_us = total_us;
    s_chunk_us = chunk_us;
    s_chunk_index = 0;
    s_chunk_total = (total_us + chunk_us - 1u) / chunk_us;
    const uint32_t last_us =
        total_us - (s_chunk_total - 1u) * chunk_us;
    if (last_us < kMinChunkUs && s_chunk_total > 1u) {
        --s_chunk_total;
    }
    s_amp_mm = amp_mm;
    s_period_ms = period_ms;
    s_v_peak = v_peak;
    s_a_peak = (2.0f * kPi * 1000.0f / (float)period_ms) *
               (2.0f * kPi * 1000.0f / (float)period_ms) * (float)amp_steps;
    s_faulted = false;
    s_fault = 0;
    s_active = true;

    Serial.print("sine: ax=");
    Serial.print(axis);
    Serial.print(" amp=");
    Serial.print(amp_mm);
    Serial.print(" mm period=");
    Serial.print(period_ms);
    Serial.print(" ms chunk=");
    Serial.print(chunk_us);
    Serial.print(" us v_peak=");
    Serial.print(v_peak / spm);
    Serial.print(" mm/s a_peak=");
    Serial.print(s_a_peak / spm);
    Serial.print(" mm/s2 steps=");
    Serial.print(s_chunk_total);
    Serial.println(" chunks");
    return true;
}

void stop() {
    if (s_active) {
        stepper_axes::abortAll();
    }
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_chunk_index = 0;
    s_chunk_total = 0;
    s_axis = 0xFF;
}

void poll() {
    if (!s_active) return;
    if (s_chunk_index >= s_chunk_total) {
        if (!stepper_axes::isRunning(s_axis)) {
            s_active = false;
            Serial.println("sine: done");
        }
        return;
    }
    for (;;) {
        const int rc = queueNext();
        if (rc < 0) return;
        if (rc > 0) return;  /* queue full; retry next loop */
        if (s_chunk_index >= s_chunk_total) return;
    }
}

bool active() { return s_active; }
uint8_t faultFlags() { return s_faulted ? s_fault : 0; }

void printState() {
    Serial.print("sine: state=");
    Serial.print(s_faulted ? "fault" : (s_active ? "running" : "idle"));
    if (s_axis < tmc2209::kDriverCount) {
        Serial.print(" ax=");
        Serial.print(s_axis);
        Serial.print(" amp=");
        Serial.print(s_amp_mm);
        Serial.print(" mm period=");
        Serial.print(s_period_ms);
        Serial.print(" ms chunk=");
        Serial.print(s_chunk_us);
        Serial.print(" us v_peak=");
        Serial.print(s_v_peak / s_steps_per_mm);
        Serial.print(" mm/s a_peak=");
        Serial.print(s_a_peak / s_steps_per_mm);
        Serial.print(" mm/s2 chunk=");
        Serial.print(s_chunk_index);
        Serial.print("/");
        Serial.print(s_chunk_total);
    }
    Serial.println();
}

}  // namespace sine
