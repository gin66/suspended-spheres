#include "sine.h"

#include <math.h>

#include "sine_bsp.h"

namespace sine {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr uint32_t kMaxStepHz = 200000;
constexpr int32_t kMaxChunkSteps = 128;
constexpr uint32_t kMinChunkUs = 200;
constexpr uint32_t kMaxChunkUs = 2000;
constexpr uint8_t kDriverCount = 4;

bool s_active = false;
bool s_faulted = false;
bool s_done = false;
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

void log_line(const char* text) {
    sine_bsp::ops().log(text);
}

void fail(const char* text) {
    sine_bsp::ops().abort_all();
    s_faulted = true;
    s_active = false;
    s_fault = 1;
    log_line(text);
}

int queue_next() {
    const uint32_t t0 = s_chunk_index * s_chunk_us;
    uint32_t t1 = t0 + s_chunk_us;
    if (t1 > s_total_us) t1 = s_total_us;
    const float angle = 2.0f * kPi * (float)t1 / (float)s_period_us;
    const int32_t target =
        s_start_steps + s_down_sign *
                            (int32_t)lroundf((float)s_amp_steps *
                                             (1.0f - cosf(angle)));
    const int32_t delta = target - s_last_steps;
    // chunk_us is sized for 128 peak steps and clamped to <= 2000 us, so the
    // int16 step delta and uint16 tick count cannot overflow here.
    const uint32_t ticks = (t1 - t0) * 16u;
    const int rc =
        sine_bsp::ops().timed_chunk(s_axis, (int16_t)delta, (uint16_t)ticks);
    if (rc < 0) {
        fail("sine: fault timed chunk");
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
    s_done = false;
    s_fault = 0;
    s_axis = 0xFF;
    s_chunk_index = 0;
    s_chunk_total = 0;
    /* Power-on snapshot: a later begin must not report the previous run's
     * peak or amplitude (test isolation, and a bench restart). */
    s_v_peak = 0.0f;
    s_a_peak = 0.0f;
    s_amp_mm = 0;
    s_period_ms = 0;
}

bool start(uint8_t axis, uint32_t amp_mm, uint32_t period_ms, uint32_t circ_mm,
           int8_t up_sign, uint32_t cycles) {
    if (s_active) {
        log_line("sine: busy; use sine stop");
        return false;
    }
    if (axis >= kDriverCount || amp_mm == 0 || period_ms == 0 || circ_mm == 0 ||
        cycles == 0 || cycles > 100 ||
        (up_sign != 1 && up_sign != -1)) {
        log_line("sine: bad argument");
        return false;
    }
    if (period_ms < 100 || period_ms > 60000) {
        log_line("sine: period 100..60000 ms");
        return false;
    }
    if (sine_bsp::ops().homing_busy()) {
        log_line("sine: homing active");
        return false;
    }
    if (sine_bsp::ops().playback_active()) {
        log_line("sine: show playback active");
        return false;
    }
    if (!sine_bsp::ops().driver_ready(axis)) {
        log_line("sine: driver not ready");
        return false;
    }
    if (sine_bsp::ops().axis_running(axis)) {
        log_line("sine: axis running");
        return false;
    }

    const float spm = 200.0f * (float)sine_bsp::ops().microsteps(axis) /
                      (float)circ_mm;
    const int32_t amp_steps = (int32_t)lroundf((float)amp_mm * spm);
    if (amp_steps < 1) {
        log_line("sine: amplitude too small");
        return false;
    }
    const float v_peak =
        2.0f * kPi * (float)amp_steps * 1000.0f / (float)period_ms;
    if (v_peak > (float)kMaxStepHz) {
        log_line("sine: peak exceeds the Pico ceiling");
        return false;
    }

    const uint64_t total64 = (uint64_t)cycles * (uint64_t)period_ms * 1000u;
    if (total64 > 0xFFFFFFFFull) {
        log_line("sine: total time overflow");
        return false;
    }
    const uint32_t total_us = (uint32_t)total64;
    uint32_t chunk_us = (uint32_t)(1000000.0f * (float)kMaxChunkSteps / v_peak);
    if (chunk_us > kMaxChunkUs) chunk_us = kMaxChunkUs;

    const int32_t start_steps = sine_bsp::ops().axis_position(axis);
    const int8_t down_sign = (int8_t)-up_sign;
    /* FR-MOT-017: sine is not the manual exception.  With no stored range
     * the travel cannot be kept inside a stroke, so the run is refused;
     * homing (single or double) or the panel's persisted range must exist
     * first. */
    const uint16_t span = sine_bsp::ops().span_turns(axis);
    if (span == 0) {
        log_line("sine: no stored range; run HOME x2 first");
        return false;
    }
    {
        const int64_t stroke = (int64_t)span * 100 *
                               (int64_t)sine_bsp::ops().microsteps(axis);
        const int64_t start_down = (int64_t)down_sign * start_steps;
        if (start_down < 0 || start_down >= stroke) {
            log_line("sine: start is not below the top stop");
            return false;
        }
        const int64_t available = stroke - start_down;
        if ((int64_t)amp_steps * 2 > available) {
            log_line("sine: amplitude too large at this position");
            return false;
        }
    }

    sine_bsp::ops().set_axis_enabled(axis, true);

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
    const uint32_t last_us = total_us - (s_chunk_total - 1u) * chunk_us;
    if (last_us < kMinChunkUs) {
        --s_chunk_total;
    }
    s_amp_mm = amp_mm;
    s_period_ms = period_ms;
    s_v_peak = v_peak;
    s_a_peak = (2.0f * kPi * 1000.0f / (float)period_ms) *
               (2.0f * kPi * 1000.0f / (float)period_ms) * (float)amp_steps;
    s_faulted = false;
    s_fault = 0;
    s_done = false;
    s_active = true;
    log_line("sine: started");
    return true;
}

void stop() {
    if (s_active) {
        sine_bsp::ops().abort_all();
    }
    cancel();
}

void cancel() {
    s_active = false;
    s_faulted = false;
    s_fault = 0;
    s_done = false;
    s_chunk_index = 0;
    s_chunk_total = 0;
    s_axis = 0xFF;
}

void poll() {
    if (!s_active) return;
    if (s_chunk_index >= s_chunk_total) {
        if (!sine_bsp::ops().axis_running(s_axis)) {
            s_active = false;
            s_done = true;
            log_line("sine: done");
        }
        return;
    }
    for (;;) {
        const int rc = queue_next();
        if (rc < 0) return;
        if (rc > 0) return;
        if (s_chunk_index >= s_chunk_total) return;
    }
}

bool active() {
    return s_active;
}

uint8_t faultFlags() {
    return s_faulted ? s_fault : 0;
}

void snapshot(Snapshot* out) {
    out->active = s_active;
    out->faulted = s_faulted;
    out->axis = s_axis;
    out->amp_mm = s_amp_mm;
    out->period_ms = s_period_ms;
    out->chunk_us = s_chunk_us;
    out->chunk_index = s_chunk_index;
    out->chunk_total = s_chunk_total;
    out->v_peak_mm_s = s_v_peak / s_steps_per_mm;
    out->a_peak_mm_s2 = s_a_peak / s_steps_per_mm;
}

}  // namespace sine
