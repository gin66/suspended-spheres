#include "sine_core.h"

#include <math.h>

namespace sine_core {

namespace {

constexpr float kPi = 3.14159265358979323846f;
// Practical Pico/PIO ceiling; the motor may be the real limit.
constexpr uint32_t kMaxStepHz = 200000;
// Keep a chunk inside the FastAccelStepper step budget.
constexpr int32_t kMaxChunkSteps = 128;
constexpr uint32_t kMinChunkUs = 200;
constexpr uint32_t kMaxChunkUs = 2000;

int32_t abs32(int32_t v) {
    return v < 0 ? -v : v;
}

void fail(Machine* m, const Ops& ops, FaultReason reason) {
    ops.abort_all(ops.ctx);
    m->faulted = true;
    m->active = false;
    m->fault = 1;
    m->fault_reason = reason;
}

int queue_next(Machine* m, const Ops& ops) {
    const uint32_t t0 = m->chunk_index * m->chunk_us;
    uint32_t t1 = t0 + m->chunk_us;
    if (t1 > m->total_us) t1 = m->total_us;
    const float angle = 2.0f * kPi * (float)t1 / (float)m->period_us;
    const int32_t target =
        m->start_steps + m->down_sign *
                            (int32_t)lroundf((float)m->amp_steps *
                                             (1.0f - cosf(angle)));
    const int32_t delta = target - m->last_steps;
    if (abs32(delta) > kMaxChunkSteps) {
        fail(m, ops, FaultReason::ChunkSteps);
        return -1;
    }
    const uint32_t ticks = (t1 - t0) * 16u;
    if (ticks < 3200u || ticks > 65535u) {
        fail(m, ops, FaultReason::ChunkTicks);
        return -1;
    }
    const int rc = ops.timed_chunk(ops.ctx, m->axis, (int16_t)delta,
                                   (uint16_t)ticks);
    if (rc < 0) {
        fail(m, ops, FaultReason::TimedChunk);
        return -1;
    }
    if (rc == 0) {
        m->last_steps = target;
        ++m->chunk_index;
    }
    return rc;
}

}  // namespace

void init(Machine* m) {
    m->active = false;
    m->faulted = false;
    m->done = false;
    m->span_unset = false;
    m->fault_reason = FaultReason::None;
    m->fault = 0;
    m->axis = 0xFF;
    m->chunk_index = 0;
    m->chunk_total = 0;
}

StartResult start(Machine* m, const Ops& ops, uint8_t axis, uint32_t amp_mm,
                  uint32_t period_ms, uint32_t circ_mm, int8_t up_sign,
                  uint32_t cycles) {
    if (m->active) {
        return StartResult::Busy;
    }
    if (axis >= kDriverCount || amp_mm == 0 || period_ms == 0 ||
        circ_mm == 0 || cycles == 0 || cycles > 100 ||
        (up_sign != 1 && up_sign != -1)) {
        return StartResult::BadArgument;
    }
    if (period_ms < 100 || period_ms > 60000) {
        return StartResult::BadPeriod;
    }
    if (ops.homing_busy(ops.ctx)) {
        return StartResult::HomingActive;
    }
    if (ops.playback_active(ops.ctx)) {
        return StartResult::PlaybackActive;
    }
    if (!ops.driver_ready(ops.ctx, axis)) {
        return StartResult::DriverNotReady;
    }
    if (ops.axis_running(ops.ctx, axis)) {
        return StartResult::AxisRunning;
    }

    const float spm =
        200.0f * (float)ops.microsteps(ops.ctx, axis) / (float)circ_mm;
    const int32_t amp_steps = (int32_t)lroundf((float)amp_mm * spm);
    if (amp_steps < 1) {
        return StartResult::AmplitudeTooSmall;
    }
    const float v_peak =
        2.0f * kPi * (float)amp_steps * 1000.0f / (float)period_ms;
    if (v_peak > (float)kMaxStepHz) {
        return StartResult::PeakTooHigh;
    }

    const uint64_t total64 = (uint64_t)cycles * (uint64_t)period_ms * 1000u;
    if (total64 > 0xFFFFFFFFull) {
        return StartResult::TotalOverflow;
    }
    const uint32_t total_us = (uint32_t)total64;
    // v_peak <= kMaxStepHz guarantees chunk_us >= 1e6*128/200000 = 640, so
    // only the upper clamp is reachable.
    uint32_t chunk_us = (uint32_t)(1000000.0f * (float)kMaxChunkSteps / v_peak);
    if (chunk_us > kMaxChunkUs) chunk_us = kMaxChunkUs;

    const int32_t start_steps = ops.axis_position(ops.ctx, axis);
    const int8_t down_sign = (int8_t)-up_sign;
    const uint16_t span = ops.span_turns(ops.ctx, axis);
    m->span_unset = span == 0;
    if (span > 0) {
        // span is the full down-and-up excursion in turns; the one-way
        // stroke the cosine may use is half of it, in current-ustep steps.
        const int64_t stroke = (int64_t)span * 100 *
                               (int64_t)ops.microsteps(ops.ctx, axis);
        const int64_t start_down = (int64_t)down_sign * start_steps;
        if (start_down < 0 || start_down >= stroke) {
            return StartResult::StartNotBelowStop;
        }
        const int64_t available = stroke - start_down;
        if ((int64_t)amp_steps * 2 > available) {
            return StartResult::AmplitudeTooLarge;
        }
    }

    ops.set_axis_enabled(ops.ctx, axis, true);

    m->axis = axis;
    m->down_sign = down_sign;
    m->start_steps = start_steps;
    m->last_steps = start_steps;
    m->amp_steps = amp_steps;
    m->steps_per_mm = spm;
    m->period_us = period_ms * 1000u;
    m->total_us = total_us;
    m->chunk_us = chunk_us;
    m->chunk_index = 0;
    m->chunk_total = (total_us + chunk_us - 1u) / chunk_us;
    const uint32_t last_us = total_us - (m->chunk_total - 1u) * chunk_us;
    // total_us is a multiple of 1000, so a one-chunk take can never land in
    // this tail.
    if (last_us < kMinChunkUs) {
        --m->chunk_total;
    }
    m->amp_mm = amp_mm;
    m->period_ms = period_ms;
    m->v_peak = v_peak;
    m->a_peak = (2.0f * kPi * 1000.0f / (float)period_ms) *
                (2.0f * kPi * 1000.0f / (float)period_ms) *
                (float)amp_steps;
    m->faulted = false;
    m->fault = 0;
    m->fault_reason = FaultReason::None;
    m->done = false;
    m->active = true;
    return StartResult::Ok;
}

void stop(Machine* m, const Ops& ops) {
    if (m->active) {
        ops.abort_all(ops.ctx);
    }
    m->active = false;
    m->faulted = false;
    m->fault = 0;
    m->fault_reason = FaultReason::None;
    m->done = false;
    m->chunk_index = 0;
    m->chunk_total = 0;
    m->axis = 0xFF;
}

void poll(Machine* m, const Ops& ops) {
    if (!m->active) return;
    if (m->chunk_index >= m->chunk_total) {
        if (!ops.axis_running(ops.ctx, m->axis)) {
            m->active = false;
            m->done = true;
        }
        return;
    }
    for (;;) {
        const int rc = queue_next(m, ops);
        if (rc < 0) return;
        if (rc > 0) return;  // queue full; retry next loop
        if (m->chunk_index >= m->chunk_total) return;
    }
}

bool active(const Machine& m) {
    return m.active;
}

uint8_t fault_flags(const Machine& m) {
    return m.faulted ? m.fault : 0;
}

}  // namespace sine_core
