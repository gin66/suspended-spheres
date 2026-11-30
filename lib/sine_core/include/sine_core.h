#pragma once

#include <stdint.h>

// Bench cosine ("sine") playback: start validation, chunk timing and the
// trapezoid-free waveform. The float math is deliberately unchanged; it is
// host-testable and does not need the Pico. The firmware supplies the stepper
// and homing/playback state through Ops and prints the result.

namespace sine_core {

constexpr uint8_t kDriverCount = 4;

enum class StartResult : uint8_t {
    Ok,
    Busy,
    BadArgument,
    BadPeriod,
    HomingActive,
    PlaybackActive,
    DriverNotReady,
    AxisRunning,
    AmplitudeTooSmall,
    PeakTooHigh,
    TotalOverflow,
    StartNotBelowStop,
    AmplitudeTooLarge,
};

enum class FaultReason : uint8_t {
    None,
    ChunkSteps,
    ChunkTicks,
    TimedChunk,
};

struct Ops {
    void* ctx;

    uint16_t (*microsteps)(void* ctx, uint8_t axis);
    bool (*driver_ready)(void* ctx, uint8_t axis);
    bool (*axis_running)(void* ctx, uint8_t axis);
    int32_t (*axis_position)(void* ctx, uint8_t axis);
    void (*set_axis_enabled)(void* ctx, uint8_t axis, bool enable);
    void (*abort_all)(void* ctx);
    // Returns 0 queued, >0 queue full, <0 error.
    int (*timed_chunk)(void* ctx, uint8_t axis, int16_t steps, uint16_t ticks);

    bool (*homing_busy)(void* ctx);
    uint16_t (*span_turns)(void* ctx, uint8_t axis);
    bool (*playback_active)(void* ctx);
};

struct Machine {
    bool active = false;
    bool faulted = false;
    bool done = false;
    bool span_unset = false;
    FaultReason fault_reason = FaultReason::None;
    uint8_t fault = 0;
    uint8_t axis = 0xFF;
    int8_t down_sign = 1;
    int32_t start_steps = 0;
    int32_t amp_steps = 0;
    int32_t last_steps = 0;
    uint32_t period_us = 0;
    uint32_t chunk_us = 1000;
    uint32_t total_us = 0;
    uint32_t chunk_index = 0;
    uint32_t chunk_total = 0;
    float steps_per_mm = 64.0f;
    float v_peak = 0.0f;
    float a_peak = 0.0f;
    uint32_t amp_mm = 0;
    uint32_t period_ms = 0;
};

void init(Machine* m);

StartResult start(Machine* m, const Ops& ops, uint8_t axis, uint32_t amp_mm,
                  uint32_t period_ms, uint32_t circ_mm, int8_t up_sign,
                  uint32_t cycles);

void stop(Machine* m, const Ops& ops);

// Queue as many chunks as the stepper accepts. Sets `done` once the last
// chunk has played out.
void poll(Machine* m, const Ops& ops);

bool active(const Machine& m);
uint8_t fault_flags(const Machine& m);

}  // namespace sine_core
