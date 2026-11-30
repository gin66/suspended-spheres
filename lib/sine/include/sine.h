#pragma once

#include <stdint.h>

// Bench cosine playback module. It owns the waveform and chunk state and
// drives the stepper through `sine_bsp`. Float math is intentional.
//
// This is a bench tool, not the show path.

namespace sine {

struct Snapshot {
    bool active;
    bool faulted;
    uint8_t axis;
    uint32_t amp_mm;
    uint32_t period_ms;
    uint32_t chunk_us;
    uint32_t chunk_index;
    uint32_t chunk_total;
    float v_peak_mm_s;
    float a_peak_mm_s2;
};

void begin();

// amp_mm is the peak displacement below the start; the load spans 2*amp_mm.
// up_sign is the homing up direction (-1 or +1); the sine always moves down
// from the crest. Returns false when rejected.
bool start(uint8_t axis, uint32_t amp_mm, uint32_t period_ms, uint32_t circ_mm,
           int8_t up_sign, uint32_t cycles);

void stop();
void poll();
bool active();
uint8_t faultFlags();

// Fill the caller's snapshot for the bench print. Safe when idle.
void snapshot(Snapshot* out);

}  // namespace sine
