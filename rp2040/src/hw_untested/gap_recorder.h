#pragma once

#include <stdint.h>

// PIO gap recorder for the TMC2209 single-wire UART.
//
// The measurement is the waveform of the wire gap between the
// request's last stop bit and the TMC's reply start - who drives the line,
// when the board's 20 k pull-down drags it low, when (if) the TMC takes it
// back high. No external probe can be hooked to GPIO9 on the installed node,
// so the wire is recorded by hardware on the node itself.
//
// begin() claims the first free state machine, PIO0 SM0 upward, and skips a
// block whose instruction memory cannot hold the program. Call it after
// FastAccelStepper has claimed its block when the steppers are in the image,
// so the sampler lands on the other PIO. It samples the mapped pin every two
// SM clocks and packs 32 samples per word; a DMA channel paced by that
// machine's RX FIFO moves the words to a RAM buffer. The machine runs
// autonomously: it keeps recording through the bit-bang's interrupt-masked
// sections, which no CPU sampler could.
//
// Bench-only. Built by the fly_micro4_gaplog and fly_micro4_gapstep envs
// (SS_GAP_RECORDER); the production image never contains it.

namespace gap_recorder {

constexpr uint32_t kSamplesPerWord = 32;
constexpr uint32_t kWords = 4096;  // 16 KiB buffer
constexpr uint32_t kSamples = kWords * kSamplesPerWord;
// SM clock divider (integer part). The sample rate is SM_clock / 2
// (`in pins, 1` + the taken `jmp`). At 133 MHz and divider 8 that is
// ~8.3 MS/s and the buffer holds ~15.8 ms - the ~700 us transaction fits.
// The decoder re-derives the true rate from the request frame, so the exact
// divider semantics need not be perfect.
constexpr uint32_t kClkDivInt = 8;

// Load the program, configure the state machine and the DMA channel. Does
// not sample. Must run after the TMC pin exists (tmc2209::begin) or at
// least after pin_init; the pin mapping is register-only, so calling it
// before is also fine.
void begin();

bool capturing();

// Zero the buffer, start the DMA and enable the state machine. The capture
// runs until stop(). The buffer holds ~15.8 ms; for a longer idle before the
// read, re-arm after the delay so the capture holds the idle tail plus the
// transaction instead of filling up during the delay.
bool arm();

// Abort the DMA and disable the state machine. Returns the number of valid
// words (the DMA write-address advance); a partially filled final word is
// lost and the decoder works on whole words only.
uint32_t stop();

// Nominal sample rate in Hz (SM clock / 2), 0 before begin().
uint32_t sample_hz();

// The recorded words, valid up to the count stop() returned.
const uint32_t* buffer();

// PIO block and state machine claimed by begin() (reporting).
uint8_t pio_index();
uint8_t sm_offset();

}  // namespace gap_recorder