#include "gap_recorder.h"

#include <Arduino.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/regs/dma.h"
#include "hardware/regs/dreq.h"
#include "hardware/structs/pio.h"

#include "bsp.h"
#include "gap_recorder.pio.h"

namespace gap_recorder {

namespace {

// PIO0: FastAccelStepper does not run in the gaplog build, so all four of
// its state machines are unclaimed (platformio.ini PIO budget). SM0 carries
// the sampler; the production build never contains this file's callers.
uint8_t s_sm = 0;
uint16_t s_dma = 0;
uint32_t s_buffer[kWords];
uint32_t s_sample_hz = 0;
bool s_capturing = false;

}  // namespace

void begin() {
    const bsp::Ops& o = bsp::ops();
    const uint pin = o.tmc_uart_pin;

    if (pio_sm_is_claimed(pio0, s_sm)) {
        Serial.println("gaplog: PIO0 SM0 already claimed; aborting");
        return;
    }
    const uint offset = pio_add_program(pio0, &gap_sampler_program);
    pio_sm_config c = gap_sampler_program_get_default_config(offset);
    sm_config_set_in_pins(&c, pin);
    // Explicit push every 32 samples; autopush off.
    sm_config_set_in_shift(&c, true, false, kSamplesPerWord);
    pio_sm_init(pio0, s_sm, offset, &c);
    pio_sm_set_clkdiv_int_frac8(pio0, s_sm, kClkDivInt, 0);
    pio_sm_clear_fifos(pio0, s_sm);

    s_dma = (uint16_t)dma_claim_unused_channel(true);
    dma_channel_config d = dma_channel_get_default_config(s_dma);
    // The SDK default is the opposite of what a FIFO source needs: read
    // increment ON (walks off the FIFO register), write increment OFF (every
    // word lands on buffer[0]) and DREQ_FORCE (free-runs). Set all three
    // explicitly: fixed read address (the FIFO), advancing write address, and
    // the RX FIFO as the pacing source.
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, (uint)(DREQ_PIO0_RX0 + s_sm));
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    dma_channel_configure(s_dma, &d, s_buffer, &pio0_hw->rxf[s_sm], kWords,
                          false);
    Serial.print("gaplog: dma ch");
    Serial.print((int)s_dma);
    Serial.print(" al1_ctrl=0x");
    Serial.println((unsigned)dma_channel_hw_addr(s_dma)->al1_ctrl, HEX);

    // Two SM clocks per sample (`in pins, 1` + the taken `jmp`).
    s_sample_hz = clock_get_hz(clk_sys) / kClkDivInt / 2u;
    Serial.print("gaplog: recorder ready PIO0 SM");
    Serial.print((int)s_sm);
    Serial.print(" pin ");
    Serial.print((int)pin);
    Serial.print(" ~");
    Serial.print((unsigned)s_sample_hz);
    Serial.print(" Hz, ");
    Serial.print((unsigned)(kSamples / (s_sample_hz ? s_sample_hz : 1) * 1000u));
    Serial.println(" ms window");
}

bool capturing() { return s_capturing; }

bool arm() {
    if (s_sample_hz == 0) {
        Serial.println("gaplog: begin() first");
        return false;
    }
    memset(s_buffer, 0, sizeof(s_buffer));
    dma_channel_abort(s_dma);
    dma_channel_set_trans_count(s_dma, kWords, false);
    dma_channel_set_read_addr(s_dma, &pio0_hw->rxf[s_sm], false);
    dma_channel_set_write_addr(s_dma, s_buffer, false);
    pio_sm_clear_fifos(pio0, s_sm);
    dma_channel_start(s_dma);
    pio_sm_set_enabled(pio0, s_sm, true);
    s_capturing = true;
    return true;
}

uint32_t stop() {
    if (!s_capturing) {
        return 0;
    }
    dma_channel_abort(s_dma);
    pio_sm_set_enabled(pio0, s_sm, false);
    s_capturing = false;
    // The write address advanced by one word per transferred sample word.
    const uint32_t written =
        (dma_channel_hw_addr(s_dma)->write_addr - (uintptr_t)s_buffer) / 4u;
    // Bench diagnostics: where the chain stopped. fifo>0 with written==0 means
    // the SM pushed but the DMA never ran; fifo==0 with dma_left==kWords means
    // the SM never pushed.
    Serial.print("gaplog: stop words=");
    Serial.print((unsigned)written);
    Serial.print(" fifo=");
    Serial.print((unsigned)pio_sm_get_rx_fifo_level(pio0, s_sm));
    Serial.print(" dma_left=");
    Serial.print((unsigned)dma_channel_hw_addr(s_dma)->transfer_count);
    Serial.print(" ctrl=0x");
    Serial.print((unsigned)dma_channel_hw_addr(s_dma)->ctrl_trig, HEX);
    Serial.print(" al1=0x");
    Serial.print((unsigned)dma_channel_hw_addr(s_dma)->al1_ctrl, HEX);
    Serial.print(" pc_instr=0x");
    Serial.println((unsigned)pio0_hw->sm[s_sm].instr, HEX);
    return written > kWords ? kWords : written;
}

uint32_t sample_hz() { return s_sample_hz; }

const uint32_t* buffer() { return s_buffer; }

uint8_t sm_offset() { return s_sm; }

}  // namespace gap_recorder