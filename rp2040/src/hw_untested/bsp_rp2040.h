#pragma once

#include <hardware/structs/systick.h>
#include <pico.h>
#include <pico/stdlib.h>
#include <stdint.h>

// RP2040 timing primitives used by the BSP implementation and by the rest of
// the TMC code in hw_untested. All three run from RAM: wait_until16 can hold
// the CPU for a whole bit while interrupts are masked.

inline uint16_t __not_in_flash_func(cycles_now16)() {
    return (uint16_t)(systick_hw->cvr ^ 0xFFFFu);
}

inline void __not_in_flash_func(wait_until_cycles16)(uint16_t target) {
    while ((int16_t)(cycles_now16() - target) < 0) {
        tight_loop_contents();
    }
}

inline uint16_t __not_in_flash_func(us_raw16)() {
    return (uint16_t)time_us_32();
}
