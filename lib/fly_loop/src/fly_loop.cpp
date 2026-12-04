#include "fly_loop.h"

namespace fly_loop {

Effects poll(uint32_t now_ms, const Facts& facts, State& state) {
    const bool idle = !facts.homing_busy && !facts.span_busy &&
                      !facts.playback_active && !facts.sine_active &&
                      !facts.any_axis_running;
    if (facts.tmc_ready != kTmcAll || !idle ||
        (uint32_t)(now_ms - state.last_check_ms) < kSupplyCheckMs) {
        return {};
    }
    state.last_check_ms = now_ms;

    const uint8_t lost = facts.supply_lost_mask & ((uint8_t)(1u << fly_bsp::kAxisCount) - 1u);
    if (lost != 0 && !state.supply_lost) {
        state.supply_lost = true;
        Effects effects;
        effects.disable_axes = true;
        effects.tmc_ready_changed = true;
        effects.tmc_ready = 0;
        effects.wait_driver = true;
        return effects;
    }
    if (lost == 0 && state.supply_lost) {
        state.supply_lost = false;
        Effects effects;
        effects.tmc_ready_changed = true;
        effects.tmc_ready = 0;
        return effects;
    }
    return {};
}

}  // namespace fly_loop
