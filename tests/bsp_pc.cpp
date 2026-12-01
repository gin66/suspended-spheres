#include "bsp_pc.h"

namespace {

uart_sim::Sim* g_sim = nullptr;
bool g_diag_armed = false;
bool g_diag_fired = false;
uint32_t g_diag_at = 0;
uint32_t g_irq_events[32] = {};
bool g_read_override = false;
bool g_read_level = true;
bool g_line_toggle = false;
bool g_toggle_state = false;
bool g_dir_out = true;
bool g_pulled_up = true;
bool g_pulled_down = false;

uint16_t pc_now16(void*) {
    return g_sim == nullptr ? 0 : (uint16_t)g_sim->now();
}

bool pc_wait16(void*, uint16_t target) {
    if (g_sim == nullptr) {
        return false;
    }
    const uint16_t now = (uint16_t)g_sim->now();
    // Mirror rp_wait16: spin only when the deadline is still ahead. A
    // deadline at or behind now returns false and does not advance time.
    if ((int16_t)(now - target) >= 0) {
        return false;
    }
    const uint16_t delta = (uint16_t)(target - now);
    g_sim->advance_to(g_sim->now() + delta);
    // Model the DIAG pad: a scheduled edge sets the GPIO interrupt register
    // (pin 0, pc_diag_pin) so the shared latch logic sees it like hardware.
    if (g_diag_armed && !g_diag_fired && g_sim->now() >= g_diag_at) {
        g_diag_fired = true;
        g_irq_events[0] |= bsp::kEdgeRise;
    }
    return true;
}

void pc_drive(void*, uint8_t, bool out, bool level) {
    if (g_sim != nullptr) {
        g_sim->rp_drive(out, level);
    }
}

bool pc_read(void*, uint8_t) {
    if (g_read_override) {
        return g_read_level;
    }
    if (g_line_toggle) {
        g_toggle_state = !g_toggle_state;
        return g_toggle_state;
    }
    return g_sim != nullptr && g_sim->read();
}

uint32_t pc_irq_save(void*) {
    return 0;
}

void pc_irq_restore(void*, uint32_t) {}

void pc_gpio_init(void*, uint8_t) {}
void pc_gpio_set_sio(void*, uint8_t) {}
void pc_gpio_set_input_enabled(void*, uint8_t, bool) {}
void pc_gpio_pull_up(void*, uint8_t) {}
void pc_gpio_pull_none(void*, uint8_t) {}
bool pc_gpio_is_pulled_up(void*, uint8_t) { return g_pulled_up; }
bool pc_gpio_is_pulled_down(void*, uint8_t) { return g_pulled_down; }
bool pc_gpio_dir_out(void*, uint8_t) { return g_dir_out; }
int pc_gpio_function(void*, uint8_t) { return 5; }
uint32_t pc_gpio_irq_events(void*, uint8_t pin) {
    return pin < 32 ? g_irq_events[pin] : 0;
}
void pc_gpio_irq_ack(void*, uint8_t pin, uint32_t events) {
    if (pin < 32) g_irq_events[pin] &= ~events;
}
void pc_gpio_irq_enable_rise(void*, uint8_t, bool) {}
uint32_t pc_clock_hz(void*) { return 133000000u; }
uint32_t pc_now_ms(void*) {
    return g_sim == nullptr ? 0 : (uint32_t)(g_sim->now() / 1000u);
}
uint16_t pc_us_now16(void*) {
    return g_sim == nullptr ? 0 : (uint16_t)g_sim->now();
}
uint32_t pc_us_now32(void*) {
    return g_sim == nullptr ? 0 : (uint32_t)g_sim->now();
}
uint8_t pc_diag_pin(void*, uint8_t) { return 0; }
uint8_t pc_uart_address(void*, uint8_t axis) { return axis; }

}  // namespace

const bsp::Ops& bsp::ops() {
    static const bsp::Ops ops = {
        nullptr,
        pc_now16,
        pc_wait16,
        pc_drive,
        pc_read,
        pc_irq_save,
        pc_irq_restore,
        0,
        pc_gpio_init,
        pc_gpio_set_sio,
        pc_gpio_set_input_enabled,
        pc_gpio_pull_up,
        pc_gpio_pull_none,
        pc_gpio_is_pulled_up,
        pc_gpio_is_pulled_down,
        pc_gpio_dir_out,
        pc_gpio_function,
        pc_gpio_irq_events,
        pc_gpio_irq_ack,
        pc_gpio_irq_enable_rise,
        pc_clock_hz,
        pc_us_now16,
        pc_us_now32,
        pc_now_ms,
        pc_diag_pin,
        pc_uart_address,
    };
    return ops;
}

namespace bsp_pc {

void set_irq_events(uint8_t pin, uint32_t mask) {
    if (pin < 32) g_irq_events[pin] = mask;
}

void set_diag_trip(bool tripped) {
    // A pending DIAG is a latched rising edge in the GPIO interrupt register
    // (pin 0, the value pc_diag_pin returns). The latch logic lives in lib/bsp.
    if (tripped) {
        g_irq_events[0] |= bsp::kEdgeRise;
    } else {
        g_irq_events[0] &= ~bsp::kEdgeRise;
    }
}

void set_gpio_read_override(bool enabled, bool level) {
    g_read_override = enabled;
    g_read_level = level;
}

void set_line_toggle(bool on) {
    g_line_toggle = on;
    g_toggle_state = false;
}

void set_gpio_props(bool dir_out, bool pulled_up, bool pulled_down) {
    g_dir_out = dir_out;
    g_pulled_up = pulled_up;
    g_pulled_down = pulled_down;
}

void bind(uart_sim::Sim* sim) {
    g_sim = sim;
}

void arm_diag(uint32_t at) {
    g_diag_armed = true;
    g_diag_fired = false;
    g_diag_at = at;
}

void clear() {
    g_sim = nullptr;
    g_diag_armed = false;
    g_diag_fired = false;
    g_diag_at = 0;
    for (int i = 0; i < 32; ++i) g_irq_events[i] = 0;
    // Reset the shared latch policy's state too.
    bsp::diag_watch(-1);
    (void)bsp::diag_trip_taken();
    g_read_override = false;
    g_read_level = true;
    g_line_toggle = false;
    g_toggle_state = false;
    g_dir_out = true;
    g_pulled_up = true;
    g_pulled_down = false;
}

}  // namespace bsp_pc
