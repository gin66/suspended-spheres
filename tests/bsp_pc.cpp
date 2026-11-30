#include "bsp_pc.h"

namespace {

uart_sim::Sim* g_sim = nullptr;
bool g_diag_armed = false;
bool g_diag_fired = false;
uint32_t g_diag_at = 0;

uint16_t pc_now16(void*) {
    return g_sim == nullptr ? 0 : (uint16_t)g_sim->now();
}

bool pc_wait16(void*, uint16_t target) {
    if (g_sim == nullptr) {
        return false;
    }
    const uint16_t now = (uint16_t)g_sim->now();
    const uint16_t delta = (uint16_t)(target - now);
    g_sim->advance_to(g_sim->now() + delta);
    return true;
}

void pc_drive(void*, uint8_t, bool out, bool level) {
    if (g_sim != nullptr) {
        g_sim->rp_drive(out, level);
    }
}

bool pc_read(void*, uint8_t) {
    return g_sim != nullptr && g_sim->read();
}

uint32_t pc_irq_save(void*) {
    return 0;
}

void pc_irq_restore(void*, uint32_t) {}

void pc_diag_watch(void*, int8_t) {}
void pc_gpio_init(void*, uint8_t) {}
void pc_gpio_set_sio(void*, uint8_t) {}
void pc_gpio_set_input_enabled(void*, uint8_t, bool) {}
void pc_gpio_pull_up(void*, uint8_t) {}
void pc_gpio_pull_none(void*, uint8_t) {}
bool pc_gpio_is_pulled_up(void*, uint8_t) { return true; }
bool pc_gpio_is_pulled_down(void*, uint8_t) { return false; }
bool pc_gpio_dir_out(void*, uint8_t) { return true; }
int pc_gpio_function(void*, uint8_t) { return 5; }
uint32_t pc_gpio_irq_events(void*, uint8_t) { return 0; }
void pc_gpio_irq_ack(void*, uint8_t, uint32_t) {}
void pc_gpio_irq_enable_rise(void*, uint8_t, bool) {}
uint32_t pc_clock_hz(void*) { return 125000000u; }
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

bool pc_diag_trip_taken(void*) { return false; }

bool pc_diag(void*, uint8_t) {
    if (g_sim == nullptr || !g_diag_armed || g_diag_fired) {
        return false;
    }
    if (g_sim->now() >= g_diag_at) {
        g_diag_fired = true;
        return true;
    }
    return false;
}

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
        pc_diag,
        pc_diag_watch,
        pc_diag_trip_taken,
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
}

}  // namespace bsp_pc
