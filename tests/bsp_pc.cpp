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
