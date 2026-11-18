/* show_miss.cpp — per-window received masks for the 8-byte miss report. */

#include "show_core/show_core.h"

#include <string.h>

namespace {

const uint16_t kFullMask =
    (uint16_t)((1u << SHOW_MISS_WINDOWS) - 1u);   /* 0x3FF */

}  // namespace

void show_miss_init(show_miss_t *m, uint8_t base_seq) {
    if (m == NULL) return;
    memset(m, 0, sizeof(*m));
    m->base = (uint8_t)(base_seq & 0x0Fu);
}

void show_miss_add(show_miss_t *m,
                   const uint8_t received[MC_AXES_PER_NODE],
                   uint8_t window_seq) {
    if (m == NULL || received == NULL) return;
    const unsigned slot =
        (unsigned)((window_seq - m->base) & 0x0Fu);
    if (slot >= SHOW_MISS_WINDOWS) return;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (received[i])
            m->mask[i] |= (uint16_t)(1u << slot);
        else
            m->mask[i] &= (uint16_t)~(1u << slot);
    }
    m->seen |= (uint16_t)(1u << slot);
}

int show_miss_due(const show_miss_t *m) {
    if (m == NULL) return 0;
    return (m->seen & kFullMask) == kFullMask ? 1 : 0;
}

int show_miss_pack(show_miss_t *m, uint8_t out[8]) {
    if (m == NULL || out == NULL || !show_miss_due(m)) return -1;

    uint64_t v = 0;
    int any_miss = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        const uint16_t mask = (uint16_t)(m->mask[i] & kFullMask);
        v |= (uint64_t)mask << (10 * i);
        if (mask != kFullMask) any_miss = 1;
    }

    memset(out, 0, 8);
    out[0] = m->base;
    out[1] = m->counter;
    for (int i = 0; i < 5; ++i) out[2 + i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
    out[7] = any_miss ? 0x01u : 0x00u;

    m->base = (uint8_t)((m->base + SHOW_MISS_WINDOWS) & 0x0Fu);
    ++m->counter;
    memset(m->mask, 0, sizeof(m->mask));
    m->seen = 0;
    return 0;
}

int show_miss_unpack(const uint8_t in[8], uint16_t mask[MC_AXES_PER_NODE],
                     uint8_t *base, uint8_t *counter, uint8_t *flags) {
    if (in == NULL || mask == NULL) return -1;
    uint64_t v = 0;
    for (int i = 0; i < 5; ++i) v |= (uint64_t)in[2 + i] << (8 * i);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        mask[i] = (uint16_t)((v >> (10 * i)) & kFullMask);
    if (base != NULL) *base = in[0];
    if (counter != NULL) *counter = in[1];
    if (flags != NULL) *flags = in[7];
    return 0;
}
