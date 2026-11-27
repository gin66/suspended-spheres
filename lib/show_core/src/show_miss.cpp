/* show_miss.cpp — rolling-tag group received masks for the 8-byte report. */

#include "show_core/show_core.h"

#include <string.h>

namespace {

const uint8_t kFullTags = (uint8_t)((1u << SHOW_MISS_TAGS) - 1u);

}  // namespace

void show_miss_init(show_miss_t *m, uint8_t group) {
    if (m == NULL) return;
    memset(m, 0, sizeof(*m));
    m->group = group;
}

void show_miss_add(show_miss_t *m,
                   const uint8_t received[MC_AXES_PER_NODE],
                   uint8_t tag) {
    if (m == NULL || received == NULL || tag >= SHOW_MISS_TAGS) return;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (received[i])
            m->mask[i] |= (uint16_t)(1u << tag);
        else
            m->mask[i] &= (uint16_t)~(1u << tag);
    }
    m->seen |= (uint8_t)(1u << tag);
}

void show_miss_finalize(show_miss_t *m,
                        const uint8_t rx[MC_AXES_PER_NODE],
                        const uint8_t position[MC_AXES_PER_NODE]) {
    if (m == NULL || rx == NULL || position == NULL) return;
    uint8_t received[MC_AXES_PER_NODE];
    for (uint8_t tag = 0; tag < SHOW_MISS_TAGS; ++tag) {
        for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
            received[i] =
                (position[i] == MC_POS_UNASSIGNED)
                    ? 1u
                    : (uint8_t)((rx[i] >> tag) & 1u);
        }
        show_miss_add(m, received, tag);
    }
}

int show_miss_due(const show_miss_t *m) {
    if (m == NULL) return 0;
    return (m->seen & kFullTags) == kFullTags ? 1 : 0;
}

int show_miss_pack(show_miss_t *m, uint8_t out[8]) {
    if (m == NULL || out == NULL || !show_miss_due(m)) return -1;

    int any_miss = 0;
    memset(out, 0, 8);
    out[0] = m->group;
    out[1] = m->counter;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        const uint8_t mask = (uint8_t)(m->mask[i] & kFullTags);
        out[2 + i] = mask;
        if (mask != kFullTags) any_miss = 1;
    }
    out[6] = any_miss ? 0x01u : 0x00u;

    ++m->group;
    ++m->counter;
    memset(m->mask, 0, sizeof(m->mask));
    m->seen = 0;
    return 0;
}

int show_miss_unpack(const uint8_t in[8], uint16_t mask[MC_AXES_PER_NODE],
                     uint8_t *group, uint8_t *counter, uint8_t *flags) {
    if (in == NULL || mask == NULL) return -1;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        mask[i] = (uint16_t)(in[2 + i] & kFullTags);
    if (group != NULL) *group = in[0];
    if (counter != NULL) *counter = in[1];
    if (flags != NULL) *flags = in[6];
    return 0;
}
