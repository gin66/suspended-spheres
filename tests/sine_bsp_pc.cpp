#include "sine_bsp_pc.h"

#include "sine_bsp.h"

namespace sine_fake {

uint16_t micro[4] = {16, 16, 16, 16};
bool ready = true;
bool running = false;
bool homing = false;
bool playback = false;
int32_t pos = 0;
uint16_t span = 0;
bool enabled = false;
int enables = 0;
int aborts = 0;
int chunk_rc = 0;
int chunks = 0;
int logs = 0;

void reset() {
    for (int i = 0; i < 4; ++i) micro[i] = 16;
    ready = true;
    running = false;
    homing = false;
    playback = false;
    pos = 0;
    span = 0;
    enabled = false;
    enables = 0;
    aborts = 0;
    chunk_rc = 0;
    chunks = 0;
    logs = 0;
}

}  // namespace sine_fake

namespace sine_bsp {
namespace {

uint16_t op_micro(uint8_t a) { return sine_fake::micro[a]; }
bool op_ready(uint8_t) { return sine_fake::ready; }
bool op_running(uint8_t) { return sine_fake::running; }
int32_t op_pos(uint8_t) { return sine_fake::pos; }
void op_enable(uint8_t, bool e) {
    sine_fake::enabled = e;
    ++sine_fake::enables;
}
void op_abort() { ++sine_fake::aborts; }
int op_chunk(uint8_t, int16_t, uint16_t) {
    ++sine_fake::chunks;
    return sine_fake::chunk_rc;
}
bool op_homing() { return sine_fake::homing; }
uint16_t op_span(uint8_t) { return sine_fake::span; }
bool op_playback() { return sine_fake::playback; }
void op_log(const char*) { ++sine_fake::logs; }

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {
        op_micro,      op_ready,    op_running,  op_pos,
        op_enable,     op_abort,    op_chunk,    op_homing,
        op_span,       op_playback, op_log,
    };
    return s_ops;
}

}  // namespace sine_bsp
