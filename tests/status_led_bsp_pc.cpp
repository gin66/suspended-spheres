#include "status_led_bsp_pc.h"

#include "status_led_bsp.h"

namespace status_led_fake {

int init_calls = 0;
bool pin = true;
int set_calls = 0;
uint32_t now_ms = 0;

void reset() {
    init_calls = 0;
    pin = true;
    set_calls = 0;
    now_ms = 0;
}

}  // namespace status_led_fake

namespace status_led_bsp {
namespace {

void op_init_pin() {
    ++status_led_fake::init_calls;
    status_led_fake::pin = false;
}
void op_set_pin(bool on) {
    status_led_fake::pin = on;
    ++status_led_fake::set_calls;
}
uint32_t op_now_ms() { return status_led_fake::now_ms; }

}  // namespace

const Ops& ops() {
    static const Ops s_ops = {op_init_pin, op_set_pin, op_now_ms};
    return s_ops;
}

}  // namespace status_led_bsp
