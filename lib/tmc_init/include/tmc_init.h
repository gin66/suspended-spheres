#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Per-motor TMC2209 bring-up. Pure over the BSP and tmc_regs: the sequence,
// the write order and the failure result are host-testable with the stub.
//
// The first write sets SENDDELAY (SLAVECONF) so every later verified write
// already sees a clean reply gap. It is raw because the reply delay it sets is
// what verification needs. The GCONF write disables the PDN/idle function
// (pdn_disable) and enables the precaution bits; it is verified with a readback.

namespace tmc_init {

struct Config {
    uint16_t run_ma = 300;
    uint16_t hold_ma = 300;
    bool spread_cycle = true;
    uint8_t send_delay = 2;
    uint32_t pwmconf = 0xC10D0024;
    uint32_t tpowerdown = 20;
    uint32_t tcoolthrs = 0xFFFFF;
    uint8_t sgthrs = 40;
};

enum class Status : uint8_t {
    Ok,
    SendDelayFailed,
    GconfFailed,
    ChopconfFailed,
    IholdFailed,
    PwmconfFailed,
    TpowerdownFailed,
    TpwmthrsFailed,
    TcoolthrsFailed,
    SgthrsFailed,
};

struct Result {
    Status status = Status::Ok;
    uint32_t gconf = 0;        // GCONF readback when written
    uint32_t chopconf = 0;     // CHOPCONF value written
    bool ready = false;        // every step succeeded
};

// Bring up one motor through the BSP. Stops at the first failed write; later
// registers are not written. Returns ready only when all steps succeed.
Result begin_axis(const fly_bsp::Ops& ops, uint8_t axis, const Config& cfg);

}  // namespace tmc_init
