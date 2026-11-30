#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// TMC2209 register formulas and the single verified-write path. Policy only:
// no Arduino, no Pico SDK, no FastAccelStepper, no UART bytes.

namespace tmc_regs {

// Register addresses (doc/motion_streaming_whitepaper.md §5.6).
constexpr uint8_t kGconf = 0x00;
constexpr uint8_t kIfcnt = 0x02;
constexpr uint8_t kSlaveconf = 0x03;
constexpr uint8_t kIholdIrun = 0x10;
constexpr uint8_t kTpowerdown = 0x11;
constexpr uint8_t kTpwmthrs = 0x13;
constexpr uint8_t kTcoolthrs = 0x14;
constexpr uint8_t kSgthrs = 0x40;
constexpr uint8_t kSgResult = 0x41;
constexpr uint8_t kChopconf = 0x6C;
constexpr uint8_t kDrvStatus = 0x6F;
constexpr uint8_t kPwmconf = 0x70;

// bit 6 = 1 pdn_disable, bit 7 = 1 mstep_reg_select, bit 8 = 1 multistep_filt,
// bits 0/1 = 0 keep external current sensing and the digital current scale.
constexpr uint32_t kInitGconf = (1u << 6) | (1u << 7) | (1u << 8);
// GCONF bits that are checked after a write.
constexpr uint32_t kGconfMask = 0x1C7u;

constexpr uint32_t kChopconfBase = 0x10000053;
constexpr uint32_t kChopconfMres = 4;  // 16 microsteps
constexpr uint32_t kChopconfToff = 4;
constexpr uint32_t kChopconfIntpol = 1;

// I_rms = (CS+1)/32 * V_fs/(R_sense+0.02) / sqrt(2), with R_sense = 0.110.
// CS+1 = 588313 * mA / (1e8 * V_fs), V_fs = 0.325 V or 0.180 V.
uint32_t csFor(uint32_t ma, bool vsense);
void currentScale(uint16_t run_ma, bool* vsense, uint32_t* irun);
uint32_t iholdFor(uint32_t irun, uint16_t run_ma, uint16_t hold_ma);
// IHOLD_IRUN register value: IHOLD, IRUN and IHOLDDELAY=1.
uint32_t iholdIrunValue(uint32_t irun, uint32_t ihold);
uint32_t chopconfValue(bool vsense);
uint8_t mresFor(uint16_t microsteps);

// GCONF is readable, so these bits are checked after a write.
uint32_t initGconf(bool spread_cycle);
bool gconfSpreadCycle(uint32_t gconf);
bool gconfSafetyBits(uint32_t gconf);
bool gconfMatches(uint32_t got, uint32_t want);

// True when StallGuard4 can be trusted for a stall: moving, StealthChop,
// SGTHRS != 0, and TSTEP inside the TCOOLTHRS window. Pure over the status
// fields; the live shadow stays beside the chip code.
bool stallArmed(uint32_t drv_status, uint8_t sgthrs, uint32_t tstep,
                uint32_t tcoolthrs);

enum class ConfigResult : uint8_t {
    Ok,
    WriteFailed,
    ReadFailed,
    Mismatch,
};

// The 3-attempt IFCNT sequence. Each try reads IFCNT, writes the register and
// reads IFCNT again; success only when the unsigned 8-bit delta is 1.
bool write_verified(const fly_bsp::Ops& ops, uint8_t axis, uint8_t reg,
                    uint32_t value);

// write_verified, then one GCONF readback against kGconfMask. No second
// write path.
ConfigResult write_gconf(const fly_bsp::Ops& ops, uint8_t axis,
                         uint32_t value, uint32_t* readback = nullptr);

}  // namespace tmc_regs
