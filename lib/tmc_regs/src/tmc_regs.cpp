#include "tmc_regs.h"

namespace tmc_regs {

uint32_t csFor(uint32_t ma, bool vsense) {
    const uint64_t numerator = 588313ull * ma;
    const uint32_t denominator = vsense ? 18000000u : 32500000u;
    const uint32_t cs_plus_one = (uint32_t)(numerator / denominator);
    return cs_plus_one == 0 ? 0 : cs_plus_one - 1;
}

void currentScale(uint16_t run_ma, bool* vsense, uint32_t* irun) {
    uint32_t cs = csFor(run_ma, false);
    bool high = false;
    if (cs < 16) {
        high = true;
        cs = csFor(run_ma, true);
    }
    if (cs > 31) {
        cs = 31;
    }
    *vsense = high;
    *irun = cs;
}

uint32_t iholdFor(uint32_t irun, uint16_t run_ma, uint16_t hold_ma) {
    if (run_ma == 0) {
        return 0;
    }
    uint32_t ihold = (irun * hold_ma) / run_ma;
    return ihold > 31 ? 31 : ihold;
}

uint32_t iholdIrunValue(uint32_t irun, uint32_t ihold) {
    return (ihold & 0x1Fu) | ((irun & 0x1Fu) << 8) | (1u << 16);
}

uint32_t chopconfValue(bool vsense) {
    uint32_t value = kChopconfBase;
    value = (value & ~0xFu) | kChopconfToff;
    value = (value & ~(0xFu << 24)) | (kChopconfMres << 24);
    value |= kChopconfIntpol << 28;
    value = (value & ~(1u << 17)) | (vsense ? (1u << 17) : 0);
    return value;
}

uint8_t mresFor(uint16_t microsteps) {
    switch (microsteps) {
        case 256: return 0;
        case 128: return 1;
        case 64:  return 2;
        case 32:  return 3;
        case 16:  return 4;
        case 8:   return 5;
        case 4:   return 6;
        case 2:   return 7;
        default:  return 0xFF;
    }
}

uint32_t initGconf(bool spread_cycle) {
    return kInitGconf | (spread_cycle ? (1u << 2) : 0u);
}

bool gconfSpreadCycle(uint32_t gconf) {
    return (gconf & (1u << 2)) != 0;
}

bool gconfSafetyBits(uint32_t gconf) {
    return (gconf & ((1u << 0) | (1u << 1))) == 0 &&
           (gconf & (1u << 6)) != 0;
}

bool gconfMatches(uint32_t got, uint32_t want) {
    return (got & kGconfMask) == (want & kGconfMask);
}

bool stallArmed(uint32_t drv_status, uint8_t sgthrs, uint32_t tstep,
                uint32_t tcoolthrs) {
    const bool moving = (drv_status & (1u << 31)) == 0;
    const bool stealth = (drv_status & (1u << 30)) != 0;
    return moving && stealth && sgthrs != 0 && tstep <= tcoolthrs;
}

bool write_verified(const fly_bsp::Ops& ops, uint8_t axis, uint8_t reg,
                    uint32_t value) {
    constexpr uint8_t kAttempts = 3;
    for (uint8_t attempt = 0; attempt < kAttempts; ++attempt) {
        uint32_t before = 0;
        const bool have_before = ops.reg_read(ops.ctx, axis, kIfcnt, &before);
        ops.reg_write(ops.ctx, axis, reg, value);
        uint32_t after = 0;
        if (have_before && ops.reg_read(ops.ctx, axis, kIfcnt, &after) &&
            (uint8_t)(after - before) == 1u) {
            return true;
        }
    }
    return false;
}

ConfigResult write_gconf(const fly_bsp::Ops& ops, uint8_t axis,
                         uint32_t value, uint32_t* readback) {
    if (!write_verified(ops, axis, kGconf, value)) {
        return ConfigResult::WriteFailed;
    }
    uint32_t got = 0;
    if (!ops.reg_read(ops.ctx, axis, kGconf, &got)) {
        return ConfigResult::ReadFailed;
    }
    if (!gconfMatches(got, value)) {
        return ConfigResult::Mismatch;
    }
    if (readback != nullptr) {
        *readback = got;
    }
    return ConfigResult::Ok;
}

}  // namespace tmc_regs
