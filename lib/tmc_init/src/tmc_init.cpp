#include "tmc_init.h"

#include "tmc_regs.h"

namespace tmc_init {

Result begin_axis(const fly_bsp::Ops& ops, uint8_t axis, const Config& cfg) {
    Result r;

    // 1. SENDDELAY first. It is write-only and unverified: the reply delay it
    //    sets is what the IFCNT verification needs for every later write.
    const uint32_t slaveconf = ((uint32_t)cfg.send_delay & 0x0Fu) << 8;
    if (!ops.reg_write(ops.ctx, axis, tmc_regs::kSlaveconf, slaveconf)) {
        r.status = Status::SendDelayFailed;
        return r;
    }

    // 2. GCONF: pdn_disable (IDLE off), mstep_reg_select, multistep_filt and
    //    the spread-cycle bit. Verified with the GCONF mask readback.
    uint32_t gconf_read = 0;
    if (tmc_regs::write_gconf(ops, axis, tmc_regs::initGconf(cfg.spread_cycle),
                              &gconf_read) != tmc_regs::ConfigResult::Ok) {
        r.status = Status::GconfFailed;
        return r;
    }
    r.gconf = gconf_read;

    // 3. CHOPCONF from the run-current VSENSE choice.
    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(cfg.run_ma, &vsense, &irun);
    const uint32_t chopconf = tmc_regs::chopconfValue(vsense);
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kChopconf, chopconf)) {
        r.status = Status::ChopconfFailed;
        return r;
    }
    r.chopconf = chopconf;

    // 4. IHOLD_IRUN.
    const uint32_t ihold = tmc_regs::iholdFor(irun, cfg.run_ma, cfg.hold_ma);
    const uint32_t ihold_irun =
        (ihold & 0x1Fu) | ((irun & 0x1Fu) << 8) | (1u << 16);
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kIholdIrun,
                                  ihold_irun)) {
        r.status = Status::IholdFailed;
        return r;
    }

    // 5..9. The remaining bring-up registers.
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kPwmconf, cfg.pwmconf)) {
        r.status = Status::PwmconfFailed;
        return r;
    }
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kTpowerdown,
                                  cfg.tpowerdown)) {
        r.status = Status::TpowerdownFailed;
        return r;
    }
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kTpwmthrs, 0)) {
        r.status = Status::TpwmthrsFailed;
        return r;
    }
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kTcoolthrs,
                                  cfg.tcoolthrs)) {
        r.status = Status::TcoolthrsFailed;
        return r;
    }
    if (!tmc_regs::write_verified(ops, axis, tmc_regs::kSgthrs, cfg.sgthrs)) {
        r.status = Status::SgthrsFailed;
        return r;
    }

    r.ready = true;
    return r;
}

}  // namespace tmc_init
