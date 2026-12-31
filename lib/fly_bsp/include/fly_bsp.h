#pragma once

#include <stdint.h>

// Board support for the Fly-Micro4 policy code. A plain struct of function
// pointers plus one context pointer: no virtual classes, no templates. The
// hardware file and the host stub each fill one instance.
//
// The BSP moves one register transaction at a time. It does not encode UART
// bytes and it does not implement the IFCNT retry loop; tmc_regs owns that.
//
// `Ops` is the whole API: `ctx` plus function pointers and nothing else. No
// latch, no position, no mask and no counter is stored here. Every bit of
// state a call reads or writes lives behind `ctx`, in the driver's private
// data (rp2040/src/hw_untested/fly_bsp_hw.cpp) or in the host stub's private
// data (tests/fly_bsp_stub.cpp), and neither is named by this header.
//
// DIAG exists in two forms, both read-only through `Ops`: the rising-edge
// latch (diag_pending/diag_take/diag_sticky/diag_clear) and the live pin
// level (diag_level). Nothing here sets either; the level is a hardware
// state, so no op writes it.

namespace fly_bsp {

constexpr uint8_t kAxisCount = 4;

enum class SgRead : uint8_t {
    Ok,
    ReadFail,
    DiagAbort,
};

struct Ops {
    void* ctx;

    // Rising-edge latch for one axis. diag_pending does not clear it.
    bool (*diag_pending)(void* ctx, uint8_t axis);
    // Returns and clears the latch into the sticky bit.
    bool (*diag_take)(void* ctx, uint8_t axis);
    // The sticky bit only; raises no edge and clears nothing.
    bool (*diag_sticky)(void* ctx, uint8_t axis);
    // Drops both the latch and the sticky bit.
    void (*diag_clear)(void* ctx, uint8_t axis);
    // The live DIAG pin level (1 = asserted). Read-only: it raises no edge,
    // takes no latch and clears nothing, so it is protected on every poll. Policy
    // that needs the level reads it here and nowhere else; there is no
    // side-channel accessor for it.
    bool (*diag_level)(void* ctx, uint8_t axis);

    SgRead (*sg_read)(void* ctx, uint8_t axis, bool stop_on_diag,
                      uint16_t* sg);

    // One register transaction. No IFCNT read, no retry, no byte buffer.
    bool (*reg_write)(void* ctx, uint8_t axis, uint8_t reg, uint32_t value);
    // Leaves *value unchanged when it returns false.
    bool (*reg_read)(void* ctx, uint8_t axis, uint8_t reg, uint32_t* value);

    // One TMC2209 device, one register file. Each is one verified write;
    // the shadow updates only on success. No retry here (homing_core owns it).
    // SGTHRS = sgthrs, verified.
    bool (*set_stall_guard)(void* ctx, uint8_t axis, uint8_t sgthrs);
    // TCOOLTHRS = value & 0xFFFFF, verified.
    bool (*set_tcoolthrs)(void* ctx, uint8_t axis, uint32_t value);
    // IHOLD_IRUN from the tmc_regs current formula, verified.
    bool (*set_currents)(void* ctx, uint8_t axis, uint16_t run_ma,
                         uint16_t hold_ma);
    // GCONF spread-cycle select, verified + readback; failure leaves mode.
    bool (*set_spread_cycle)(void* ctx, uint8_t axis, bool enable);

    // One finite move of `steps` in the configured speed/acceleration.
    bool (*stepper_start)(void* ctx, uint8_t axis, int32_t steps);
    // Decelerated stop.
    void (*stepper_stop)(void* ctx, uint8_t axis);
    // Stop the generator now: one driver call, no position read or rebase.
    void (*stepper_stop_now)(void* ctx, uint8_t axis);
    // Re-arm the command queue after stop-now so the next move is accepted.
    void (*stepper_resume_commands)(void* ctx, uint8_t axis);
    // Replace the commanded position without moving.
    void (*stepper_set_position)(void* ctx, uint8_t axis, int32_t position);
    bool (*stepper_stopped)(void* ctx, uint8_t axis);
    bool (*stepper_enable)(void* ctx, uint8_t axis, bool enable);
    int32_t (*stepper_position)(void* ctx, uint8_t axis);
    bool (*stepper_configure)(void* ctx, uint8_t axis, uint32_t speed_hz,
                              uint32_t accel_hz2);

    bool (*driver_ready)(void* ctx, uint8_t axis);

    // One bank call for all four drivers.
    void (*drivers_enable)(void* ctx, bool enable);
    // Hardware performs the watchdog/Katapult reset and does not return.
    void (*request_bootloader_reset)(void* ctx);

    uint32_t (*now_ms)(void* ctx);
};

}  // namespace fly_bsp
