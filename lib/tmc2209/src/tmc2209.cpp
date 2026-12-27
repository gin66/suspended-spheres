#include "tmc2209.h"

#include <string.h>

#include "bsp.h"
#include "fly_bsp.h"
#include "tmc_init.h"
#include "tmc_log.h"
#include "tmc_regs.h"
#include "tmc_uart_bits.h"
#include "tmc_wire.h"

#define Serial tmc2209::tmc_serial
#define HEX 16

namespace tmc2209 {
namespace {

constexpr uint32_t kEdgeRise = 1u << 3;  // RP2040 GPIO_IRQ_EDGE_RISE

inline const bsp::Ops& bo() { return bsp::ops(); }
inline uint8_t uart_pin() { return bo().tmc_uart_pin; }
inline uint8_t diag_pin(uint8_t index) {
    return bo().diag_pin(bo().ctx, index);
}
inline uint8_t uart_addr(uint8_t index) {
    return bo().uart_address(bo().ctx, index);
}

// The four PDN_UART pins share GPIO9. GPIO9 is UART1 RX but not a UART1 TX
// pin, and both PIO blocks are fully allocated (can2040 and four
// FastAccelStepper state machines). The whole datagram and the reply are
// therefore driven and sampled through SIO; no UART peripheral or TMC library
// is involved.

// Register addresses (doc/motion_streaming_whitepaper.md §5.6).
constexpr uint8_t kGconf = 0x00;
constexpr uint8_t kGstat = 0x01;
constexpr uint8_t kIfcnt = 0x02;
constexpr uint8_t kSlaveconf = 0x03;
constexpr uint8_t kOtpProg = 0x04;
constexpr uint8_t kOtpRead = 0x05;
constexpr uint8_t kIoin = 0x06;
constexpr uint8_t kFactoryConf = 0x07;
constexpr uint8_t kIholdIrun = 0x10;
constexpr uint8_t kTpowerdown = 0x11;
constexpr uint8_t kTstep = 0x12;
constexpr uint8_t kTpwmthrs = 0x13;
constexpr uint8_t kTcoolthrs = 0x14;
constexpr uint8_t kVactual = 0x22;
constexpr uint8_t kSgthrs = 0x40;
constexpr uint8_t kSgResult = 0x41;
constexpr uint8_t kMsCnt = 0x6A;
constexpr uint8_t kMsCurAct = 0x6B;
constexpr uint8_t kChopconf = 0x6C;
constexpr uint8_t kDrvStatus = 0x6F;
constexpr uint8_t kPwmconf = 0x70;
constexpr uint8_t kPwmScale = 0x71;
constexpr uint8_t kPwmAuto = 0x72;

constexpr uint16_t kDefaultRunMa = 300;
constexpr uint16_t kDefaultHoldMa = 300;
constexpr uint16_t kMaxRunMa = 800;  // bench cap; the reference uses 800 mA
constexpr uint8_t kDefaultMicrosteps = 16;
constexpr uint8_t kDefaultSgthrs = 40;
constexpr uint32_t kDefaultTcoolthrs = 0xFFFFF;
constexpr uint32_t kDefaultPwmconf = 0xC10D0024;
constexpr uint32_t kDefaultTpowerdown = 20;

// bit 6 = 1 pdn_disable, bit 7 = 1 mstep_reg_select, bit 8 = 1 multistep_filt,
// bits 0/1 = 0 keep external current sensing and the digital current scale.
// Measured 2026-11-10: SpreadCycle holds ~4x the StealthChop step rate
// (M0 74k vs 18k, M2 >=94k vs 21k at 300 mA). Motion therefore boots in
// SpreadCycle; homing switches to StealthChop at standstill.
constexpr bool kMotionSpreadCycle = true;
// SENDDELAY is written before any read so the reply always has a clean gap
// after our last stop bit. The bench can override it per axis.
constexpr uint8_t kDefaultSendDelay = 2;

// CHOPCONF/PWMCONF tuning is still queued; the SpreadCycle numbers in
// doc/tmc2209_characterization.md §8 Phase 4a use this bring-up chopper.
// CHOPCONF reset value used by the TMC2208/2209: TOFF=3, HSTRT=5, HEND=0,
// TBL=0, MRES=0, INTPOL=1. The bring-up then sets TOFF=4 and MRES=4.

// The reply is read one sample per bit at the bit centre. The bit period is
// the 1 MHz tick in clk_sys cycles times four (clk_sys / 1 000 000, exact at
// an integer-MHz clock), so a bit is 4 us and the rate is fixed 250 kBaud; the
// TMC auto-baud locks on at any other integer-MHz clk_sys. `sample <cycles>`
// keeps the historical 4x bench scale.
// Idle high bits between the last stop bit and the reader. The TMC takes the
// line high during SENDDELAY; keep driving until then so the board pull-down
// does not mask the start edge. Released too late, the drive runs into the
// start bit. The bench can sweep this with `idle`.
uint32_t s_idle_bits = 4;
// Current SLAVECONF SENDDELAY value; the reply window is derived from it.
uint8_t s_send_delay = kDefaultSendDelay;

// Datasheet failure recovery: the line must be idle high for at least 12 bit
// times before the first start bit after a glitch or long idle. A 1 us prelude
// is below the TMC's 16-clock glitch filter, so the first datagram after idle
// can be discarded. This wait runs with interrupts enabled.
constexpr uint32_t kPreIdleBits = 12;

// Bit timing, computed once in begin() and then left alone.
uint32_t s_sample_cycles = 0;  // bench sample period, in clk_sys cycles
uint16_t s_bit_cycles = 0;     // 4 * s_sample_cycles

uint8_t s_reply[tmc_uart_bits::kReplyBytes];
bool s_reply_ok = false;
uint32_t s_capture_elapsed_us = 0;
uint16_t s_mask_us = 0;
uint32_t s_refresh_mask_us = 0;

// DIAG is active high and StallGuard only pulses it. The RP2040 IO_BANK0
// intr register latches the edge even while the UART bit-bang masks the
// NVIC. The edge is enabled, but no ISR is registered: the main loop and
// the bit-bang poll the latched bits here and acknowledge them on read.
volatile uint8_t s_diag_events = 0;

void BSP_RAM(pollDiagLatched)() {
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        const uint8_t gpio = diag_pin((uint8_t)i);
        const uint32_t events = bo().gpio_irq_events(bo().ctx, gpio);
        if (events != 0) {
            bo().gpio_irq_ack(bo().ctx, gpio, events);
            if ((events & kEdgeRise) != 0) {
                s_diag_events |= (uint8_t)(1u << i);
            }
        }
    }
}

// The moving SG read arms exactly one axis. This driver owns the latch state;
// the policy (arm/poll/take) is the gated `lib/diag_latch`, and the wire engine
// polls this same instance through its Config. Init and every non-moving read
// leave the watch disarmed.
diag_latch::State s_diag_latch;
volatile bool s_diag_aborted = false;

// One counter set per UART address (the TMC2209 address is 0..3).
constexpr uint8_t kAddressCount = 4;
UartStats s_uart_stats[kAddressCount];

UartStats& statsFor(uint8_t address) {
    return s_uart_stats[address & 0x03u];
}

// Scheduling runs on the cycle clock: it reads the low 16 bits of SysTick's
// 24-bit down counter and XORs them with 0xFFFF, which turns the down count
// into an up count. Plain 16-bit arithmetic wraps naturally, so no mask is
// needed. The up-count wraps every 65,536 cycles (~524 us at 125 MHz). All
// deadlines sit on one absolute grid of uint16_t sums, which are exact
// modulo 2^16, and every wait call is decoded by the signed difference to a
// target only one bit (or one sample) away — far inside the ±32,768-cycle
// decode window of half the wrap period. Telemetry µs still come from the
// 1 MHz timer in a separate 16-bit field (us_raw16).
// The pin is an SIO output driving 1 at all times, except while the reply is
// sampled. That keeps the line idle-high without injecting any extra bit and
// removes the break-recovery wait between datagrams.
void BSP_RAM(uart_line_high)() {
    bo().gpio_drive(bo().ctx, uart_pin(), true, true);
}

void pin_init() {
    bo().gpio_init(bo().ctx, uart_pin());
    bo().gpio_set_sio(bo().ctx, uart_pin());
    bo().gpio_set_input_enabled(bo().ctx, uart_pin(), true);
    bo().gpio_pull_up(bo().ctx, uart_pin());
    uart_line_high();
}

// Build the datagram bit stream (start/data/stop per byte, no trailing idle).
void BSP_RAM(bb_tx_read)(const uint8_t* data, size_t len) {
    const uint16_t t0_us = bo().us_now16(bo().ctx);
    const tmc_wire::Config cfg = {s_bit_cycles, (uint8_t)s_idle_bits,
                                  (uint8_t)kPreIdleBits, &s_diag_latch,
                                  s_send_delay};
    s_reply_ok = tmc_wire::read_reply(data, len, cfg, s_reply);
    s_capture_elapsed_us = (uint16_t)(bo().us_now16(bo().ctx) - t0_us);
    s_mask_us = s_capture_elapsed_us;
    s_refresh_mask_us += s_mask_us;
}

void BSP_RAM(bb_tx_only)(const uint8_t* data, size_t len) {
    const tmc_wire::Config cfg = {s_bit_cycles, (uint8_t)s_idle_bits,
                                  (uint8_t)kPreIdleBits};
    tmc_wire::send(data, len, cfg);
    uart_line_high();
}

bool BSP_RAM(bb_decode)(uint8_t reply[tmc_uart_bits::kReplyBytes]) {
    if (!s_reply_ok || s_reply[0] != tmc_uart_bits::kSync ||
        tmc_uart_bits::crc8(s_reply, tmc_uart_bits::kReplyBytes - 1u) !=
            s_reply[tmc_uart_bits::kReplyBytes - 1u]) {
        return false;
    }
    memcpy(reply, s_reply, tmc_uart_bits::kReplyBytes);
    return true;
}

uint8_t driverAddress(uint8_t index) {
    return uart_addr(index);
}

// Send a read request and decode the 8-byte reply. A decode miss is a lost
// frame (framing/CRC/echo), not a bad value, so retry the read a few times
// before reporting failure. Every attempt is counted per address.
bool BSP_RAM(readTransact)(uint8_t address, uint8_t reg,
                  uint8_t reply[tmc_uart_bits::kReplyBytes]) {
    UartStats& stats = statsFor(address);
    // No s_diag_aborted gate here: that flag belongs to an armed (stop_on_
    // diag) read and is cleared by takeDiagAborted() in op_sg_read, but plain
    // reads (refresh()/printDriver) never take it. Gating every read on a
    // stale flag made status/stats print nothing forever after any homing DIAG
    // abort, and counted phantom read_diag failures. The flag is consumed in
    // the armed path (readRegister clears it before, sets after if latched).
    uint8_t request[tmc_uart_bits::kReplyBytes];
    const uint32_t len = tmc_uart_bits::encode(address, reg, 0, false, request);
    // One attempt. A retry loop would hide the true per-read reliability; the
    // caller sees a failed read instead, and the bench measures the real rate.
    stats.read_attempts++;
    bb_tx_read(request, len);
    if (bb_decode(reply) && reply[2] == reg) {
        stats.reads++;
        return true;
    }
    stats.read_failures++;
    if (s_reply_ok) {
        stats.read_badframe++;
    } else if (tmc_wire::fail_reason() == tmc_wire::Fail::NoStart) {
        stats.read_nostart++;
    } else if (tmc_wire::fail_reason() == tmc_wire::Fail::StopLow) {
        stats.read_stoplow++;
    } else {
        stats.read_diag++;
    }
    return false;
}

bool BSP_RAM(readAddressReg)(uint8_t address, uint8_t reg, uint32_t* value) {
    uint8_t reply[tmc_uart_bits::kReplyBytes];
    if (!readTransact(address, reg, reply)) {
        return false;
    }
    *value = ((uint32_t)reply[3] << 24) |
             ((uint32_t)reply[4] << 16) |
             ((uint32_t)reply[5] << 8) | reply[6];
    return true;
}

bool BSP_RAM(writeAddressReg)(uint8_t address, uint8_t reg, uint32_t value) {
    UartStats& stats = statsFor(address);
    stats.writes++;
    uint8_t request[tmc_uart_bits::kReplyBytes];
    const uint32_t len =
        tmc_uart_bits::encode(address, reg, value, true, request);
    bb_tx_only(request, len);
    return true;
}

/* This BSP is internal to tmc2209: the "axis" argument is the UART address,
 * because writeAddressRegVerified already works in addresses. */
bool regWriteOp(void*, uint8_t address, uint8_t reg, uint32_t value) {
    return writeAddressReg(address, reg, value);
}

bool regReadOp(void*, uint8_t address, uint8_t reg, uint32_t* value) {
    return readAddressReg(address, reg, value);
}

const fly_bsp::Ops& regOps() {
    static const fly_bsp::Ops ops = [] {
        fly_bsp::Ops o = {};
        o.reg_write = regWriteOp;
        o.reg_read = regReadOp;
        return o;
    }();
    return ops;
}

// A write has no reply, so a lost frame is invisible. IFCNT is the driver's
// count of accepted writes; the 3-attempt loop lives in tmc_regs.
bool BSP_RAM(writeAddressRegVerified)(uint8_t address, uint8_t reg, uint32_t value) {
    UartStats& stats = statsFor(address);
    const bool ok = tmc_regs::write_verified(regOps(), address, reg, value);
    if (ok) {
        stats.write_verified++;
        stats.writes_since_check++;
    } else {
        stats.write_failures++;
    }
    return ok;
}

// Every caller validates `index` (the public surface, refresh(), and the
// per-axis loops), so these thin adapters carry no second bounds branch.
bool BSP_RAM(readDriverReg)(uint8_t index, uint8_t reg, uint32_t* value) {
    return readAddressReg(driverAddress(index), reg, value);
}

bool BSP_RAM(writeDriverReg)(uint8_t index, uint8_t reg, uint32_t value) {
    return writeAddressRegVerified(driverAddress(index), reg, value);
}

Config s_config[kDriverCount];
DriverStatus s_status[kDriverCount];
uint16_t s_microsteps[kDriverCount] = {16, 16, 16, 16};
// CHOPCONF shadow. On this board CHOPCONF reads fail ~7 of 8 times while the
// other registers read cleanly, and setCurrents used to require that read as
// its first step. The shadow is what the firmware has written (IFCNT-verified),
// so current changes no longer depend on a flaky read.
uint32_t s_chopconf[kDriverCount];
uint8_t s_ready_mask = 0;
uint8_t s_seen_mask = 0;
uint8_t s_drv_ok_mask = 0;    // DRV_STATUS read succeeded at least once
uint8_t s_drv_fail[kDriverCount] = {};  // consecutive failed DRV_STATUS reads

void initPrefix(uint8_t index) {
    Serial.print("tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.print(": init ");
}

bool configureDriver(uint8_t index) {
    tmc_init::Config cfg;
    cfg.run_ma = kDefaultRunMa;
    cfg.hold_ma = kDefaultHoldMa;
    cfg.spread_cycle = kMotionSpreadCycle;
    cfg.send_delay = kDefaultSendDelay;
    cfg.pwmconf = kDefaultPwmconf;
    cfg.tpowerdown = kDefaultTpowerdown;
    cfg.tcoolthrs = kDefaultTcoolthrs;
    cfg.sgthrs = kDefaultSgthrs;

    // SENDDELAY first so every verified write has the clean reply gap, then
    // GCONF disables IDLE (pdn_disable) and selects the mode. The sequence and
    // its failure result live in tmc_init and are host-tested.
    uart_line_high();
    const tmc_init::Result init =
        tmc_init::begin_axis(regOps(), driverAddress(index), cfg);
    uart_line_high();
    const bool ok = init.ready;

    const uint32_t slaveconf = (uint32_t)cfg.send_delay << 8;
    const uint32_t gconf = tmc_regs::initGconf(cfg.spread_cycle);
    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(cfg.run_ma, &vsense, &irun);
    const uint32_t ihold = tmc_regs::iholdFor(irun, cfg.run_ma, cfg.hold_ma);
    const uint32_t ihold_irun = tmc_regs::iholdIrunValue(irun, ihold);
    const uint32_t chopconf = init.chopconf;
    if (ok) {
        s_status[index].gconf = init.gconf;
        s_chopconf[index] = chopconf;
    }

    initPrefix(index);
    Serial.print("SENDDELAY=");
    Serial.print(cfg.send_delay);
    Serial.print(" SLAVECONF=0x");
    Serial.print(slaveconf, HEX);
    Serial.println(" (UART line high)");

    initPrefix(index);
    Serial.print("GCONF=0x");
    Serial.print(gconf, HEX);
    Serial.print(" external sense, pdn_disable=1, mstep_reg_select=1, ");
    Serial.print("spread_cycle=");
    Serial.print((int)cfg.spread_cycle);
    Serial.println(" written");

    initPrefix(index);
    Serial.print("CHOPCONF=0x");
    Serial.print(chopconf, HEX);
    Serial.print(" VSENSE=");
    Serial.print((int)vsense);
    Serial.print(" TOFF=");
    Serial.print(tmc_regs::kChopconfToff);
    Serial.print(" MRES=");
    Serial.print(1u << tmc_regs::kChopconfMres);
    Serial.println(" microsteps");

    initPrefix(index);
    Serial.print("IHOLD_IRUN=0x");
    Serial.print(ihold_irun, HEX);
    Serial.print(" run=");
    Serial.print(cfg.run_ma);
    Serial.print("mA hold=");
    Serial.print(cfg.hold_ma);
    Serial.print("mA IRUN=");
    Serial.print(irun);
    Serial.print(" IHOLD=");
    Serial.println(ihold);

    initPrefix(index);
    Serial.print("PWMCONF=0x");
    Serial.println(cfg.pwmconf, HEX);

    initPrefix(index);
    Serial.print("TPOWERDOWN=");
    Serial.println(cfg.tpowerdown);

    initPrefix(index);
    Serial.println("TPWMTHRS=0");

    initPrefix(index);
    Serial.print("TCOOLTHRS=0x");
    Serial.println(cfg.tcoolthrs, HEX);

    initPrefix(index);
    Serial.print("SGTHRS=");
    Serial.println(cfg.sgthrs);

    // DRV_STATUS is telemetry, not part of the enable safety check. A missing
    // motor supply can make this read fail; configuration is still valid and
    // the DIAG path retries later. valid_mask bit 3 stays clear until then.
    if (refreshDrvStatus(index)) {
        initPrefix(index);
        Serial.print("DRV_STATUS=0x");
        Serial.println(s_status[index].drv_status, HEX);
    } else {
        Serial.print("tmc");
        Serial.print(index);
        Serial.print("@");
        Serial.print(driverAddress(index));
        Serial.println(": DRV_STATUS read failed; telemetry bit stays clear");
    }

    s_status[index].vsense = vsense;
    s_status[index].irun = (uint8_t)irun;
    s_status[index].ihold = (uint8_t)ihold;
    s_config[index].sgthrs = kDefaultSgthrs;
    s_config[index].tcoolthrs = kDefaultTcoolthrs;
    s_status[index].sgthrs = kDefaultSgthrs;
    s_status[index].tcoolthrs = kDefaultTcoolthrs;
    s_status[index].ready = ok;
    s_status[index].online = true;
    uart_line_high();
    initPrefix(index);
    if (ok) {
        Serial.println("complete, UART line high");
    } else {
        Serial.println("write verification failed; axis stays disabled");
    }
    return ok;
}

// Drive one byte through SIO and sample the pad at every bit centre. This
// proves the pin function, output-enable and pad path, not the external wiring.
bool tx_pad_test(uint8_t value) {
    bo().gpio_set_sio(bo().ctx, uart_pin());
    bo().gpio_drive(bo().ctx, uart_pin(), false, true);

    const uint32_t save = bo().irq_save(bo().ctx);
    bo().gpio_drive(bo().ctx, uart_pin(), true, false);
    const uint16_t t0 = bo().cycles_now16(bo().ctx);
    bool ok = true;
    for (uint32_t bit = 0; bit < 10; ++bit) {
        bo().wait_until16(bo().ctx, 
            t0 + (uint16_t)((2u * bit + 1u) * s_bit_cycles / 2u));
        const int expected = (bit == 0) ? 0
                             : (bit == 9) ? 1
                                          : ((value >> (bit - 1u)) & 1u);
        if ((bo().gpio_read(bo().ctx, uart_pin()) ? 1 : 0) != expected) {
            ok = false;
        }
        if (bit < 9) {
            bo().wait_until16(bo().ctx, 
                t0 + (uint16_t)((bit + 1u) * s_bit_cycles));
            const int next =
                (bit + 1u == 9u) ? 1 : ((value >> bit) & 1u);
            bo().gpio_drive(bo().ctx, uart_pin(), true, next != 0);
        }
    }
    bo().wait_until16(bo().ctx, t0 + (uint16_t)(10u * s_bit_cycles));
    bo().gpio_drive(bo().ctx, uart_pin(), true, true);
    bo().irq_restore(bo().ctx, save);
    return ok;
}

// The edge is enabled in IO_BANK0, but no callback is registered and the
// NVIC is left alone: there is no ISR service. pollDiagLatched() reads the
// raw intr bits; the main loop and the bit-bang call it.
bool s_diag_irq_ready = false;

void attachDiagInterrupts() {
    if (s_diag_irq_ready) {
        return;
    }
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        bo().gpio_irq_enable_rise(bo().ctx, diag_pin((uint8_t)i), true);
    }
    s_diag_irq_ready = true;
}

}  // namespace

bool setIdleBits(uint32_t bits) {
    if (bits > 12u) {
        return false;
    }
    s_idle_bits = bits;
    return true;
}

uint32_t idleBits() {
    return s_idle_bits;
}

uint8_t sendDelay() {
    return s_send_delay;
}

bool setSampleCycles(uint32_t cycles) {
    // At 125 MHz: 60 cycles -> 240 cycles/bit -> ~521 kBaud (above the
    // TMC2209's rough 500 kbit/s limit); 250 -> ~156 kBaud. The lower bound
    // is a datasheet limit, not the loop budget; the bench finds the real
    // floor with timeuart + read.
    if (cycles < 60 || cycles > 250) {
        return false;
    }
    s_sample_cycles = cycles;
    s_bit_cycles = (uint16_t)(4u * s_sample_cycles);
    return true;
}

uint32_t sampleCycles() {
    return s_sample_cycles;
}

uint32_t uartBaud() {
    return s_bit_cycles == 0 ? 0 : bo().clock_hz(bo().ctx) / s_bit_cycles;
}

uint8_t begin() {
    // One-time timing setup: the bench sample is the 1 MHz tick in clk_sys
    // cycles (exact at an integer-MHz clock) and the bit is four of them, so
    // the default is 250 kBaud. The reader samples once per bit at the
    // centres; `sample <cycles>` keeps the historical 4x bench scale.
    s_sample_cycles = bo().clock_hz(bo().ctx) / 1000000u;
    s_bit_cycles = (uint16_t)(4u * s_sample_cycles);

    pin_init();
    attachDiagInterrupts();

    s_ready_mask = 0;
    s_seen_mask = 0;
    s_drv_ok_mask = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) s_drv_fail[i] = 0;

    Serial.print("tmc: init GPIO");
    Serial.print(uart_pin());
    Serial.print(" SIO output high, sample ");
    Serial.print(s_sample_cycles);
    Serial.print(" cyc, bit = ");
    Serial.print(bo().clock_hz(bo().ctx) / s_bit_cycles);
    Serial.print(" Baud, ");
    Serial.print(kDriverCount);
    Serial.println(" drivers");

    for (uint8_t i = 0; i < kDriverCount; ++i) {
        s_config[i] = Config{kDefaultRunMa, kDefaultHoldMa, kDefaultSgthrs,
                             kDefaultTcoolthrs};
        s_status[i] = DriverStatus{};
        s_chopconf[i] = 0;

        if (configureDriver(i)) {
            s_ready_mask |= (uint8_t)(1u << i);
            Serial.print("tmc");
            Serial.print(i);
            Serial.print("@");
            Serial.print(driverAddress(i));
            Serial.println(": ready");
        } else {
            Serial.print("tmc");
            Serial.print(i);
            Serial.print("@");
            Serial.print(driverAddress(i));
            Serial.println(": not configured, outputs stay disabled");
        }
    }
    Serial.print("tmc: init done ready=0x");
    Serial.print(s_ready_mask, HEX);
    Serial.print("/0x");
    Serial.println((1u << kDriverCount) - 1u, HEX);
    return s_ready_mask;
}

bool ready(uint8_t index) {
    return index < kDriverCount && s_status[index].ready;
}

const Config& config(uint8_t index) {
    static const Config empty = {};
    return index < kDriverCount ? s_config[index] : empty;
}

const DriverStatus& status(uint8_t index) {
    static const DriverStatus empty = {};
    return index < kDriverCount ? s_status[index] : empty;
}

const UartStats& uartStats(uint8_t index) {
    static const UartStats empty = {};
    return index < kDriverCount ? statsFor(driverAddress(index)) : empty;
}

bool checkIfcnt(uint8_t index) {
    if (index >= kDriverCount) {
        return false;
    }
    const uint8_t address = driverAddress(index);
    UartStats& stats = statsFor(address);
    uint32_t value = 0;
    if (!readAddressReg(address, kIfcnt, &value)) {
        return false;
    }
    const uint8_t now = (uint8_t)value;
    stats.ifcnt_checks++;
    if (!stats.ifcnt_valid) {
        stats.ifcnt_valid = true;
        stats.ifcnt_last = now;
        stats.writes_since_check = 0;
        return true;
    }
    // Only a smaller advance means a write we verified did not reach the
    // driver. A larger advance is a retried frame that landed twice; the
    // register already holds the value, so it is not a lost configuration.
    const uint8_t delta = (uint8_t)(now - stats.ifcnt_last);
    if (delta < stats.writes_since_check) {
        stats.ifcnt_mismatches++;
    }
    stats.ifcnt_last = now;
    stats.writes_since_check = 0;
    return true;
}

void printStats(uint8_t index) {
    if (index >= kDriverCount) {
        return;
    }
    const UartStats& s = uartStats(index);
    Serial.print("tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.print(": ready=");
    Serial.print(ready(index) ? 1 : 0);
    Serial.print(" rd_ok=");
    Serial.print(s.reads);
    Serial.print(" rd_att=");
    Serial.print(s.read_attempts);
    Serial.print(" rd_fail=");
    Serial.print(s.read_failures);
    Serial.print(" rd_nostart=");
    Serial.print(s.read_nostart);
    Serial.print(" rd_stoplow=");
    Serial.print(s.read_stoplow);
    Serial.print(" rd_diag=");
    Serial.print(s.read_diag);
    Serial.print(" rd_badframe=");
    Serial.print(s.read_badframe);
    Serial.print(" wr=");
    Serial.print(s.writes);
    Serial.print(" wr_ok=");
    Serial.print(s.write_verified);
    Serial.print(" wr_fail=");
    Serial.print(s.write_failures);
    Serial.print(" ifcnt=");
    if (s.ifcnt_valid) {
        Serial.print("0x");
        Serial.print(s.ifcnt_last, HEX);
    } else {
        Serial.print("--");
    }
    Serial.print(" checks=");
    Serial.print(s.ifcnt_checks);
    Serial.print(" mism=");
    Serial.print(s.ifcnt_mismatches);
    Serial.print(" pending=");
    Serial.println(s.writes_since_check);
}

void printStats() {
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        printStats(i);
    }
}

void clearDiagEvents() {
    pollDiagLatched();
    s_diag_events = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        s_status[i].diag_event = false;
    }
}

void clearDiag(uint8_t index) {
    if (index >= kDriverCount) {
        return;
    }
    pollDiagLatched();
    s_diag_events &= (uint8_t)~(1u << index);
    s_status[index].diag_event = false;
}

bool diagPending(uint8_t index) {
    if (index >= kDriverCount) {
        return false;
    }
    pollDiagLatched();
    return (s_diag_events & (uint8_t)(1u << index)) != 0;
}

bool takeDiag(uint8_t index) {
    if (index >= kDriverCount) {
        return false;
    }
    pollDiagLatched();
    const uint8_t bit = (uint8_t)(1u << index);
    if ((s_diag_events & bit) == 0) {
        return false;
    }
    s_diag_events &= (uint8_t)~bit;
    s_status[index].diag_event = true;
    return true;
}

bool diagSticky(uint8_t index) {
    return index < kDriverCount && s_status[index].diag_event;
}

uint8_t takeDiagEvents() {
    pollDiagLatched();
    const uint8_t events = s_diag_events;
    s_diag_events = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        if (events & (uint8_t)(1u << i)) {
            s_status[i].diag_event = true;
        }
    }
    return events;
}

bool setCurrents(uint8_t index, uint16_t run_ma, uint16_t hold_ma) {
    if (!ready(index) || run_ma == 0) {
        return false;
    }
    if (run_ma > kMaxRunMa) {
        run_ma = kMaxRunMa;
    }
    if (hold_ma > run_ma) {
        hold_ma = run_ma;
    }

    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(run_ma, &vsense, &irun);
    const uint32_t ihold = tmc_regs::iholdFor(irun, run_ma, hold_ma);
    const uint32_t ihold_irun = tmc_regs::iholdIrunValue(irun, ihold);

    uint32_t chopconf = s_chopconf[index];
    if (chopconf == 0 && !readDriverReg(index, kChopconf, &chopconf)) {
        return false;
    }
    chopconf = (chopconf & ~(1u << 17)) | ((uint32_t)vsense << 17);
    if (!writeDriverReg(index, kChopconf, chopconf) ||
        !writeDriverReg(index, kIholdIrun, ihold_irun)) {
        return false;
    }
    s_chopconf[index] = chopconf;
    // Best effort: the write is IFCNT-verified, and a CHOPCONF read is too
    // unreliable here to make it a hard failure.
    uint32_t chopconf_read = 0;
    if (readDriverReg(index, kChopconf, &chopconf_read) &&
        ((chopconf_read >> 17) & 1u) != (uint32_t)vsense) {
        return false;
    }

    s_config[index].run_ma = run_ma;
    s_config[index].hold_ma = hold_ma;
    s_status[index].irun = (uint8_t)irun;
    s_status[index].ihold = (uint8_t)ihold;
    s_status[index].vsense = vsense;
    return true;
}

bool setStallGuard(uint8_t index, uint8_t sgthrs) {
    if (!ready(index)) {
        return false;
    }
    if (!writeDriverReg(index, kSgthrs, sgthrs)) {
        return false;
    }
    s_config[index].sgthrs = sgthrs;
    s_status[index].sgthrs = sgthrs;
    return true;
}

bool setTcoolthrs(uint8_t index, uint32_t value) {
    if (!ready(index)) {
        return false;
    }
    value &= 0xFFFFFu;
    if (!writeDriverReg(index, kTcoolthrs, value)) {
        return false;
    }
    s_config[index].tcoolthrs = value;
    s_status[index].tcoolthrs = value;
    return true;
}

bool setMicrosteps(uint8_t index, uint16_t microsteps, bool interpolate) {
    if (!ready(index)) {
        return false;
    }
    const uint8_t mres = tmc_regs::mresFor(microsteps);
    if (mres == 0xFF) {
        return false;
    }
    uint32_t chopconf = s_chopconf[index];
    if (chopconf == 0 && !readDriverReg(index, kChopconf, &chopconf)) {
        return false;
    }
    chopconf = (chopconf & ~(0xFu << 24)) | ((uint32_t)mres << 24);
    chopconf = (chopconf & ~(1u << 28)) |
               ((interpolate ? 1u : 0u) << 28);
    if (!writeDriverReg(index, kChopconf, chopconf)) {
        return false;
    }
    s_chopconf[index] = chopconf;
    s_microsteps[index] = microsteps;
    return true;
}

uint16_t microsteps(uint8_t index) {
    return index < kDriverCount ? s_microsteps[index] : 16;
}

bool setChopper(uint8_t index, uint32_t chopconf) {
    if (!ready(index)) {
        return false;
    }
    // VSENSE belongs to the current setting; keep the raw experiment from
    // changing the current scale behind setCurrents().
    chopconf = (chopconf & ~(1u << 17)) |
               (s_status[index].vsense ? (1u << 17) : 0);
    if (!writeDriverReg(index, kChopconf, chopconf)) {
        return false;
    }
    s_chopconf[index] = chopconf;
    return true;
}

bool setPwmConf(uint8_t index, uint32_t pwmconf) {
    if (!ready(index)) {
        return false;
    }
    return writeDriverReg(index, kPwmconf, pwmconf);
}

bool setSpreadCycle(uint8_t index, bool enable) {
    if (!ready(index)) {
        return false;
    }
    const uint32_t gconf = tmc_regs::initGconf(enable);
    // GCONF is readable. IFCNT only proves that a frame landed; confirm the
    // chopper mode and the safety bits actually took, because a homing fault
    // that leaves the axis in StealthChop is not visible from IFCNT.
    uint32_t readback = 0;
    if (tmc_regs::write_gconf(regOps(), driverAddress(index), gconf,
                              &readback) != tmc_regs::ConfigResult::Ok) {
        return false;
    }
    s_status[index].gconf = readback;
    return true;
}

bool setSendDelay(uint8_t index, uint8_t delay) {
    if (!ready(index) || delay > 15) {
        return false;
    }
    // The verified write reads IFCNT back, and that reply obeys the new
    // SENDDELAY. Take the value first so the reply window covers it; restore
    // it if the write does not verify.
    const uint8_t prev = s_send_delay;
    s_send_delay = delay;
    const uint32_t value = (uint32_t)delay << 8;
    if (!writeDriverReg(index, kSlaveconf, value)) {
        s_send_delay = prev;
        return false;
    }
    return true;
}

bool writeRaw(uint8_t index, uint8_t reg, uint32_t value) {
    if (index >= kDriverCount) {
        return false;
    }
    return writeAddressReg(driverAddress(index), reg, value);
}

bool readRaw(uint8_t index, uint8_t reg, uint32_t* value) {
    if (index >= kDriverCount) {
        return false;
    }
    return readAddressReg(driverAddress(index), reg, value);
}

bool readRegister(uint8_t index, uint8_t address, uint32_t* value,
                  bool stop_on_diag) {
    if (index >= kDriverCount) {
        return false;
    }
    if (stop_on_diag) {
        s_diag_aborted = false;
        diag_latch::arm(s_diag_latch, (int8_t)index);
    }
    const bool ok = readDriverReg(index, address, value);
    if (stop_on_diag) {
        diag_latch::arm(s_diag_latch, -1);
        if (diag_latch::take(s_diag_latch)) {
            s_diag_events |= (uint8_t)(1u << index);
            s_diag_aborted = true;
        }
    }
    return ok;
}

bool takeDiagAborted() {
    const bool aborted = s_diag_aborted;
    s_diag_aborted = false;
    return aborted;
}

bool writeRegister(uint8_t index, uint8_t address, uint32_t value) {
    if (index >= kDriverCount) {
        return false;
    }
    // OTP is irreversible; VACTUAL would move the motor outside the step
    // generator; IHOLD_IRUN bypasses the current cap in setCurrents().
    if (address == kOtpProg || address == kVactual ||
        address == kIholdIrun) {
        return false;
    }
    if (address == kGconf) {
        // Keep external current sensing, the digital current scale and UART
        // control enabled.
        if ((value & ((1u << 0) | (1u << 1))) != 0) {
            return false;
        }
        if ((value & (1u << 6)) == 0) {
            return false;
        }
        // Microstep resolution must stay under register control; MS1/MS2 are
        // the UART address straps on this board.
        if ((value & (1u << 7)) == 0) {
            return false;
        }
    }
    if (address == kChopconf) {
        // VSENSE belongs to the current setting.
        value = (value & ~(1u << 17)) |
                (s_status[index].vsense ? (1u << 17) : 0);
    }
    return writeDriverReg(index, address, value);
}

void updateMotionFlags(uint8_t index);

// Bench monitor. Off by default: a UART read blocks the CPU for several ms,
// so this must never run implicitly on the motion loop. The DIAG path below
// stays the production event path.
uint8_t s_monitor_index = kDriverCount;
uint32_t s_monitor_until_ms = 0;
uint32_t s_monitor_next_ms = 0;
uint32_t s_monitor_interval_ms = 100;

void printMonitorLine(uint8_t index, uint32_t now_ms, uint32_t read_fail_delta,
                      uint32_t read_attempt_delta) {
    const DriverStatus& s = s_status[index];
    Serial.print("mon tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.print(" t=");
    Serial.print(now_ms);
    Serial.print(" fail=");
    Serial.print(read_fail_delta);
    Serial.print("/");
    Serial.print(read_attempt_delta);
    Serial.print(" sg=");
    Serial.print(s.sg_result);
    Serial.print("/");
    Serial.print((uint16_t)(2u * s.sgthrs));
    Serial.print(" cs=");
    Serial.print(s.cs_actual);
    Serial.print("/");
    Serial.print(s.irun);
    Serial.print(" pwm=");
    Serial.print(s.pwm_scale_sum);
    Serial.print("/");
    Serial.print(s.pwm_scale_auto);
    Serial.print(" auto=");
    Serial.print(s.pwm_ofs_auto);
    Serial.print("/");
    Serial.print(s.pwm_grad_auto);
    Serial.print(" tstep=");
    Serial.print(s.tstep);
    if (s.stall) {
        Serial.print(" STALL");
    }
    if (s.current_limited) {
        Serial.print(" CURRENT_LIMITED");
    }
    Serial.println();
}

bool startMonitor(uint8_t index, uint32_t duration_ms, uint32_t interval_ms) {
    if (index >= kDriverCount) {
        return false;
    }
    if (duration_ms == 0) {
        s_monitor_index = kDriverCount;
        Serial.println("monitor: stopped");
        return true;
    }
    if (!s_status[index].ready) {
        return false;
    }
    if (interval_ms < 20u) {
        interval_ms = 20u;
    } else if (interval_ms > 2000u) {
        interval_ms = 2000u;
    }
    s_monitor_index = index;
    s_monitor_interval_ms = interval_ms;
    s_monitor_until_ms = bo().now_ms(bo().ctx) + duration_ms;
    s_monitor_next_ms = bo().now_ms(bo().ctx);
    Serial.print("monitor: tmc");
    Serial.print(index);
    Serial.print(" for ");
    Serial.print(duration_ms);
    Serial.print(" ms every ");
    Serial.print(interval_ms);
    Serial.println(" ms");
    return true;
}

void poll(uint32_t now_ms) {
    // Production motion does no UART work: the bit-bang masks interrupts for
    // 1.5-1.9 ms and would delay the DIAG edge service. The only automatic
    // reader is the explicit bench monitor (`mon`); `refresh()`, `stats` and
    // `read` are on-demand requests.
    if (s_monitor_index >= kDriverCount) {
        return;
    }
    if ((int32_t)(now_ms - s_monitor_until_ms) >= 0) {
        s_monitor_index = kDriverCount;
        Serial.println("monitor: done");
    } else if ((int32_t)(now_ms - s_monitor_next_ms) >= 0) {
        s_monitor_next_ms = now_ms + s_monitor_interval_ms;
        // Report this refresh's read failures: refresh() keeps the last good
        // value on a failed read, so without the delta a monitor on a failing
        // wire still looks healthy.
        const UartStats& stats = uartStats(s_monitor_index);
        const uint32_t failures_before = stats.read_failures;
        const uint32_t attempts_before = stats.read_attempts;
        refresh(s_monitor_index);
        printMonitorLine(s_monitor_index, now_ms,
                         stats.read_failures - failures_before,
                         stats.read_attempts - attempts_before);
    }
}

bool stallArmed(uint8_t index) {
    if (index >= kDriverCount) {
        return false;
    }
    const DriverStatus& s = s_status[index];
    // Measured 2026-11-10: SGTHRS = 0 is not "off"; require a nonzero
    // threshold and the TCOOLTHRS velocity window (TPWMTHRS is 0).
    return tmc_regs::stallArmed(s.drv_status, s.sgthrs, s.tstep, s.tcoolthrs);
}

void updateMotionFlags(uint8_t index) {
    DriverStatus& s = s_status[index];
    const bool moving = (s.drv_status & (1u << 31)) == 0;
    const uint16_t threshold = (uint16_t)(2u * s.sgthrs);
    s.stall = stallArmed(index) && s.sg_result <= threshold;
    // CS_ACTUAL follows IHOLD/IRUN. A lower value while moving means the
    // driver is not delivering the set current; PWM_SCALE at 250+ means the
    // voltage-mode regulator has run out of headroom. Neither is a stall by
    // itself, but both explain lost torque at speed.
    s.current_limited =
        moving && ((s.cs_actual < s.irun) || (s.pwm_scale_sum >= 250));
}

uint8_t supplyLostMask() {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        const uint8_t bit = (uint8_t)(1u << i);
        if ((s_ready_mask & bit) == 0) continue;
        /* A missing VM makes DRV_STATUS unreadable on this port; uv_cp is
         * bit 1 of the register. Six *consecutive* failed polls (the
         * 250 ms round-robin) mean lost; one lost frame must not drop a
         * held ball. At >=3, a noisy UART during motor motion triggers
         * supply-loss edges every ~60 s (10 % fail rate ×3 ≃ 1/1 000 per
         * sample × 4 Hz ≃ every 6 min; with motion noise at 15 %,
         * 1/296 per sample → 1/min). Bump to 6: even at 15 %, P(>=6)
         * is 1/87 000 samples, once every ~6 h.
         */
        if (s_drv_fail[i] >= 6) {
            mask |= bit;
        } else if ((s_drv_ok_mask & bit) != 0 &&
                   (s_status[i].drv_status & (1u << 1)) != 0) {
            mask |= bit;
        }
    }
    return mask;
}

bool refreshDrvStatus(uint8_t index) {
    if (index >= kDriverCount) {
        return false;
    }
    uint32_t value = 0;
    if (!readDriverReg(index, kDrvStatus, &value)) {
        if (s_drv_fail[index] < 0xFFu) ++s_drv_fail[index];
        return false;
    }
    s_status[index].drv_status = value;
    s_status[index].cs_actual = (uint8_t)((value >> 16) & 0x1Fu);
    s_seen_mask |= (uint8_t)(1u << index);
    s_drv_ok_mask |= (uint8_t)(1u << index);
    s_drv_fail[index] = 0;
    return true;
}

void refresh(uint8_t index) {
    if (index >= kDriverCount) {
        return;
    }
    s_refresh_mask_us = 0;
    // Read registers independently: with the motor supply off, DRV_STATUS may
    // fail while the digital configuration registers still read back.
    uint32_t value = 0;
    bool any_ok = false;
    bool drv_ok = false;

    if (refreshDrvStatus(index)) {
        any_ok = true;
        drv_ok = true;
    }
    if (readDriverReg(index, kSgResult, &value)) {
        s_status[index].sg_result = (uint16_t)value;
        any_ok = true;
    }
    if (readDriverReg(index, kTstep, &value)) {
        s_status[index].tstep = value & 0xFFFFFu;
        any_ok = true;
    }
    // IHOLD_IRUN, SGTHRS and TCOOLTHRS are write-only on the TMC2209; their
    // values come from what setCurrents()/setStallGuard()/setTcoolthrs()
    // wrote. Only CHOPCONF (VSENSE) is readable here.
    if (readDriverReg(index, kChopconf, &value)) {
        s_status[index].vsense = ((value >> 17) & 1u) != 0;
        any_ok = true;
    }
    if (readDriverReg(index, kPwmScale, &value)) {
        s_status[index].pwm_scale_sum = (uint8_t)(value & 0xFFu);
        int32_t scale_auto = (int32_t)((value >> 16) & 0x1FFu);
        if (scale_auto & 0x100) {
            scale_auto -= 0x200;
        }
        s_status[index].pwm_scale_auto = (int16_t)scale_auto;
        any_ok = true;
    }
    if (readDriverReg(index, kPwmAuto, &value)) {
        s_status[index].pwm_ofs_auto = (uint8_t)(value & 0xFFu);
        s_status[index].pwm_grad_auto = (uint8_t)((value >> 16) & 0xFFu);
        any_ok = true;
    }
    s_status[index].online = any_ok;
    if (drv_ok) {
        updateMotionFlags(index);
    }
}

uint8_t otpwMask() {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        if ((s_ready_mask & (uint8_t)(1u << i)) &&
            (s_status[i].drv_status & (1u << 0))) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

uint8_t otMask() {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        if ((s_ready_mask & (uint8_t)(1u << i)) &&
            (s_status[i].drv_status & (1u << 1))) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

uint8_t driverFaultMask() {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < kDriverCount; ++i) {
        if ((s_ready_mask & (uint8_t)(1u << i)) == 0) continue;
        const uint32_t v = s_status[i].drv_status;
        // s2ga/s2gb (short to GND) and s2vsa/s2vsb (low-side short): the
        // bits that disable the power stage. Datasheet rev 1.09 §5.5.3.
        if ((v & ((1u << 2) | (1u << 3) | (1u << 4) | (1u << 5))) != 0) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

bool statusValid() {
    return s_ready_mask != 0 && (s_seen_mask & s_ready_mask) == s_ready_mask;
}

void selftest() {
    static uint8_t s_seq = 0;
    const uint8_t pattern = (uint8_t)(0xA5u ^ (uint8_t)(s_seq++ * 0x5Bu));

    const bool tx_ok = tx_pad_test(pattern);
    Serial.print("selftest: tx pad readback ");
    Serial.println(tx_ok ? "ok" : "FAILED");
    Serial.print("selftest: pin func=");
    Serial.print(bo().gpio_function(bo().ctx, uart_pin()));
    Serial.print(" dir=");
    Serial.print(bo().gpio_dir_out(bo().ctx, uart_pin()) ? "out" : "in");
    Serial.print(" pue=");
    Serial.print(bo().gpio_is_pulled_up(bo().ctx, uart_pin()) ? 1 : 0);
    Serial.print(" pde=");
    Serial.print(bo().gpio_is_pulled_down(bo().ctx, uart_pin()) ? 1 : 0);
    Serial.print(" idle=");
    Serial.println(bo().gpio_read(bo().ctx, uart_pin()) ? 1 : 0);
    if (tx_ok) {
        Serial.println("selftest: SIO TX path drives GPIO9; a remaining "
                       "reply failure is external (TMC/power/PDN)");
    }
}

void scanAddresses() {
    Serial.println("scan: GCONF read on addresses 0..3");
    for (uint8_t address = 0; address < 4; ++address) {
        uint32_t value = 0;
        Serial.print("  addr ");
        Serial.print(address);
        if (!readAddressReg(address, kGconf, &value)) {
            Serial.println(": no reply");
        } else {
            Serial.print(": GCONF=0x");
            Serial.println(value, HEX);
        }
    }
}

void bbProbe(uint8_t address) {
    uint8_t request[tmc_uart_bits::kReplyBytes];
    const uint32_t len =
        tmc_uart_bits::encode(address, kGconf, 0, false, request);

    Serial.print("bbprobe addr ");
    Serial.print(address);
    Serial.print(" tx");
    for (uint32_t i = 0; i < len; ++i) {
        Serial.print(" 0x");
        if (request[i] < 0x10) {
            Serial.print('0');
        }
        Serial.print(request[i], HEX);
    }
    Serial.println();

    bb_tx_read(request, len);

    Serial.print("bbprobe: ok=");
    Serial.print(s_reply_ok ? 1 : 0);
    Serial.print(" capture=");
    Serial.print(s_capture_elapsed_us);
    Serial.println("us");

    uint8_t reply[tmc_uart_bits::kReplyBytes];
    const bool got = bb_decode(reply) && reply[2] == kGconf;
    if (!got) {
        Serial.println("bbprobe: no reply");
        return;
    }

    Serial.print("bbprobe: rx");
    for (uint32_t i = 0; i < tmc_uart_bits::kReplyBytes; ++i) {
        Serial.print(" 0x");
        if (reply[i] < 0x10) {
            Serial.print('0');
        }
        Serial.print(reply[i], HEX);
    }
    Serial.println();

    const uint8_t expected =
        tmc_uart_bits::crc8(reply, tmc_uart_bits::kReplyBytes - 1);
    // bb_decode() already rejected a CRC mismatch above, so any reply that
    // reaches this line is valid; the recomputed and received bytes follow.
    Serial.print("bbprobe: crc ok");
    Serial.print(" (calc 0x");
    Serial.print(expected, HEX);
    Serial.print(" got 0x");
    Serial.print(reply[tmc_uart_bits::kReplyBytes - 1], HEX);
    Serial.println(")");
}

void bbProbeAll() {
    for (uint8_t address = 0; address < 4; ++address) {
        bbProbe(address);
    }
}

void sampleLine(uint32_t us) {
    constexpr uint32_t kLineMax = 512;   // 64 bytes of 1 us samples
    if (us == 0 || us > kLineMax) {
        us = kLineMax;
    }

    // Release the line with the internal pulls off, so the result reflects the
    // TMC and the external network rather than our own drive.
    const uint32_t save = bo().irq_save(bo().ctx);
    bo().gpio_drive(bo().ctx, uart_pin(), false, true);
    bo().gpio_pull_none(bo().ctx, uart_pin());
    uint8_t samples[kLineMax / 8u] = {};
    const uint16_t t0 = bo().cycles_now16(bo().ctx);
    for (uint32_t i = 0; i < us; ++i) {
        bo().wait_until16(bo().ctx, t0 + (uint16_t)(i * s_sample_cycles));
        if (bo().gpio_read(bo().ctx, uart_pin())) {
            samples[i >> 3] |= (uint8_t)(1u << (i & 7u));
        }
    }
    bo().gpio_drive(bo().ctx, uart_pin(), true, true);
    bo().gpio_pull_up(bo().ctx, uart_pin());
    bo().irq_restore(bo().ctx, save);

    uint32_t high = 0;
    uint32_t edges = 0;
    bool prev = tmc_uart_bits::level(samples, 0);
    for (uint32_t i = 0; i < us; ++i) {
        const bool current = tmc_uart_bits::level(samples, i);
        if (current) {
            ++high;
        }
        if (i > 0 && current != prev) {
            ++edges;
        }
        prev = current;
    }

    Serial.print("line: ");
    Serial.print(us);
    Serial.print("us first=");
    Serial.print(tmc_uart_bits::level(samples, 0) ? 1 : 0);
    Serial.print(" last=");
    Serial.print(tmc_uart_bits::level(samples, us - 1) ? 1 : 0);
    Serial.print(" high=");
    Serial.print(high);
    Serial.print("/");
    Serial.print(us);
    Serial.print(" edges=");
    Serial.print(edges);
    Serial.print(" idle=");
    Serial.println(tmc_uart_bits::level(samples, us - 1) ? "high" : "low");
}

void printHex32(uint32_t value) {
    char text[9];
    for (int i = 7; i >= 0; --i) {
        text[i] = "0123456789ABCDEF"[value & 0xFu];
        value >>= 4;
    }
    text[8] = '\0';
    Serial.print(text);
}

uint32_t expectedIholdIrun(uint8_t index) {
    const Config& c = s_config[index];
    bool vsense = false;
    uint32_t irun = 0;
    tmc_regs::currentScale(c.run_ma, &vsense, &irun);
    const uint32_t ihold = tmc_regs::iholdFor(irun, c.run_ma, c.hold_ma);
    return tmc_regs::iholdIrunValue(irun, ihold);
}

void printRegisterLine(const char* name, bool have, uint32_t value,
                       bool have_init, uint32_t init) {
    Serial.print("  ");
    Serial.print(name);
    for (size_t i = strlen(name); i < 12; ++i) {
        Serial.print(' ');
    }
    if (!have) {
        Serial.println("read FAILED");
        return;
    }
    Serial.print("0x");
    printHex32(value);
    if (have_init) {
        Serial.print("  init 0x");
        printHex32(init);
        if (value != init) {
            Serial.print("  MISMATCH");
        }
    }
    Serial.println();
}

void printWriteOnlyLine(const char* name, uint32_t value) {
    printRegisterLine(name, true, value, true, value);
}

uint16_t lastMaskUs() {
    return s_mask_us;
}

uint16_t lastRefreshMaskUs() {
    return (uint16_t)s_refresh_mask_us;
}

void timeUart(uint8_t index, uint16_t n) {
    if (index >= kDriverCount) {
        return;
    }
    if (n == 0) {
        n = 20;
    }
    UartStats& st = statsFor(driverAddress(index));
    const uint32_t ns0 = st.read_nostart;
    const uint32_t sl0 = st.read_stoplow;
    const uint32_t dg0 = st.read_diag;
    const uint32_t bf0 = st.read_badframe;
    uint32_t sg_min = 0xFFFFFFFFu;
    uint32_t sg_max = 0;
    uint32_t sg_sum = 0;
    uint32_t sm_min = 0xFFFFFFFFu;
    uint32_t sm_max = 0;
    uint32_t sm_sum = 0;
    uint16_t sg_ok = 0;
    for (uint16_t i = 0; i < n; ++i) {
        uint32_t value = 0;
        const uint32_t start = bo().us_now32(bo().ctx);
        const bool ok = readDriverReg(index, kSgResult, &value);
        const uint32_t dt = bo().us_now32(bo().ctx) - start;
        const uint16_t mask = lastMaskUs();
        if (dt < sg_min) {
            sg_min = dt;
        }
        if (dt > sg_max) {
            sg_max = dt;
        }
        sg_sum += dt;
        if (mask < sm_min) {
            sm_min = mask;
        }
        if (mask > sm_max) {
            sm_max = mask;
        }
        sm_sum += mask;
        if (ok) {
            sg_ok++;
        }
    }
    const uint32_t sg_ns = st.read_nostart - ns0;
    const uint32_t sg_sl = st.read_stoplow - sl0;
    const uint32_t sg_dg = st.read_diag - dg0;
    const uint32_t sg_bf = st.read_badframe - bf0;
    uint32_t rf_min = 0xFFFFFFFFu;
    uint32_t rf_max = 0;
    uint32_t rf_sum = 0;
    uint32_t rm_min = 0xFFFFFFFFu;
    uint32_t rm_max = 0;
    uint32_t rm_sum = 0;
    for (uint16_t i = 0; i < n; ++i) {
        const uint32_t start = bo().us_now32(bo().ctx);
        refresh(index);
        const uint32_t dt = bo().us_now32(bo().ctx) - start;
        const uint16_t mask = lastRefreshMaskUs();
        if (dt < rf_min) {
            rf_min = dt;
        }
        if (dt > rf_max) {
            rf_max = dt;
        }
        rf_sum += dt;
        if (mask < rm_min) {
            rm_min = mask;
        }
        if (mask > rm_max) {
            rm_max = mask;
        }
        rm_sum += mask;
    }
    Serial.print("timeuart tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.print(" sg_read_us min=");
    Serial.print(sg_min);
    Serial.print(" mean=");
    Serial.print(sg_sum / n);
    Serial.print(" max=");
    Serial.print(sg_max);
    Serial.print(" ok=");
    Serial.print(sg_ok);
    Serial.print("/");
    Serial.print(n);
    Serial.print(" nostart=");
    Serial.print(sg_ns);
    Serial.print(" stoplow=");
    Serial.print(sg_sl);
    Serial.print(" diag=");
    Serial.print(sg_dg);
    Serial.print(" badframe=");
    Serial.print(sg_bf);
    Serial.print(" lastfailbyte=");
    Serial.print(tmc_wire::fail_byte());
    Serial.print(" mask_us min=");
    Serial.print(sm_min);
    Serial.print(" mean=");
    Serial.print(sm_sum / n);
    Serial.print(" max=");
    Serial.print(sm_max);
    Serial.print(" refresh_us min=");
    Serial.print(rf_min);
    Serial.print(" mean=");
    Serial.print(rf_sum / n);
    Serial.print(" max=");
    Serial.print(rf_max);
    Serial.print(" refresh_mask_us min=");
    Serial.print(rm_min);
    Serial.print(" mean=");
    Serial.print(rm_sum / n);
    Serial.print(" max=");
    Serial.println(rm_max);
}

void printRegisters(uint8_t index) {
    if (index >= kDriverCount) {
        return;
    }

    // Readable registers, in address order. The value is what the driver
    // returns now; init is what the firmware wrote (or expects) at bring-up.
    struct Entry {
        uint8_t address;
        const char* name;
        bool has_init;
    };
    static const Entry kEntries[] = {
        {kGconf, "GCONF", true},
        {kGstat, "GSTAT", false},
        {kIfcnt, "IFCNT", false},
        {kOtpRead, "OTP_READ", false},
        {kIoin, "IOIN", false},
        {kFactoryConf, "FACTORY_CONF", false},
        {kTstep, "TSTEP", false},
        {kSgResult, "SG_RESULT", false},
        {kMsCnt, "MSCNT", false},
        {kMsCurAct, "MSCURACT", false},
        {kChopconf, "CHOPCONF", true},
        {kDrvStatus, "DRV_STATUS", false},
        {kPwmconf, "PWMCONF", true},
        {kPwmScale, "PWM_SCALE", false},
        {kPwmAuto, "PWM_AUTO", false},
    };

    Serial.print("tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.println(": register readback");
    Serial.println("  register    value       init");

    uint32_t drv_status = 0;
    bool have_drv_status = false;

    for (const Entry& entry : kEntries) {
        uint32_t value = 0;
        const bool ok = readDriverReg(index, entry.address, &value);

        uint32_t init = 0;
        bool has_init = entry.has_init;
        if (entry.address == kGconf) {
            init = tmc_regs::initGconf(kMotionSpreadCycle);
        } else if (entry.address == kChopconf) {
            init = tmc_regs::chopconfValue(s_status[index].vsense);
        } else if (entry.address == kPwmconf) {
            init = kDefaultPwmconf;
        }

        printRegisterLine(entry.name, ok, value, has_init, init);

        if (entry.address == kDrvStatus && ok) {
            drv_status = value;
            have_drv_status = true;
        }
    }

    if (have_drv_status) {
        Serial.print("  DRV flags: otpw=");
        Serial.print((drv_status & (1u << 0)) ? 1 : 0);
        Serial.print(" ot=");
        Serial.print((drv_status & (1u << 1)) ? 1 : 0);
        Serial.print(" s2g=");
        Serial.print(((drv_status & (1u << 2)) ||
                      (drv_status & (1u << 3)))
                         ? 1
                         : 0);
        Serial.print(" ola=");
        Serial.print((drv_status & (1u << 6)) ? 1 : 0);
        Serial.print(" olb=");
        Serial.print((drv_status & (1u << 7)) ? 1 : 0);
        Serial.print(" stst=");
        Serial.print((drv_status & (1u << 31)) ? 1 : 0);
        Serial.print(" stealth=");
        Serial.print((drv_status & (1u << 30)) ? 1 : 0);
        Serial.print(" cs=");
        Serial.println((drv_status >> 16) & 0x1F);
    }

    // Write-only registers cannot be read back; print the value the firmware
    // wrote (or the boot default) so the bench can still compare it.
    Serial.println("  write-only (firmware shadow):");
    printWriteOnlyLine("SLAVECONF", (uint32_t)kDefaultSendDelay << 8);
    const uint32_t ihold_irun = expectedIholdIrun(index);
    printWriteOnlyLine("IHOLD_IRUN", ihold_irun);
    Serial.print("    run_ma=");
    Serial.print(s_config[index].run_ma);
    Serial.print(" hold_ma=");
    Serial.print(s_config[index].hold_ma);
    Serial.print(" IRUN=");
    Serial.print((ihold_irun >> 8) & 0x1Fu);
    Serial.print(" IHOLD=");
    Serial.print(ihold_irun & 0x1Fu);
    Serial.print(" IHOLDDELAY=");
    Serial.println((ihold_irun >> 16) & 0xFu);
    printWriteOnlyLine("TPOWERDOWN", kDefaultTpowerdown);
    printWriteOnlyLine("TPWMTHRS", 0);
    printWriteOnlyLine("TCOOLTHRS", s_config[index].tcoolthrs);
    printWriteOnlyLine("SGTHRS", s_config[index].sgthrs);
    printWriteOnlyLine("VACTUAL", 0);
}

// ---------------------------------------------------------------------------
// DIAG path commission check (todo/15). IOIN (0x06) reports the driver's
// *input* pins, not its DIAG output, so the end-to-end check forces the
// StallGuard comparator instead: SGTHRS=255 trips DIAG for every possible
// SG_RESULT (max 255 <= 510), so the pin must read high; restoring the saved
// threshold must bring it back to the level SG_RESULT implies (the comparator
// trips at SG_RESULT <= 2*SGTHRS). Report-only: a failed check sets a bit in
// the mask below and prints; homing is not refused (that decision belongs to
// the integrator). One bench assumption is baked in: the comparator evaluates
// at standstill, so SG_RESULT holds and the pin follows it. A healthy board
// that fails the `forced` read here means the pin/wiring path, not the
// threshold; a failed `restored` read means the comparator does not follow
// SGTHRS and the whole StallGuard homing path is suspect.
// ---------------------------------------------------------------------------
uint8_t s_diag_path_fault = 0;

uint8_t diagPathFaultMask() { return s_diag_path_fault; }

bool diagPathCheck(uint8_t index) {
    if (index >= kDriverCount ||
        (s_ready_mask & (uint8_t)(1u << index)) == 0) {
        return true;  // not brought up: nothing to check
    }
    uint32_t ioin = 0;
    uint32_t sg = 0;
    const bool io_ok = readDriverReg(index, kIoin, &ioin);
    const bool sg_ok = readDriverReg(index, kSgResult, &sg);
    const uint8_t thr = s_config[index].sgthrs;
    const bool forced_write = setStallGuard(index, 255);
    const bool lvl_forced = bo().gpio_read(bo().ctx, diag_pin(index));
    const bool restore_write = setStallGuard(index, thr);
    const bool lvl_restored = bo().gpio_read(bo().ctx, diag_pin(index));
    const uint16_t sg10 = (uint16_t)(sg & 0x3FFu);
    const bool expect_restored = (sg10 <= (uint16_t)(2u * thr));
    const bool ok = io_ok && sg_ok && forced_write && restore_write &&
                    lvl_forced && (lvl_restored == expect_restored);
    Serial.print("tmc");
    Serial.print(index);
    Serial.print(": diag path ");
    Serial.println(ok ? "ok" : "FAILED");
    Serial.print("  ioin=0x");
    Serial.print((unsigned)ioin, HEX);
    Serial.print(" sg=");
    Serial.print((unsigned)(sg_ok ? sg10 : 0u));
    Serial.print(" thr=");
    Serial.print((unsigned)thr);
    Serial.print(" forced=");
    Serial.print(lvl_forced ? 1 : 0);
    Serial.print(" restored=");
    Serial.print(lvl_restored ? 1 : 0);
    Serial.print(" expect=");
    Serial.println(expect_restored ? 1 : 0);
    if (!ok) {
        Serial.print("  -> ");
        if (!io_ok || !sg_ok) Serial.print("register read failed; ");
        if (!forced_write || !restore_write) Serial.print("SGTHRS write failed; ");
        if (!lvl_forced) {
            Serial.print("DIAG did not assert at SGTHRS=255 (pin/wiring); ");
        }
        if (lvl_forced && lvl_restored != expect_restored) {
            Serial.print("DIAG did not follow the restored threshold; ");
        }
        Serial.println("check jumper/wiring and driver");
        s_diag_path_fault |= (uint8_t)(1u << index);
    }
    return ok;
}

void printDriver(uint8_t index) {
    if (index >= kDriverCount) {
        return;
    }
    const DriverStatus& s = s_status[index];
    const Config& c = s_config[index];

    Serial.print("tmc");
    Serial.print(index);
    Serial.print("@");
    Serial.print(driverAddress(index));
    Serial.print(s.ready ? " ready" : " NOT_READY");
    Serial.print(s.online ? " online" : " offline");
    Serial.print(" run_ma=");
    Serial.print(c.run_ma);
    Serial.print(" hold_ma=");
    Serial.print(c.hold_ma);
    Serial.print(" irun=");
    Serial.print(s.irun);
    Serial.print(" ihold=");
    Serial.print(s.ihold);
    Serial.print(" vsense=");
    Serial.print(s.vsense ? 1 : 0);
    Serial.print(" sgthrs=");
    Serial.print(s.sgthrs);
    Serial.print(" tcoolthrs=0x");
    Serial.print(s.tcoolthrs, HEX);
    Serial.print(" drv=0x");
    Serial.print(s.drv_status, HEX);
    Serial.print(" otpw=");
    Serial.print((s.drv_status & (1u << 0)) ? 1 : 0);
    Serial.print(" ot=");
    Serial.print((s.drv_status & (1u << 1)) ? 1 : 0);
    Serial.print(" s2g=");
    Serial.print(((s.drv_status & (1u << 2)) || (s.drv_status & (1u << 3))) ? 1 : 0);
    Serial.print(" ola=");
    Serial.print((s.drv_status & (1u << 6)) ? 1 : 0);
    Serial.print(" olb=");
    Serial.print((s.drv_status & (1u << 7)) ? 1 : 0);
    Serial.print(" stst=");
    Serial.print((s.drv_status & (1u << 31)) ? 1 : 0);
    Serial.print(" stealth=");
    Serial.print((s.drv_status & (1u << 30)) ? 1 : 0);
    Serial.print(" cs=");
    Serial.print(s.cs_actual);
    Serial.print("/");
    Serial.print(s.irun);
    Serial.print(" sg_result=");
    Serial.print(s.sg_result);
    Serial.print("/");
    Serial.print((uint16_t)(2u * s.sgthrs));
    Serial.print(" tstep=");
    Serial.print(s.tstep);
    Serial.print(" pwm=");
    Serial.print(s.pwm_scale_sum);
    Serial.print("/");
    Serial.print(s.pwm_scale_auto);
    Serial.print(" auto=");
    Serial.print(s.pwm_ofs_auto);
    Serial.print("/");
    Serial.print(s.pwm_grad_auto);
    if (s.stall) {
        Serial.print(" STALL");
    }
    if (s.current_limited) {
        Serial.print(" CURRENT_LIMITED");
    }
    if (s.diag_event) {
        Serial.print(" DIAG_EVENT");
    }
    Serial.print(" diag=");
    Serial.println(s.diag_event ? 1 : 0);
}

}  // namespace tmc2209
