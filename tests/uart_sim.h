/* uart_sim.h - PC harness for the half-duplex TMC2209 UART.
 *
 * Models the three things the bit-bang exercises:
 *   - the 16-bit cycle deadline used by the firmware sampler,
 *   - the shared GPIO9 line with two push-pull drivers and a pull-down,
 *   - the TMC reply timing (SENDDELAY, a driven-high takeover, 8N1 bytes at
 *     a slightly slower reply bit rate, contiguous bytes, postamble).
 *
 * Collision detection is the point of the line model: a collision is counted
 * while one driver holds high and the other holds low. The byte reader below
 * shifts the eight data bits into a byte and samples the stop bit at 10 %,
 * leaving the rest of the stop bit for processing.
 *
 * Test-local hardware model only. It is not a second chip and not a BSP.
 * No Arduino, no Pico SDK.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace uart_sim {

// A collision (both drivers enabled with different levels) is a fatal test
// failure by default. Tests that deliberately probe the turnaround (the
// calibration sweep) opt out.
void set_collision_fatal(bool fatal);

constexpr uint32_t kFcpuHz = 133000000u;

// 250 kBaud on the 1 us / 133 cycle sample grid.
constexpr uint32_t kBit250k = 532u;

struct TmcConfig {
    uint32_t bit_cycles = kBit250k;   // request bit period (133 * 4)
    uint32_t send_delay_bits = 4;     // first start bit after the request
    uint32_t high_lead_bits = 2;      // 0 while IDLE is enabled
    uint32_t postamble_bits = 3;      // driven high after the last stop bit
    uint32_t reply_num = 97;          // reply bit = request bit * num/den
    uint32_t reply_den = 100;
    bool idle_enabled = true;         // first config must disable it
};

class Line {
public:
    void reset();
    // Account the collision interval up to `t` with the current drivers.
    void update(uint32_t t);
    bool read() const;                // resolved level at the current time
    void rp_drive(bool enabled, bool level, uint32_t t);
    void tmc_drive(bool enabled, bool level, uint32_t t);

    uint32_t collision_cycles() const { return collision_cycles_; }
    int collision_events() const { return collision_events_; }
    uint32_t last_collision_at() const { return last_collision_at_; }
    uint32_t now() const { return t_; }

private:
    struct Drive {
        bool enabled = false;
        bool level = true;
    };
    bool collides() const;

    uint32_t t_ = 0;
    Drive rp_;
    Drive tmc_;
    uint32_t collision_cycles_ = 0;
    int collision_events_ = 0;
    uint32_t last_collision_at_ = 0;
    bool was_colliding_ = false;
};

class Sim {
public:
    Sim();

    void reset(const TmcConfig& cfg = TmcConfig{});

    uint32_t now() const { return t_; }
    uint16_t now16() const { return (uint16_t)t_; }
    uint32_t late_count() const { return late_count_; }
    bool take_late();
    uint32_t late_last() const { return late_last_; }

    // Firmware wait: enter the spin only when the deadline is still ahead.
    // A deadline already passed records one late event and returns false.
    bool wait_until(uint16_t target);

    // Shared line.
    void rp_drive(bool enabled, bool level);   // RP2040 SIO
    bool read() const { return line_.read(); }
    Line& line() { return line_; }
    const Line& line() const { return line_; }

    // TMC reply. `schedule_reply` arms the reply relative to the request's
    // last stop bit and returns the cycle the TMC first drives high.
    uint32_t schedule_reply(uint32_t request_end, const uint8_t* bytes,
                            size_t nbytes);
    uint32_t reply_period_cycles() const;

    // First config: disable IDLE (pdn) and set SENDDELAY before any reply is
    // timed. With IDLE disabled the TMC takes the line high before the start
    // bit; the gap is the safe output-release window.
    void configure_tmc(bool disable_idle, uint32_t send_delay_bits);

    // Drive one request datagram (8N1 per byte, no inter-byte gap) and leave
    // the line driven high. Returns the cycle the last stop bit ends.
    uint32_t drive_request(const uint8_t* bytes, size_t nbytes,
                           uint32_t bit_cycles, uint32_t pre_idle_bits = 0);

    // Keep the line driven high for `hold_cycles` after `request_end`, then
    // release it to the input direction.
    void hold_then_release(uint32_t request_end, uint32_t hold_cycles);

    // Process TMC drive events up to `t` and advance the clock.
    void advance_to(uint32_t t);
    // Advance to the TMC's release: time keeps running after the code under
    // test returns, so a line conflict that starts on a later TMC bit is
    // still observed.
    void advance_to_tmc_idle();

private:
    struct Event {
        uint32_t t;
        bool enabled;
        bool level;
    };
    static constexpr int kMaxEvents = 96;

    void push_event(uint32_t t, bool enabled, bool level);
    void process_events(uint32_t t);
    void apply_events_until(uint32_t t);

    TmcConfig cfg_;
    Line line_;
    uint32_t t_ = 0;
    uint32_t late_count_ = 0;
    uint32_t late_last_ = 0;
    bool late_ = false;

    Event events_[kMaxEvents];
    int head_ = 0;
    int tail_ = 0;
};

}  // namespace uart_sim
