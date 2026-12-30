#include "uart_sim.h"

#include "tmc_uart_bits.h"

#include <stdio.h>
#include <stdlib.h>

extern const char *g_current_test_name;

namespace uart_sim {

namespace {
bool g_collision_fatal = true;
}

void set_collision_fatal(bool fatal) {
    g_collision_fatal = fatal;
}

namespace {

bool bit_at(const uint8_t* bytes, size_t index) {
    return ((bytes[index >> 3] >> (index & 7u)) & 1u) != 0;
}

}  // namespace

// ---------------------------------------------------------------------------
// Line

void Line::reset() {
    t_ = 0;
    rp_ = Drive{};
    tmc_ = Drive{};
    collision_cycles_ = 0;
    collision_events_ = 0;
    last_collision_at_ = 0;
    was_colliding_ = false;
    release_high_cycles_ = 0;
    rp_release_until_ = 0;
}

bool Line::collides() const {
    return rp_.enabled && tmc_.enabled && rp_.level != tmc_.level;
}

void Line::update(uint32_t t) {
    if (t <= t_) {
        return;
    }
    const bool c = collides();
    if (c) {
        if (!was_colliding_) {
            ++collision_events_;
            last_collision_at_ = t_;
            if (g_collision_fatal) {
                fprintf(stderr, "uart_sim: COLLISION at cycle %u in test %s rp=%d/%d tmc=%d/%d\n", t_, g_current_test_name, (int)rp_.enabled, (int)rp_.level, (int)tmc_.enabled, (int)tmc_.level);
                abort();
            }
        }
        collision_cycles_ += t - t_;
    }
    was_colliding_ = c;
    t_ = t;
}

bool Line::read() const {
    if (rp_.enabled && tmc_.enabled) {
        return rp_.level && tmc_.level;   // contention resolves low
    }
    if (rp_.enabled) {
        return rp_.level;
    }
    if (tmc_.enabled) {
        return tmc_.level;
    }
    if (t_ < rp_release_until_) {
        return true;                       // pad capacitance still high
    }
    return false;                          // 20 kOhm pull-down
}

void Line::rp_drive(bool enabled, bool level, uint32_t t) {
    update(t);
    if (rp_.enabled && !enabled && rp_.level) {
        rp_release_until_ = t + release_high_cycles_;
    } else if (enabled) {
        rp_release_until_ = 0;
    }
    rp_.enabled = enabled;
    rp_.level = level;
}

void Line::tmc_drive(bool enabled, bool level, uint32_t t) {
    update(t);
    tmc_.enabled = enabled;
    tmc_.level = level;
}

// ---------------------------------------------------------------------------
// Sim

Sim::Sim() {
    reset();
}

void Sim::reset(const TmcConfig& cfg) {
    cfg_ = cfg;
    line_.reset();
    t_ = 0;
    late_count_ = 0;
    late_last_ = 0;
    late_ = false;
    head_ = 0;
    tail_ = 0;
    frame_active_ = false;
    frame_t0_ = 0;
    next_sample_ = 0;
    sample_index_ = 0;
    frame_byte_ = 0;
    frame_bit_ = 0;
    frame_value_ = 0;
    frame_write_ = false;
    silent_ = false;
    responder_ = false;
    corrupt_reply_ = false;
    bad_stop_byte_ = -1;
    force_reply_reg_ = false;
    reply_reg_ = 0;
    force_reply_sync_ = false;
    reply_sync_ = 0;
    for (int i = 0; i < 128; ++i) {
        ignore_write_[i] = false;
        force_read_[i] = false;
        force_value_[i] = 0;
        fail_read_[i] = false;
        for (int a = 0; a < 4; ++a) {
            regs_[a][i] = 0;
        }
    }
}

bool Sim::take_late() {
    const bool v = late_;
    late_ = false;
    return v;
}

void Sim::push_event(uint32_t t, bool enabled, bool level) {
    if (tail_ >= kMaxEvents) {
        return;
    }
    events_[tail_].t = t;
    events_[tail_].enabled = enabled;
    events_[tail_].level = level;
    ++tail_;
}

void Sim::apply_events_until(uint32_t t) {
    while (head_ < tail_ && events_[head_].t <= t) {
        const Event& e = events_[head_];
        line_.tmc_drive(e.enabled, e.level, e.t);
        ++head_;
    }
}

void Sim::advance_to_tmc_idle() {
    if (head_ < tail_) {
        advance_to(events_[tail_ - 1].t);
    }
}

void Sim::advance_to(uint32_t t) {
    if (t < t_) {
        return;
    }
    process_samples(t);
    apply_events_until(t);
    line_.update(t);
    t_ = t;
}

bool Sim::wait_until(uint16_t target) {
    if ((int16_t)(now16() - target) < 0) {
        const uint16_t delta = (uint16_t)(target - now16());
        advance_to(t_ + delta);
        return true;
    }
    late_ = true;
    ++late_count_;
    late_last_ = t_;
    return false;
}

void Sim::rp_drive(bool enabled, bool level) {
    if (responder_ && !frame_active_ && enabled && !level) {
        // Falling edge: a request start bit.
        frame_active_ = true;
        frame_t0_ = t_;
        next_sample_ = t_ + (uint32_t)(cfg_.bit_cycles >> 1);
        sample_index_ = 0;
        frame_byte_ = 0;
        frame_bit_ = 0;
        frame_value_ = 0;
        idle_run_ = 0;
    }
    line_.rp_drive(enabled, level, t_);
}

void Sim::process_samples(uint32_t t) {
    while (frame_active_ && (int32_t)(next_sample_ - t) <= 0) {
        sample_bit(line_.rp_level());
        next_sample_ += cfg_.bit_cycles;
    }
}

void Sim::sample_bit(bool level) {
    if (!frame_active_) return;
    // The TMC discards a partial datagram and resynchronises on an idle line.
    // A valid byte has at most 9 consecutive high samples (0xFF data + stop),
    // so a longer high run means the master aborted/stopped: drop the frame so
    // the next start bit begins a fresh datagram.
    if (level) {
        if (idle_run_ < 200) ++idle_run_;
    } else {
        idle_run_ = 0;
    }
    if (idle_run_ >= 12) {
        frame_active_ = false;
        return;
    }
    if (frame_bit_ == 0) {
        // start bit
        frame_value_ = 0;
    } else if (frame_bit_ <= 8) {
        if (level) frame_value_ |= (uint8_t)(1u << (frame_bit_ - 1));
    } else {
        // stop bit
        if (frame_byte_ < 8) frame_bytes_[frame_byte_] = frame_value_;
        ++frame_byte_;
        frame_bit_ = -1;
        if (frame_byte_ == 3) {
            frame_write_ = (frame_bytes_[2] & 0x80u) != 0;
        } else if (frame_byte_ == 4 && !frame_write_) {
            handle_request();
        } else if (frame_byte_ == 8) {
            handle_request();
        }
    }
    ++frame_bit_;
    ++sample_index_;
}

void Sim::handle_request() {
    frame_active_ = false;
    const uint8_t sync = frame_bytes_[0];
    const uint8_t address = frame_bytes_[1] & 0x03u;
    const uint8_t reg_byte = frame_bytes_[2];
    const bool write = (reg_byte & 0x80u) != 0;
    const uint8_t reg = reg_byte & 0x7Fu;
    if (sync != tmc_uart_bits::kSync) return;

    if (write) {
        const uint32_t value = ((uint32_t)frame_bytes_[3] << 24) |
                               ((uint32_t)frame_bytes_[4] << 16) |
                               ((uint32_t)frame_bytes_[5] << 8) |
                               frame_bytes_[6];
        if (!ignore_write_[reg]) {
            regs_[address][reg] = value;
            regs_[address][0x02] = (regs_[address][0x02] + 1u) & 0xFFu;
        }
        return;
    }

    if (silent_ || fail_read_[reg]) return;
    uint8_t reply[8];
    const uint32_t value =
        force_read_[reg] ? force_value_[reg] : regs_[address][reg];
    reply[0] = force_reply_sync_ ? reply_sync_ : tmc_uart_bits::kSync;
    reply[1] = tmc_uart_bits::kMasterAddress;
    reply[2] = force_reply_reg_ ? reply_reg_ : reg_byte;
    reply[3] = (uint8_t)(value >> 24);
    reply[4] = (uint8_t)(value >> 16);
    reply[5] = (uint8_t)(value >> 8);
    reply[6] = (uint8_t)value;
    reply[7] = tmc_uart_bits::crc8(reply, 7);
    if (corrupt_reply_) {
        reply[7] ^= 0xFFu;
    }
    const uint32_t request_end =
        frame_t0_ + 4u * 10u * cfg_.bit_cycles;
    schedule_reply(request_end, reply, 8);
}

void Sim::enable_tmc_responder(bool on) {
    responder_ = on;
    if (on) {
        configure_tmc(true, 24);
        frame_active_ = false;
    }
}

void Sim::tmc_set_silent(bool silent) { silent_ = silent; }

void Sim::tmc_ignore_write(uint8_t reg, bool on) {
    ignore_write_[reg & 0x7Fu] = on;
}

void Sim::tmc_force_read(uint8_t reg, uint32_t value) {
    force_read_[reg & 0x7Fu] = true;
    force_value_[reg & 0x7Fu] = value;
}

void Sim::tmc_clear_force_read(uint8_t reg) {
    force_read_[reg & 0x7Fu] = false;
}

void Sim::tmc_fail_read(uint8_t reg, bool on) {
    fail_read_[reg & 0x7Fu] = on;
}

void Sim::tmc_corrupt_reply(bool on) { corrupt_reply_ = on; }

void Sim::tmc_force_reply_reg(bool on, uint8_t reg) {
    force_reply_reg_ = on;
    reply_reg_ = reg & 0x7Fu;
}

void Sim::tmc_force_reply_sync(bool on, uint8_t sync) {
    force_reply_sync_ = on;
    reply_sync_ = sync;
}

void Sim::tmc_set_reg(uint8_t address, uint8_t reg, uint32_t value) {
    regs_[address & 0x03u][reg & 0x7Fu] = value;
}

uint32_t Sim::tmc_reg(uint8_t address, uint8_t reg) const {
    return regs_[address & 0x03u][reg & 0x7Fu];
}

uint32_t Sim::reply_period_cycles() const {
    return (uint32_t)(((uint32_t)cfg_.bit_cycles * cfg_.reply_num) /
                      cfg_.reply_den);
}

void Sim::corrupt_reply_stop(uint8_t byte_index) {
    bad_stop_byte_ = byte_index;
}

uint32_t Sim::schedule_reply(uint32_t request_end, const uint8_t* bytes,
                             size_t nbytes, uint32_t byte1_delay_bits) {
    const uint32_t start =
        request_end + (uint32_t)cfg_.send_delay_bits * cfg_.bit_cycles;
    // When IDLE is disabled the TMC takes the line high shortly after the
    // request and holds it high through SENDDELAY until the start bit (bench
    // measurement: takeover ~0.5 bit, start at (sd|1)*8 bits). With IDLE
    // enabled it stays off the line until the start bit, so the pull-down
    // masks the edge.
    uint32_t takeover = request_end;
    if (!cfg_.idle_enabled) {
        takeover = request_end +
                   (uint32_t)cfg_.takeover_bits * cfg_.bit_cycles;
        if (takeover > start) takeover = start;
        push_event(takeover, true, true);
    }

    const uint32_t period = reply_period_cycles();
    uint32_t t = start;
    const size_t nbits = nbytes * 8u;
    for (size_t i = 0; i < nbits; ++i) {
        const size_t byte = i >> 3;
        if ((i & 7u) == 0) {
            if (byte == 1 && byte1_delay_bits > 0) {
                t += byte1_delay_bits * period;
            }
            push_event(t, true, false);        // start bit
            t += period;
        }
        push_event(t, true, bit_at(bytes, i));
        t += period;
        if ((i & 7u) == 7u) {
            const bool stop = (int)(i >> 3) != bad_stop_byte_;
            push_event(t, true, stop);         // stop bit
            t += period;
        }
    }
    bad_stop_byte_ = -1;
    const uint32_t release =
        t + (uint32_t)cfg_.postamble_bits * period;
    push_event(release, false, true);
    return takeover;
}

void Sim::configure_tmc(bool disable_idle, uint32_t send_delay_bits) {
    cfg_.idle_enabled = !disable_idle;
    cfg_.send_delay_bits = send_delay_bits;
    cfg_.takeover_bits = disable_idle ? 1u : 0u;
}

uint32_t Sim::drive_request(const uint8_t* bytes, size_t nbytes,
                            uint32_t bit_cycles, uint32_t pre_idle_bits) {
    rp_drive(true, true);
    advance_to(t_ + (uint32_t)pre_idle_bits * bit_cycles);

    uint32_t t = t_;
    const size_t nbits = nbytes * 8u;
    for (size_t i = 0; i < nbits; ++i) {
        const size_t byte = i >> 3;
        if ((i & 7u) == 0) {
            rp_drive(true, false);             // start bit
            t += bit_cycles;
            advance_to(t);
        }
        rp_drive(true, bit_at(bytes, i));
        t += bit_cycles;
        advance_to(t);
        if ((i & 7u) == 7u) {
            rp_drive(true, true);              // stop bit
            t += bit_cycles;
            advance_to(t);
        }
    }
    return t;
}

void Sim::hold_then_release(uint32_t request_end, uint32_t hold_cycles) {
    advance_to(request_end + hold_cycles);
    rp_drive(false, true);
}

}  // namespace uart_sim
