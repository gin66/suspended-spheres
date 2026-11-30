#include "uart_sim.h"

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
    return false;                          // 20 kOhm pull-down
}

void Line::rp_drive(bool enabled, bool level, uint32_t t) {
    update(t);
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
    line_.rp_drive(enabled, level, t_);
}

uint32_t Sim::reply_period_cycles() const {
    return (uint32_t)(((uint32_t)cfg_.bit_cycles * cfg_.reply_num) /
                      cfg_.reply_den);
}

uint32_t Sim::schedule_reply(uint32_t request_end, const uint8_t* bytes,
                             size_t nbytes) {
    const uint32_t start =
        request_end + (uint32_t)cfg_.send_delay_bits * cfg_.bit_cycles;
    // When IDLE is disabled the TMC takes the line high before the start bit.
    // With IDLE enabled it stays off the line until the start bit, so the
    // pull-down masks the edge.
    uint32_t takeover = start;
    if (!cfg_.idle_enabled && cfg_.high_lead_bits > 0) {
        const uint32_t lead = (uint32_t)cfg_.high_lead_bits * cfg_.bit_cycles;
        takeover = start > lead ? start - lead : request_end;
        push_event(takeover, true, true);
    }

    const uint32_t period = reply_period_cycles();
    uint32_t t = start;
    const size_t nbits = nbytes * 8u;
    for (size_t i = 0; i < nbits; ++i) {
        const size_t byte = i >> 3;
        if ((i & 7u) == 0) {
            push_event(t, true, false);        // start bit
            t += period;
        }
        push_event(t, true, bit_at(bytes, i));
        t += period;
        if ((i & 7u) == 7u) {
            push_event(t, true, true);         // stop bit
            t += period;
        }
    }
    const uint32_t release =
        t + (uint32_t)cfg_.postamble_bits * period;
    push_event(release, false, true);
    return takeover;
}

void Sim::configure_tmc(bool disable_idle, uint32_t send_delay_bits) {
    cfg_.idle_enabled = !disable_idle;
    cfg_.send_delay_bits = send_delay_bits;
    cfg_.high_lead_bits = disable_idle ? 2 : 0;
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
