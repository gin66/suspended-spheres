#include "span_measure.h"

#include "span_measure_bsp.h"

namespace span_measure {

uint32_t fast_speed_hz(int32_t steps_per_mm_q16, uint16_t fast_speed_mm_s) {
    uint32_t hz = (uint32_t)(((int64_t)fast_speed_mm_s * steps_per_mm_q16) /
                             65536LL);
    return hz < 1000u ? 1000u : hz;
}

uint32_t fast_accel_hz2(int32_t steps_per_mm_q16, uint16_t fast_accel_mm_s2) {
    uint32_t hz2 = (uint32_t)(((int64_t)fast_accel_mm_s2 * steps_per_mm_q16) /
                              65536LL);
    return hz2 < 1000u ? 1000u : hz2;
}

namespace {

enum class State : uint8_t {
    Idle,
    HomeA,      /* forward home to the top */
    HomeB,      /* opposite winding, full excursion to the top */
    FastDown,   /* fast drop to the bottom and standstill */
    FastUp,     /* fast rise to a short distance below the top */
    FinalHome,  /* forward home again for a defined position */
};

State s_state = State::Idle;
uint8_t s_axis = 0xFF;
uint16_t s_max_turns = 0;
int8_t s_up_a = -1;
int8_t s_up_b = 1;
uint32_t s_started_ms = 0;
uint32_t s_timeout_ms = 0;
uint32_t s_turns_x100 = 0;
int32_t s_accept_steps = 0;
int32_t s_half_steps = 0;
int32_t s_pre_down_steps = 0;
int8_t s_down = -1;

constexpr uint32_t kStepsPerTurn = 200u;
constexpr uint16_t kMaxTurns = 0xFFFFu;

uint32_t steps_per_turn(uint8_t axis) {
    const uint16_t micro = span_measure_bsp::ops().microsteps(axis);
    return kStepsPerTurn * (micro == 0 ? 1u : micro);
}

int32_t travel_cap(uint32_t per_turn, uint16_t max_turns) {
    uint64_t cap = (uint64_t)max_turns * per_turn;
    if (cap > 2000000000ull) cap = 2000000000ull;
    int32_t steps = (int32_t)cap;
    if (steps < (int32_t)(2u * per_turn)) {
        steps = (int32_t)(2u * per_turn);
    }
    return steps;
}

uint32_t put_uint(char* out, uint32_t value) {
    char tmp[10];
    uint32_t n = 0;
    do {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0);
    for (uint32_t i = 0; i < n; ++i) out[i] = tmp[n - 1u - i];
    return n;
}

uint32_t put_i32(char* out, int32_t value) {
    if (value < 0) {
        out[0] = '-';
        return 1u + put_uint(out + 1, (uint32_t)(-(int64_t)value));
    }
    return put_uint(out, (uint32_t)value);
}

uint32_t put_str(char* out, const char* text) {
    uint32_t n = 0;
    while (text[n] != '\0') {
        out[n] = text[n];
        ++n;
    }
    return n;
}

void finish(uint8_t status) {
    span_measure_bsp::ops().send_report(
        s_axis, status,
        (uint16_t)(s_turns_x100 > 0xFFFFu ? 0xFFFFu : s_turns_x100),
        s_accept_steps);
    s_state = State::Idle;
    s_axis = 0xFF;
}

void start_home(int8_t up_sign, bool reverse) {
    const uint32_t per_turn = steps_per_turn(s_axis);
    const int32_t cap = travel_cap(per_turn, s_max_turns);
    const span_measure_bsp::HomingDefaults d =
        span_measure_bsp::ops().homing_defaults(s_axis);
    /* Build the full homing configuration here, in shared code, so the host
     * test can assert that each span home includes the pre-down/Measure
     * phases. The BSP only maps it to hardware. */
    homing_core::Config cfg;
    cfg.up_sign = up_sign;
    cfg.speed_hz = d.speed_hz;
    cfg.accel_hz2 = d.accel_hz2;
    cfg.microsteps = d.microsteps;
    cfg.max_travel_steps = cap;
    cfg.backoff_steps = d.backoff_steps;
    cfg.pre_down_steps = d.pre_down_steps;
    cfg.pre_down_along_search = reverse;
    cfg.settle_ms = d.settle_ms;
    cfg.use_span_cap = false;
    if (!span_measure_bsp::ops().homing_start(s_axis, cfg)) {
        finish(1);
        return;
    }
    s_started_ms = span_measure_bsp::ops().now_ms();
    s_timeout_ms = (uint32_t)((uint64_t)cap * 1000u / d.speed_hz) + 30000u;
}

}  // namespace

uint32_t format_report(uint8_t axis, uint8_t status, uint16_t turns_x100,
                       int32_t accept_steps, char* out, uint32_t cap) {
    if (out == nullptr || cap == 0) return 0;
    char buf[64];
    uint32_t n = 0;
    n += put_str(buf + n, "span: axis ");
    n += put_uint(buf + n, axis);
    if (status == 0) {
        n += put_str(buf + n, " turns=");
        n += put_uint(buf + n, (uint32_t)(turns_x100 / 100u));
        buf[n++] = '.';
        n += put_uint(buf + n, (uint32_t)(turns_x100 % 100u));
        n += put_str(buf + n, " accept=");
        n += put_i32(buf + n, accept_steps);
    } else {
        n += put_str(buf + n, " failed");
    }
    if (n + 1u > cap) {
        out[0] = '\0';
        return 0;
    }
    for (uint32_t i = 0; i < n; ++i) out[i] = buf[i];
    out[n] = '\0';
    return n;
}

bool start(uint8_t axis, uint16_t max_turns) {
    if (s_state != State::Idle || axis >= 4 || max_turns == 0) return false;
    if (span_measure_bsp::ops().homing_faulted()) {
        span_measure_bsp::ops().homing_cancel();
    }
    if (span_measure_bsp::ops().homing_busy()) return false;
    if (!span_measure_bsp::ops().driver_ready(axis) ||
        !span_measure_bsp::ops().stepper_axis_valid(axis) ||
        span_measure_bsp::ops().stepper_running(axis)) {
        return false;
    }
    const span_measure_bsp::HomingDefaults d =
        span_measure_bsp::ops().homing_defaults(axis);
    if (d.backoff_steps <= d.pre_down_steps) {
        return false;
    }

    s_axis = axis;
    s_max_turns = max_turns;
    /* First home toward the top (mechanical sign), then the opposite
     * winding for the full excursion. Hard-coding -1/+1 only worked for the
     * axes whose up sign is -1. */
    s_up_a = d.up_sign == 0 ? -1 : d.up_sign;
    s_up_b = (int8_t)-s_up_a;
    s_turns_x100 = 0;
    s_accept_steps = 0;
    s_state = State::HomeA;
    start_home(s_up_a, false);
    return s_state != State::Idle;
}

void poll() {
    if (s_state == State::Idle) return;
    if (span_measure_bsp::ops().homing_busy()) return;

    if (span_measure_bsp::ops().homing_faulted()) {
        finish(1);
        return;
    }
    const uint32_t now = span_measure_bsp::ops().now_ms();
    if ((uint32_t)(now - s_started_ms) > s_timeout_ms) {
        span_measure_bsp::ops().homing_cancel();
        span_measure_bsp::ops().stepper_stop(s_axis);
        finish(1);
        return;
    }

    if (s_state == State::HomeA) {
        s_state = State::HomeB;
        start_home(s_up_b, true);
        return;
    }

    if (s_state == State::HomeB) {
        const int32_t n_steps =
            span_measure_bsp::ops().homing_last_accept_position();
        int32_t excursion = n_steps < 0 ? -n_steps : n_steps;
        /* HomeB pre-downs along the search (away from the top); the accept
         * travel is that much short of the full excursion. */
        const span_measure_bsp::HomingDefaults hb =
            span_measure_bsp::ops().homing_defaults(s_axis);
        if (excursion > 0) excursion += hb.pre_down_steps;
        s_accept_steps = excursion;
        const uint32_t per_turn = steps_per_turn(s_axis);
        if (excursion > 0) {
            s_turns_x100 = (uint32_t)(
                ((uint64_t)(uint32_t)excursion * 100u + per_turn / 2u) /
                per_turn);
        }
        if (s_turns_x100 == 0) {
            finish(1);
            return;
        }
        s_half_steps = excursion / 2;
        if (s_half_steps <= 0) {
            finish(1);
            return;
        }
        const span_measure_bsp::HomingDefaults d =
            span_measure_bsp::ops().homing_defaults(s_axis);
        const uint32_t fast_hz =
            fast_speed_hz(d.steps_per_mm_q16, d.fast_speed_mm_s);
        s_pre_down_steps = d.pre_down_steps;
        s_down = (int8_t)-s_up_b;
        span_measure_bsp::ops().stepper_set_speed(s_axis, fast_hz);
        span_measure_bsp::ops().stepper_set_accel(
            s_axis, fast_accel_hz2(d.steps_per_mm_q16, d.fast_accel_mm_s2));
        /* N is the measured endstop-to-endstop excursion, so N/2 is exactly
         * the bottom: no mechanical margin is needed. */
        if (!span_measure_bsp::ops().stepper_move(s_axis,
                                                  s_down * s_half_steps)) {
            finish(1);
            return;
        }
        s_state = State::FastDown;
        s_started_ms = span_measure_bsp::ops().now_ms();
        s_timeout_ms = (uint32_t)((uint64_t)s_half_steps * 1000u /
                                  fast_hz) + 15000u;
        return;
    }

    if (s_state == State::FastDown) {
        if (span_measure_bsp::ops().stepper_running(s_axis)) return;
        const span_measure_bsp::HomingDefaults d =
            span_measure_bsp::ops().homing_defaults(s_axis);
        const int32_t steps_up = s_half_steps - s_pre_down_steps;
        if (steps_up <= 0) {
            finish(1);
            return;
        }
        const uint32_t fast_hz =
            fast_speed_hz(d.steps_per_mm_q16, d.fast_speed_mm_s);
        span_measure_bsp::ops().stepper_set_speed(s_axis, fast_hz);
        span_measure_bsp::ops().stepper_set_accel(
            s_axis, fast_accel_hz2(d.steps_per_mm_q16, d.fast_accel_mm_s2));
        /* Continue in the same motor direction as the drop: past the bottom
         * turnaround it raises the load, and the final home then continues
         * forward. */
        if (!span_measure_bsp::ops().stepper_move(s_axis, s_down * steps_up)) {
            finish(1);
            return;
        }
        s_state = State::FastUp;
        s_started_ms = span_measure_bsp::ops().now_ms();
        s_timeout_ms =
            (uint32_t)((uint64_t)steps_up * 1000u / fast_hz) + 15000u;
        return;
    }

    if (s_state == State::FastUp) {
        if (span_measure_bsp::ops().stepper_running(s_axis)) return;
        const span_measure_bsp::HomingDefaults d =
            span_measure_bsp::ops().homing_defaults(s_axis);
        s_state = State::FinalHome;
        start_home(d.up_sign == 0 ? -1 : d.up_sign, false);
        return;
    }

    if (s_state == State::FinalHome) {
        if (span_measure_bsp::ops().homing_faulted()) {
            finish(1);
            return;
        }
        if (span_measure_bsp::ops().homing_busy()) return;
        uint32_t turns = (s_turns_x100 + 99u) / 100u;
        if (turns > kMaxTurns) turns = kMaxTurns;
        span_measure_bsp::ops().homing_set_span_turns(s_axis,
                                                      (uint16_t)turns);
        finish(0);
        return;
    }
}

void cancel() {
    if (s_state == State::Idle) return;
    span_measure_bsp::ops().homing_cancel();
    span_measure_bsp::ops().stepper_stop(s_axis);
    finish(2);
}

bool busy() {
    return s_state != State::Idle;
}

}  // namespace span_measure
