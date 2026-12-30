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
uint32_t s_started_ms = 0;
uint32_t s_timeout_ms = 0;
uint32_t s_turns_x100 = 0;
int32_t s_accept_steps = 0;
int32_t s_half_steps = 0;
int32_t s_pre_down_steps = 0;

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

void start_home(bool search_down, bool reverse) {
    const uint32_t per_turn = steps_per_turn(s_axis);
    const int32_t cap = travel_cap(per_turn, s_max_turns);
    const span_measure_bsp::HomingDefaults d =
        span_measure_bsp::ops().homing_defaults(s_axis);
    /* Build the full homing configuration here, in shared code, so the host
     * test can assert that each span home includes the pre-down/Measure
     * phases. The BSP only maps it to hardware. */
    homing_core::Config cfg;
    cfg.search_down = search_down;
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
    /* The first home searches toward the top. The second searches down,
     * the full excursion to the bottom turnaround, then back to the same
     * top stop. Position increases downward. */
    s_turns_x100 = 0;
    s_accept_steps = 0;
    s_state = State::HomeA;
    start_home(false, false);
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
        start_home(true, true);
        return;
    }

    if (s_state == State::HomeB) {
        const int32_t n_steps =
            span_measure_bsp::ops().homing_last_accept_position();
        const int32_t accept_steps = n_steps < 0 ? -n_steps : n_steps;
        /* The reverse home's search starts backoff below the top (the first
         * home's rest) and pre-downs pre_down along the search; its Measure
         * and Retract cancel. The accept travel is therefore N - backoff -
         * pre_down; add both back to recover the full excursion N. */
        const span_measure_bsp::HomingDefaults hb =
            span_measure_bsp::ops().homing_defaults(s_axis);
        int32_t excursion = accept_steps;
        if (excursion > 0) excursion += hb.pre_down_steps + hb.backoff_steps;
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
        /* The search itself is capped at the configured travel cap, so an
         * accept larger than that is not a measurement: a runaway double
         * home must fail here, not store a plausible-looking span. */
        if (accept_steps > travel_cap(per_turn, s_max_turns)) {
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
        /* After the reverse home the axis rests backoff below the top in the
         * wind-up wrap: the thread is rewound, so positive steps wind it up
         * and negative steps pay it out. The fast drop must pay out - from
         * backoff down to the bottom at N/2: N/2 - backoff steps. The bottom
         * turnaround flips the wrap and the fast rise continues in the same
         * direction, now winding up, to pre_down below the top: N/2 -
         * pre_down steps. The final home then searches up in the normal
         * wrap. Both moves are bounded by the measured stroke: no
         * full-speed phase commands more than N/2 steps, and the direction
         * is derived from the wrap the sequence deterministically leaves the
         * axis in. StallGuard cannot bound these moves: a stall at fast
         * speed leaves SG_RESULT high, so no sensed stop exists for them.
         * (Bench 2026-12-29: hard-coded positive fast moves wound up after
         * the reverse home and drove the ball into the top endstop.) */
        const int32_t steps_down = s_half_steps - d.backoff_steps;
        const int32_t steps_up = s_half_steps - s_pre_down_steps;
        if (steps_down <= 0 || steps_up <= 0) {
            finish(1);
            return;
        }
        span_measure_bsp::ops().stepper_set_speed(s_axis, fast_hz);
        span_measure_bsp::ops().stepper_set_accel(
            s_axis, fast_accel_hz2(d.steps_per_mm_q16, d.fast_accel_mm_s2));
        if (!span_measure_bsp::ops().stepper_move(s_axis, -steps_down)) {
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
         * turnaround it winds the thread back up and raises the load, and
         * the final home then continues in the normal wrap. */
        if (!span_measure_bsp::ops().stepper_move(s_axis, -steps_up)) {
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
        s_state = State::FinalHome;
        start_home(false, false);
        return;
    }

    uint32_t turns = (s_turns_x100 + 99u) / 100u;
    if (turns > kMaxTurns) turns = kMaxTurns;
    span_measure_bsp::ops().homing_set_span_turns(s_axis, (uint16_t)turns);
    finish(0);
    return;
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
