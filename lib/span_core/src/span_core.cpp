#include "span_core.h"

namespace span_core {

namespace {

constexpr uint32_t kStepsPerTurn = 200u;   // full steps per motor turn
constexpr uint16_t kMaxTurns = 0xFFFFu;

uint32_t steps_per_turn(const Ops& ops, uint8_t axis) {
    const uint16_t micro = ops.microsteps(ops.ctx, axis);
    return kStepsPerTurn * (micro == 0 ? 1u : micro);
}

// Search cap for the double home: `max_turns` motor turns, clamped to the
// int32 search limit and never shorter than two turns.
int32_t travel_cap(uint32_t per_turn, uint16_t max_turns) {
    uint64_t cap = (uint64_t)max_turns * per_turn;
    if (cap > 2000000000ull) cap = 2000000000ull;
    int32_t steps = (int32_t)cap;
    if (steps < (int32_t)(2u * per_turn)) {
        steps = (int32_t)(2u * per_turn);
    }
    return steps;
}

void finish(Machine* m, const Ops& ops, uint8_t status) {
    ops.send_report(ops.ctx, m->axis, status,
                    (uint16_t)(m->turns_x100 > 0xFFFFu ? 0xFFFFu
                                                       : m->turns_x100),
                    m->accept_steps);
    m->state = State::Idle;
    m->axis = 0xFF;
}

void start_home(Machine* m, const Ops& ops, int8_t up_sign) {
    const uint32_t per_turn = steps_per_turn(ops, m->axis);
    const int32_t cap = travel_cap(per_turn, m->max_turns);
    if (!ops.homing_start(ops.ctx, m->axis, up_sign, cap)) {
        finish(m, ops, 1);
        return;
    }
    m->started_ms = ops.now_ms(ops.ctx);
    const HomingDefaults d = ops.homing_defaults(ops.ctx, m->axis);
    m->timeout_ms =
        (uint32_t)((uint64_t)cap * 1000u / d.speed_hz) + 30000u;
}

}  // namespace

bool start(Machine* m, const Ops& ops, uint8_t axis, uint16_t max_turns) {
    if (m->state != State::Idle || axis >= 4 || max_turns == 0) return false;
    if (ops.homing_faulted(ops.ctx)) ops.homing_cancel(ops.ctx);
    if (ops.homing_busy(ops.ctx)) return false;
    if (!ops.driver_ready(ops.ctx, axis) ||
        !ops.stepper_axis_valid(ops.ctx, axis) ||
        ops.stepper_running(ops.ctx, axis)) {
        return false;
    }
    const HomingDefaults d = ops.homing_defaults(ops.ctx, axis);
    if (d.backoff_steps <= d.pre_down_steps) {
        return false;
    }

    m->axis = axis;
    m->max_turns = max_turns;
    // The direction is arbitrary: the single top stop is reached from either
    // winding direction. The second home runs the opposite way.
    m->up_a = -1;
    m->up_b = 1;
    m->turns_x100 = 0;
    m->accept_steps = 0;
    m->state = State::HomeA;
    start_home(m, ops, m->up_a);
    return m->state != State::Idle;
}

void poll(Machine* m, const Ops& ops) {
    if (m->state == State::Idle) return;
    if (ops.homing_busy(ops.ctx)) return;

    if (ops.homing_faulted(ops.ctx)) {
        finish(m, ops, 1);
        return;
    }
    const uint32_t now = ops.now_ms(ops.ctx);
    if ((uint32_t)(now - m->started_ms) > m->timeout_ms) {
        ops.homing_cancel(ops.ctx);
        ops.stepper_stop(ops.ctx, m->axis);
        finish(m, ops, 1);
        return;
    }

    if (m->state == State::HomeA) {
        // First full excursion ended at the top. Approach it from the other
        // side so the second accept measures the complete run.
        m->state = State::HomeB;
        start_home(m, ops, m->up_b);
        return;
    }

    if (m->state == State::HomeB) {
        // The first home zeroed the stop, so the second home's commanded
        // position at accept is one full excursion from that zero.
        const int32_t n_steps = ops.homing_last_accept_position(ops.ctx);
        const int32_t excursion = n_steps < 0 ? -n_steps : n_steps;
        m->accept_steps = excursion;
        const uint32_t per_turn = steps_per_turn(ops, m->axis);
        if (excursion > 0) {
            m->turns_x100 = (uint32_t)(
                ((uint64_t)(uint32_t)excursion * 100u + per_turn / 2u) /
                per_turn);
        }
        if (m->turns_x100 == 0) {
            finish(m, ops, 1);
            return;
        }
        // Store the cap so a plain HOME from any direction covers the span.
        uint32_t turns = (m->turns_x100 + 99u) / 100u;
        if (turns > kMaxTurns) turns = kMaxTurns;
        ops.homing_set_span_turns(ops.ctx, m->axis, (uint16_t)turns);

        // The bottom is half the endstop-to-endstop excursion from the top.
        // Homing already backed off in the down direction.
        const int8_t down = (int8_t)-m->up_b;
        const HomingDefaults d = ops.homing_defaults(ops.ctx, m->axis);
        const int32_t backoff = d.backoff_steps;
        const int32_t half = excursion / 2;
        const int32_t steps = half > backoff ? (half - backoff) : 0;
        if (steps <= 0) {
            finish(m, ops, 0);
            return;
        }
        ops.stepper_set_speed(ops.ctx, m->axis, d.speed_hz);
        ops.stepper_set_accel(ops.ctx, m->axis, d.accel_hz2);
        if (!ops.stepper_move(ops.ctx, m->axis, down * steps)) {
            finish(m, ops, 1);
            return;
        }
        m->state = State::MoveBottom;
        m->started_ms = ops.now_ms(ops.ctx);
        m->timeout_ms =
            (uint32_t)((uint64_t)steps * 1000u / d.speed_hz) + 15000u;
        return;
    }

    // MoveBottom (Idle already returned above).
    if (!ops.stepper_running(ops.ctx, m->axis)) {
        finish(m, ops, 0);
    }
}

void cancel(Machine* m, const Ops& ops) {
    if (m->state == State::Idle) return;
    ops.homing_cancel(ops.ctx);
    ops.stepper_stop(ops.ctx, m->axis);
    finish(m, ops, 2);
}

bool busy(const Machine& m) {
    return m.state != State::Idle;
}

}  // namespace span_core
