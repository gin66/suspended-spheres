#include "span_measure.h"

#include <Arduino.h>

#include "can_node.h"
#include "homing.h"
#include "motion_core.h"
#include "stepper_axes.h"
#include "tmc2209.h"

namespace span_measure {
namespace {

enum class State : uint8_t {
    Idle,
    HomeA,
    HomeB,
    MoveBottom,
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

constexpr uint32_t kStepsPerTurn = 200u;   /* full steps per motor turn */

uint32_t stepsPerTurn(uint8_t axis) {
    const uint16_t micro = tmc2209::microsteps(axis);
    return kStepsPerTurn * (micro == 0 ? 1u : micro);
}

homing::Config measureConfig(uint8_t axis, uint16_t max_turns,
                             int8_t up_sign) {
    homing::Config c = homing::defaults();
    c.use_span_cap = false;
    c.up_sign = up_sign;
    c.monitor_sg = true;
    const uint32_t per_turn = stepsPerTurn(axis);
    uint64_t cap = (uint64_t)max_turns * per_turn;
    if (cap > 2000000000ull) cap = 2000000000ull;   /* int32 search cap */
    c.max_travel_steps = (int32_t)cap;
    if (c.max_travel_steps < (int32_t)(2u * per_turn)) {
        c.max_travel_steps = (int32_t)(2u * per_turn);
    }
    return c;
}

void sendReport(uint8_t status) {
    const int board = can_node::assigned_board_id();
    if (board < 0) return;
    mc_span_report_t report = {};
    report.axis = s_axis;
    report.status = status;
    report.turns_x100 =
        (s_turns_x100 > 0xFFFFu) ? 0xFFFFu : (uint16_t)s_turns_x100;
    report.accept_steps = s_accept_steps;
    uint8_t payload[8];
    if (mc_pack_span_report(&report, payload) != 0) return;
    const int id = mc_id_make(board, MC_TYPE_SPAN_REPORT);
    if (id >= 0) can_node::send((uint16_t)id, payload, 8);
}

void finish(uint8_t status) {
    if (status == 0) {
        Serial.print("span: axis ");
        Serial.print(s_axis);
        Serial.print(" turns=");
        Serial.print((unsigned long)s_turns_x100 / 100ul);
        Serial.print(".");
        Serial.print((unsigned long)s_turns_x100 % 100ul);
        Serial.print(" accept=");
        Serial.println(s_accept_steps);
    } else {
        Serial.print("span: axis ");
        Serial.print(s_axis);
        Serial.println(" failed");
    }
    sendReport(status);
    s_state = State::Idle;
    s_axis = 0xFF;
}

void startHome(int8_t up_sign) {
    const homing::Config cfg = measureConfig(s_axis, s_max_turns, up_sign);
    if (!homing::start((uint8_t)(1u << s_axis), &cfg)) {
        finish(1);
        return;
    }
    s_started_ms = millis();
    s_timeout_ms = (uint32_t)((uint64_t)cfg.max_travel_steps * 1000u /
                              cfg.speed_hz) + 30000u;
}

}  // namespace

bool start(uint8_t axis, uint16_t max_turns) {
    if (s_state != State::Idle || axis >= 4 || max_turns == 0) return false;
    if (homing::faulted()) homing::cancel();
    if (homing::busy()) return false;
    if (!tmc2209::ready(axis) || stepper_axes::axis(axis) == nullptr ||
        stepper_axes::isRunning(axis)) {
        return false;
    }
    /* The reversed second home pre-retracts toward the stop by r; the backoff
     * b must clear it (b > r) or the pre-down presses into the stop. */
    if (homing::defaultBackoffSteps(axis) <=
        homing::defaultPreDownSteps(axis)) {
        Serial.println("span: backoff must exceed pre-down");
        return false;
    }
    s_axis = axis;
    s_max_turns = max_turns;
    /* The direction is arbitrary: the single top stop is reached from either
     * winding direction. The second home runs the opposite way. */
    s_up_a = -1;
    s_up_b = 1;
    s_turns_x100 = 0;
    s_accept_steps = 0;
    s_state = State::HomeA;
    startHome(s_up_a);
    return s_state != State::Idle;
}

void poll() {
    if (s_state == State::Idle) return;
    if (homing::busy()) return;

    if (homing::faulted()) {
        finish(1);
        return;
    }
    if ((uint32_t)(millis() - s_started_ms) > s_timeout_ms) {
        homing::cancel();
        if (s_axis < 4) stepper_axes::stop(s_axis);
        finish(1);
        return;
    }

    switch (s_state) {
    case State::HomeA:
        /* First full excursion ended at the top. Approach it from the other
         * side so the second accept measures the complete run. */
        s_state = State::HomeB;
        startHome(s_up_b);
        break;

    case State::HomeB: {
        /* The first home zeroed the stop. The second home's commanded
         * position at its accept is therefore one full excursion from that
         * zero, so it is N directly; the pre-down and backoff need no
         * correction. */
        const int32_t n_steps = homing::lastAcceptPositionSteps();
        const int32_t excursion = n_steps < 0 ? -n_steps : n_steps;
        s_accept_steps = excursion;
        const uint32_t per_turn = stepsPerTurn(s_axis);
        if (excursion > 0 && per_turn > 0) {
            s_turns_x100 = (uint32_t)(
                ((uint64_t)(uint32_t)excursion * 100u + per_turn / 2u) /
                per_turn);
        }
        if (s_turns_x100 == 0) {
            finish(1);
            break;
        }
        /* Store the cap so a plain HOME from any direction covers the span. */
        uint32_t turns = (s_turns_x100 + 99u) / 100u;
        if (turns > 0xFFFFu) turns = 0xFFFFu;
        homing::setSpanTurns(s_axis, (uint16_t)turns);

        /* The bottom is half the endstop-to-endstop excursion from the top.
         * Homing already backed off in the down direction, so only the rest
         * of the run is left. */
        const int8_t down = (int8_t)-s_up_b;
        const int32_t backoff = homing::defaultBackoffSteps(s_axis);
        const int32_t half = excursion / 2;
        const int32_t steps = half > backoff ? (half - backoff) : 0;
        if (steps <= 0) {
            finish(0);
            break;
        }
        stepper_axes::setSpeed(s_axis, homing::defaults().speed_hz);
        stepper_axes::setAcceleration(s_axis, homing::defaults().accel_hz2);
        if (!stepper_axes::move(s_axis, down * steps)) {
            finish(1);
            break;
        }
        s_state = State::MoveBottom;
        s_started_ms = millis();
        s_timeout_ms = (uint32_t)((uint64_t)steps * 1000u /
                                  homing::defaults().speed_hz) + 15000u;
        break;
    }

    case State::MoveBottom:
        if (stepper_axes::isRunning(s_axis)) break;
        finish(0);
        break;

    case State::Idle:
        break;
    }
}

void cancel() {
    if (s_state == State::Idle) return;
    if (s_axis < 4) {
        homing::cancel();
        stepper_axes::stop(s_axis);
    }
    /* Tell the panel the test ended, so the operator is not left watching a
     * stale "measuring" state. */
    finish(2);
}

bool busy() { return s_state != State::Idle; }

}  // namespace span_measure
