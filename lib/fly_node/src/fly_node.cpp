#include "fly_node.h"

#include <math.h>

namespace fly_node {

namespace {

constexpr int kMotionType = 0;   // mc_id_type() returns 0 for a motion id
constexpr int kSyncType = 2;
constexpr int kCommandType = 4;
constexpr int kHomeType = 5;

int32_t steps_per_mm_or_default(int32_t q16) {
    return q16 <= 0 ? MC_STEPS_PER_MM_Q16 : q16;
}

mc_axis_motion_t motion_for(const AxisFacts& f) {
    mc_axis_motion_t m = {};
    const int32_t q = steps_per_mm_or_default(f.steps_per_mm_q16);
    if (mc_derive_motion_from_q16(q, MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2, &m) != 0) {
        m.steps_per_mm_q16 = q;
        m.max_speed_steps_s = 0x7FFFFFFF;
        m.max_accel_steps_s2 = 0x7FFFFFFF;
        m.max_stroke_steps = 0;
    }
    return m;
}

/* FR-MOT-017: a command that moves more than one motor is refused when any
 * motor it would move has no stored range (span_steps == 0).  The one
 * exception is a manual command to a single motor, which runs as requested
 * under supervision.  Returns 0 when the masked command must be refused. */
bool multi_motor_range_ok(uint8_t mask, const AxisFacts facts[MC_AXIS_COUNT]) {
    if ((mask & (uint8_t)(mask - 1)) == 0) {
        return true;  // a single motor: the manual exception
    }
    for (uint8_t i = 0; i < MC_AXIS_COUNT; ++i) {
        if ((mask & (uint8_t)(1u << i)) == 0) continue;
        if (facts[i].span_steps <= 0) return false;
    }
    return true;
}

PanelMotionConfig s_panel_cfg;

}  // namespace

void set_panel_motion_config(const PanelMotionConfig& cfg) {
    s_panel_cfg = cfg;
}

const PanelMotionConfig& panel_motion_config(void) { return s_panel_cfg; }

Incoming classify(const FrameInput& in) {
    if (mc_id_valid(in.id) <= 0) {
        return Incoming::Ignore;
    }
    const int type = mc_id_type(in.id);

    if (type == kMotionType) {
        if (in.board < 0 || in.homing_busy ||
            in.node_state == MC_STATUS_FAULT ||
            in.node_state == MC_STATUS_WAIT_DRIVER) {
            return Incoming::Ignore;
        }
        if (!in.owns_motion_field) {
            return Incoming::Ignore;
        }
        return Incoming::Motion;
    }

    if (type == kSyncType) {
        if (in.homing_busy || in.node_state == MC_STATUS_FAULT ||
            in.node_state == MC_STATUS_WAIT_DRIVER) {
            return Incoming::Ignore;
        }
        return Incoming::Sync;
    }

    if (type == kCommandType) {
        if (in.board < 0 || mc_board_accepts_id(in.board, in.id) == 0) {
            return Incoming::Ignore;
        }
        return Incoming::Command;
    }

    if (type == kHomeType) {
        if (in.board < 0 || mc_board_accepts_id(in.board, in.id) == 0) {
            return Incoming::Ignore;
        }
        return Incoming::Home;
    }

    return Incoming::Ignore;
}

bool accept_command_action(uint8_t action, int field, int board,
                           bool homing_busy, uint8_t node_state) {
    if (action == MC_CMD_MOVE_TO) {
        if (field != board) {
            return false;
        }
    } else if (action == MC_CMD_ENTER_BOOTLOADER) {
        if (mc_command_field_ok(action, field) == 0 || field != board) {
            return false;
        }
    }
    if (action == MC_CMD_STOP || action == MC_CMD_MOTOR_ENABLE ||
        action == MC_CMD_MOTOR_DISABLE) {
        /* STOP and motor power are operational/recovery actions; permit the
         * broadcast field and do not gate them on homing. */
        return action == MC_CMD_STOP
                   ? true
                   : mc_command_field_ok(action, field) != 0;
    }
    if (homing_busy || node_state == MC_STATUS_HOMING) {
        return false;
    }
    if (node_state == MC_STATUS_FAULT ||
        node_state == MC_STATUS_WAIT_DRIVER) {
        /* Recovery paths only: a motion command must not run from a fault or
         * an unconfigured driver. Bootloader entry stays available. */
        return action == MC_CMD_ENTER_BOOTLOADER;
    }
    return true;
}

uint8_t plan_jog(bool up, uint8_t mask, uint16_t distance_mm,
                 uint16_t speed_mm_s, const AxisFacts facts[MC_AXIS_COUNT],
                 AxisPlan out[MC_AXIS_COUNT]) {
    if (mask == 0) {
        mask = MC_AXIS_MASK_ALL;
    }
    if (!multi_motor_range_ok(mask, facts)) {
        return 0;  // FR-MOT-017: multi-motor run, a motor has no range
    }
    if (distance_mm == 0) {
        distance_mm = s_panel_cfg.jog_distance_mm;
    }
    if (speed_mm_s == 0) {
        speed_mm_s = s_panel_cfg.jog_speed_mm_s;
    }
    const int64_t um = (int64_t)distance_mm * 1000;

    uint8_t n = 0;
    for (uint8_t i = 0; i < MC_AXIS_COUNT; ++i) {
        if ((mask & (uint8_t)(1u << i)) == 0) {
            continue;
        }
        if (!facts[i].driver_ready) {
            continue;
        }
        const int32_t q = steps_per_mm_or_default(facts[i].steps_per_mm_q16);
        int32_t steps = (int32_t)mc_um_to_steps_q16(um, q);
        if (steps <= 0) {
            steps = 1;
        }
        // Homed jogs keep kJogSafetyMarginMm short of an endstop. down is
        // the distance below the top stop. Top is 0; downward is positive.
        if (facts[i].homed) {
            const int64_t m_um = (int64_t)s_panel_cfg.jog_margin_mm * 1000LL;
            const int32_t margin = (int32_t)mc_um_to_steps_q16(m_um, q);
            const int32_t down = facts[i].current_steps;
            if (down < 0) {
                // Position above the top stop: reference not usable for a
                // margin, leave this jog unclamped.
            } else if (up) {
                const int32_t room = down - margin;
                if (room <= 0) {
                    continue; // already in the gap
                }
                if (steps > room) {
                    steps = room;
                }
            } else if (facts[i].span_steps > 0) {
                const int32_t room =
                    (facts[i].span_steps - margin) - down;
                if (room <= 0) {
                    continue; // already in the gap
                }
                if (steps > room) {
                    steps = room;
                }
            } else {
                // No span: lower endstop unknown, do not clamp.
            }
        }
        /* hz = speed_mm_s · steps_per_mm = speed_mm_s · q16 / 65536, rounded.
         * Speed is already per millimetre, so there is no µm factor and no
         * /1000 here (the inline copy once carried a spurious ×1000). */
        const mc_axis_motion_t lim = motion_for(facts[i]);
        uint32_t hz =
            (uint32_t)(((uint64_t)speed_mm_s * (uint64_t)q + 32768u) >> 16);
        if (hz > (uint32_t)lim.max_speed_steps_s)
            hz = (uint32_t)lim.max_speed_steps_s;
        if (hz < 32u) {
            hz = 32u;
        }
        uint32_t accel = lim.max_accel_steps_s2 > 0
                             ? (uint32_t)lim.max_accel_steps_s2 : 32u;
        if (accel < 32u) accel = 32u;
        out[n].axis = i;
        out[n].steps = up ? -steps : steps;
        out[n].speed_hz = hz;
        out[n].accel_hz2 = accel;
        ++n;
    }
    return n;
}

uint8_t plan_move_to(uint8_t mask, uint16_t target_mm,
                     const AxisFacts facts[MC_AXIS_COUNT],
                     AxisPlan out[MC_AXIS_COUNT]) {
    if (target_mm == 0 || target_mm > 4000) {
        return 0;
    }
    if (mask == 0) {
        mask = MC_AXIS_MASK_ALL;
    }
    if (!multi_motor_range_ok(mask, facts)) {
        return 0;  // FR-MOT-017: multi-motor run, a motor has no range
    }

    uint8_t n = 0;
    for (uint8_t i = 0; i < MC_AXIS_COUNT; ++i) {
        if ((mask & (uint8_t)(1u << i)) == 0) {
            continue;
        }
        if (!facts[i].homed) {
            continue;
        }
        const int32_t q = steps_per_mm_or_default(facts[i].steps_per_mm_q16);
        const mc_axis_motion_t lim = motion_for(facts[i]);
        int32_t span = facts[i].span_steps;
        if (span > 0 && lim.max_stroke_steps > 0 &&
            span > lim.max_stroke_steps)
            span = lim.max_stroke_steps;
        /* FR-MOT-017: with a stored range the manual move-to is held at the
         * motor's stroke; without one it runs as requested under
         * supervision.  The hold is the stroke, not a fault. */
        const int32_t delta = mc_move_to_delta_steps_span(
            facts[i].current_steps, (int32_t)target_mm * 1000, q, span);
        uint32_t speed_hz = 0;
        uint32_t accel_hz2 = 0;
        mc_transition_speed_accel(delta, s_panel_cfg.move_to_duration_ms,
                                  &speed_hz, &accel_hz2);
        if (speed_hz > (uint32_t)lim.max_speed_steps_s)
            speed_hz = (uint32_t)lim.max_speed_steps_s;
        if (accel_hz2 > (uint32_t)lim.max_accel_steps_s2)
            accel_hz2 = (uint32_t)lim.max_accel_steps_s2;
        out[n].axis = i;
        out[n].steps = delta;
        out[n].speed_hz = speed_hz;
        out[n].accel_hz2 = accel_hz2;
        ++n;
    }
    return n;
}

HomePlan plan_home(const mc_home_t& home,
                   const uint16_t microsteps[MC_AXIS_COUNT],
                   const int32_t steps_per_mm_q16[MC_AXIS_COUNT]) {
    HomePlan plan = {};
    plan.kind = HomeKind::Normal;

    if (home.mode == MC_HOME_MODE_SPAN) {
        int axes = 0;
        uint8_t axis = 0;
        for (uint8_t i = 0; i < MC_AXIS_COUNT; ++i) {
            if (home.axis_mask & (uint8_t)(1u << i)) {
                axis = i;
                ++axes;
            }
        }
        if (axes != 1) {
            plan.kind = HomeKind::Reject;
            return plan;
        }
        plan.kind = HomeKind::Span;
        plan.span_axis = axis;
        plan.span_turns = home.max_turns > 0 ? home.max_turns : 200;
        const uint16_t min_turns = mc_home_min_turns(
            steps_per_mm_or_default(steps_per_mm_q16[axis]),
            microsteps[axis]);
        if (plan.span_turns < min_turns) {
            plan.span_turns = min_turns;
        }
        return plan;
    }

    uint8_t first_axis = 0;
    while (first_axis < MC_AXIS_COUNT &&
           (home.axis_mask & (uint8_t)(1u << first_axis)) == 0) {
        ++first_axis;
    }
    if (first_axis >= MC_AXIS_COUNT) {
        return plan;
    }

    if (home.max_turns > 0) {
        const uint16_t micro = microsteps[first_axis];
        uint16_t turns = home.max_turns;
        const uint16_t min_turns = mc_home_min_turns(
            steps_per_mm_or_default(steps_per_mm_q16[first_axis]), micro);
        if (turns < min_turns) {
            turns = min_turns;
        }
        uint64_t cap = (uint64_t)(turns + 1u) * 200u *
                       (micro == 0 ? 1u : micro);
        if (cap > 2000000000ull) {
            cap = 2000000000ull;
        }
        plan.set_max_travel = true;
        plan.max_travel_steps = (int32_t)cap;
    }
    if (home.backoff_mm > 0) {
        const int32_t q = steps_per_mm_or_default(steps_per_mm_q16[first_axis]);
        const int32_t steps =
            (int32_t)((((int64_t)home.backoff_mm * 1000 * q) + 32768) >> 16);
        if (steps > 0) {
            plan.set_backoff = true;
            plan.backoff_steps = steps;
        }
    }
    return plan;
}

uint8_t derive_node_state(bool span_busy, bool homing_busy, bool homing_faulted,
                          uint32_t playback_faults, bool tmc_ready_all,
                          bool playback_active, uint8_t current) {
    if (span_busy || homing_busy) {
        return MC_STATUS_HOMING;
    }
    if (homing_faulted) {
        return MC_STATUS_FAULT;
    }
    if (playback_faults != 0) {
        return MC_STATUS_FAULT;
    }
    if (!tmc_ready_all) {
        return MC_STATUS_WAIT_DRIVER;
    }
    if (playback_active) {
        return MC_STATUS_PLAYING;
    }
    if (current == MC_STATUS_HOMING || current == MC_STATUS_PLAYING) {
        return MC_STATUS_IDLE;
    }
    return current;
}

int build_status(const StatusFacts& facts, mc_status_t* out) {
    if (out == nullptr) {
        return -1;
    }
    out->state = facts.state;
    out->fault_flags = facts.fault_flags;
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        out->following_error[i] = 0;
    }
    out->buffer_depth = facts.buffer_depth;
    out->last_seq = facts.last_seq;
    return 0;
}

int build_health(const HealthFacts& facts, mc_health_t* out) {
    if (out == nullptr) {
        return -1;
    }
    out->mcu_temp_c = facts.mcu_temp_c;
    out->otpw_mask = (uint8_t)(facts.otpw_mask & 0x0Fu);
    out->ot_mask = (uint8_t)(facts.ot_mask & 0x0Fu);
    out->diag_mask = (uint8_t)(facts.diag_mask & 0x0Fu);
    out->diag_suspect_mask = (uint8_t)(facts.diag_suspect_mask & 0x0Fu);
    out->ntc_t0_c = 0;
    out->ntc_bed_c = 0;
    out->valid_mask = (uint8_t)(MC_HEALTH_VALID_MCU |
                                (facts.driver_status_valid
                                     ? MC_HEALTH_VALID_DRV_STATUS
                                     : 0u));
    out->seq = facts.seq;
    out->homed_mask = (uint8_t)(facts.homed_mask & 0x0Fu);
    return 0;
}

void heartbeat_reset(Heartbeat* beat) {
    if (beat == nullptr) {
        return;
    }
    beat->board_id = -1;
    beat->next_ms = 0;
    beat->last_state = 0xFF;
}

bool heartbeat_status(Heartbeat* beat, int board_id, uint8_t state,
                      uint32_t now_ms) {
    if (beat == nullptr) {
        return false;
    }
    if (board_id != beat->board_id) {
        beat->board_id = board_id;
        beat->last_state = 0xFF;
        beat->next_ms = now_ms + (uint32_t)board_id * kBoardPhaseMs;
    }
    const bool due =
        state != beat->last_state ||
        (int32_t)(now_ms - beat->next_ms) >= 0;
    if (!due) {
        return false;
    }
    beat->last_state = state;
    beat->next_ms += kTelemetryPeriodMs;
    if ((int32_t)(now_ms - beat->next_ms) >= 0) {
        beat->next_ms = now_ms + kTelemetryPeriodMs;
    }
    return true;
}

bool heartbeat_health(Heartbeat* beat, int board_id, uint32_t now_ms) {
    if (beat == nullptr) {
        return false;
    }
    if (board_id != beat->board_id) {
        beat->board_id = board_id;
        beat->next_ms = now_ms + kHealthPhaseMs +
                        (uint32_t)board_id * kBoardPhaseMs;
    }
    if ((int32_t)(now_ms - beat->next_ms) < 0) {
        return false;
    }
    beat->next_ms += kTelemetryPeriodMs;
    if ((int32_t)(now_ms - beat->next_ms) >= 0) {
        beat->next_ms = now_ms + kTelemetryPeriodMs;
    }
    return true;
}

bool heartbeat_position(Heartbeat* beat, int board_id, uint32_t now_ms) {
    if (beat == nullptr) {
        return false;
    }
    if (board_id != beat->board_id) {
        beat->board_id = board_id;
        beat->next_ms = now_ms + kPositionPhaseMs +
                        (uint32_t)board_id * kBoardPhaseMs;
    }
    if ((int32_t)(now_ms - beat->next_ms) < 0) {
        return false;
    }
    beat->next_ms += kTelemetryPeriodMs;
    if ((int32_t)(now_ms - beat->next_ms) >= 0) {
        beat->next_ms = now_ms + kTelemetryPeriodMs;
    }
    return true;
}

StopPlan plan_stop(uint8_t axis_mask) {
    StopPlan plan;
    plan.actions[0] = StopAction::CancelSpan;
    plan.actions[1] = StopAction::CancelHoming;
    plan.actions[2] = StopAction::StopPlayback;
    plan.actions[3] = StopAction::StopSine;
    plan.actions[4] = StopAction::StopAxes;
    plan.count = 5;
    plan.axis_mask = axis_mask == 0 ? (uint8_t)MC_AXIS_MASK_ALL : axis_mask;
    plan.node_state = MC_STATUS_IDLE;
    return plan;
}

void apply_home_plan(const HomePlan& plan, homing_core::Config* config) {
    if (config == nullptr) {
        return;
    }
    if (plan.set_max_travel) {
        config->use_span_cap = false;
        config->max_travel_steps = plan.max_travel_steps;
    }
    if (plan.set_backoff) {
        config->backoff_steps = plan.backoff_steps;
    }
}

bool tmc_idle_retry_due(TmcRetry* retry, uint32_t now_ms, bool idle) {
    if (retry == nullptr || !idle) {
        return false;
    }
    if ((int32_t)(now_ms - retry->next_ms) < 0) {
        return false;
    }
    retry->next_ms = now_ms + kTmcIdleRetryMs;
    return true;
}

bool tmc_boot_retry(uint8_t attempt, uint8_t ready) {
    return attempt <= kTmcBootRetries && ready != kTmcAllAxes;
}

bool can_boot_timed_out(uint32_t start_ms, uint32_t now_ms) {
    return (uint32_t)(now_ms - start_ms) >= kCanBootWaitMs;
}

uint8_t boot_can_state(bool can_ready) {
    return can_ready ? MC_STATUS_IDLE : MC_STATUS_FAULT;
}

uint8_t boot_tmc_state(uint8_t tmc_ready) {
    return tmc_ready == kTmcAllAxes ? MC_STATUS_IDLE : MC_STATUS_WAIT_DRIVER;
}

int8_t round_temp_c(float celsius) {
    long rounded = (long)lroundf(celsius);
    if (rounded < -128) rounded = -128;
    if (rounded > 127) rounded = 127;
    return (int8_t)rounded;
}

}  // namespace fly_node
