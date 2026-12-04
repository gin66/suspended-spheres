/* test_fly_loop_frame.cpp — frame fan-out: order, no currentPosition, caller facts. */

#include "assert.h"
#include "fly_loop.h"
#include "fly_node.h"
#include "test_list.h"

namespace {

constexpr uint8_t RejectKind = 0xFF;  // sentinel for "not found"

uint8_t effect_at(const fly_loop::FrameEffects& e, uint8_t index) {
    if (index >= e.count) return RejectKind;
    return (uint8_t)e.effects[index].kind;
}

bool has_effect(const fly_loop::FrameEffects& e, fly_loop::FrameEffectKind kind) {
    for (uint8_t i = 0; i < e.count; ++i) {
        if (e.effects[i].kind == kind) return true;
    }
    return false;
}

uint8_t effect_mask(const fly_loop::FrameEffects& e, fly_loop::FrameEffectKind kind) {
    for (uint8_t i = 0; i < e.count; ++i) {
        if (e.effects[i].kind == kind) return e.effects[i].mask;
    }
    return 0xFF;
}

fly_node::AxisFacts steps_facts(int32_t current_steps, bool ready = true) {
    fly_node::AxisFacts f = {};
    f.driver_ready = ready;
    f.homed = true;
    f.steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    f.current_steps = current_steps;
    f.up_sign = 1;
    return f;
}

/* FR1: STOP and REIDENTIFY return plan_stop actions in order. */
static int test_stop_and_reidentify(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT];
    (void)facts;
    fly_loop::FrameFacts in = {};
    in.kind = fly_loop::FrameKind::Stop;
    in.axis_mask = 0x05;  /* axes 0 and 2 */
    const fly_loop::FrameEffects fx = fly_loop::frame_effects(in);
    ASSERT(fx.count == 5);
    ASSERT(effect_at(fx, 0) == (uint8_t)fly_loop::FrameEffectKind::CancelSpan);
    ASSERT(effect_at(fx, 1) == (uint8_t)fly_loop::FrameEffectKind::CancelHoming);
    ASSERT(effect_at(fx, 2) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fx, 3) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(effect_at(fx, 4) == (uint8_t)fly_loop::FrameEffectKind::StopAxes);
    ASSERT(effect_mask(fx, fly_loop::FrameEffectKind::StopAxes) == 0x05);
    ASSERT(fx.node_state_set);
    ASSERT(fx.node_state == MC_STATUS_IDLE);
    ASSERT(!fx.bootloader_pending);
    ASSERT(!fx.start_pending);

    /* Re-identify: same order, full mask, no disable. */
    in.kind = fly_loop::FrameKind::Reidentify;
    in.axis_mask = 0;  /* 0 means every axis */
    const fly_loop::FrameEffects fx2 = fly_loop::frame_effects(in);
    ASSERT(fx2.count == 5);
    ASSERT(effect_at(fx2, 0) == (uint8_t)fly_loop::FrameEffectKind::CancelSpan);
    ASSERT(effect_at(fx2, 4) == (uint8_t)fly_loop::FrameEffectKind::StopAxes);
    ASSERT(effect_mask(fx2, fly_loop::FrameEffectKind::StopAxes) == MC_AXIS_MASK_ALL);
    ASSERT(!has_effect(fx2, fly_loop::FrameEffectKind::EnableAxes));
    ASSERT(!has_effect(fx2, fly_loop::FrameEffectKind::DisableAxes));
    return 0;
}

/* FR2: MOTOR_DISABLE cancels homing, span, playback and sine, then disables
 * the mask (0 = every axis). MOTOR_ENABLE returns enable of the mask and no
 * cancel. */
static int test_motor_enable_disable(void) {
    fly_loop::FrameFacts disable = {};
    disable.kind = fly_loop::FrameKind::MotorDisable;
    disable.axis_mask = 0;  /* every axis */
    const fly_loop::FrameEffects fd = fly_loop::frame_effects(disable);
    ASSERT(fd.count == 5);
    ASSERT(effect_at(fd, 0) == (uint8_t)fly_loop::FrameEffectKind::CancelHoming);
    ASSERT(effect_at(fd, 1) == (uint8_t)fly_loop::FrameEffectKind::CancelSpan);
    ASSERT(effect_at(fd, 2) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fd, 3) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(effect_at(fd, 4) == (uint8_t)fly_loop::FrameEffectKind::DisableAxes);
    ASSERT(effect_mask(fd, fly_loop::FrameEffectKind::DisableAxes) == MC_AXIS_MASK_ALL);
    ASSERT(!fd.node_state_set);

    /* Partial mask stays partial. */
    disable.axis_mask = 0x0A;
    const fly_loop::FrameEffects fd2 = fly_loop::frame_effects(disable);
    ASSERT(effect_mask(fd2, fly_loop::FrameEffectKind::DisableAxes) == 0x0A);

    fly_loop::FrameFacts enable = {};
    enable.kind = fly_loop::FrameKind::MotorEnable;
    enable.axis_mask = 0x04;
    const fly_loop::FrameEffects fe = fly_loop::frame_effects(enable);
    ASSERT(fe.count == 1);
    ASSERT(effect_at(fe, 0) == (uint8_t)fly_loop::FrameEffectKind::EnableAxes);
    ASSERT(effect_mask(fe, fly_loop::FrameEffectKind::EnableAxes) == 0x04);
    return 0;
}

/* FR3: HOME stops playback and sine, then span start or homing start. HOMING
 * is set only when the caller-supplied start result is accepted. Reject and
 * span-start-failure both leave the state alone. */
static int test_home(void) {
    uint16_t microsteps[MC_AXIS_COUNT] = {16, 16, 16, 16};
    int32_t q16[MC_AXIS_COUNT] = {MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16,
                                  MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16};

    /* Normal home: span off, one axis. */
    fly_loop::FrameFacts in = {};
    in.kind = fly_loop::FrameKind::Home;
    in.home.axis_mask = 0x01;
    in.home.mode = MC_HOME_MODE_NORMAL;
    in.microsteps = &microsteps;
    in.steps_per_mm_q16 = &q16;
    const fly_loop::FrameEffects fx = fly_loop::frame_effects(in);
    ASSERT(effect_at(fx, 0) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fx, 1) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(effect_at(fx, 2) == (uint8_t)fly_loop::FrameEffectKind::StartHoming);
    ASSERT(fx.start_pending);
    ASSERT(fx.home.kind == fly_node::HomeKind::Normal);
    ASSERT(fly_loop::home_frame_state(true, MC_STATUS_IDLE) == MC_STATUS_HOMING);
    ASSERT(fly_loop::home_frame_state(false, MC_STATUS_IDLE) == MC_STATUS_IDLE);
    ASSERT(!fx.node_state_set);  /* state is caller's to set from start result */
    ASSERT(!fx.bootloader_pending);

    /* Span home: exactly one axis, mode span. */
    in.home.axis_mask = 0x08;
    in.home.mode = MC_HOME_MODE_SPAN;
    in.home.max_turns = 100;
    const fly_loop::FrameEffects fs = fly_loop::frame_effects(in);
    ASSERT(effect_at(fs, 2) == (uint8_t)fly_loop::FrameEffectKind::StartSpan);
    ASSERT(effect_mask(fs, fly_loop::FrameEffectKind::StartSpan) == 3);
    ASSERT(fs.home.kind == fly_node::HomeKind::Span);
    ASSERT(fs.home.span_turns == 100);
    ASSERT(fs.start_pending);

    /* Span start failure: no state change, same stops. */
    ASSERT(fly_loop::home_frame_state(false, MC_STATUS_IDLE) == MC_STATUS_IDLE);

    /* Reject: span on two axes. No start; stop playback/sine; state stays. */
    in.home.mode = MC_HOME_MODE_SPAN;
    in.home.axis_mask = 0x03;
    const fly_loop::FrameEffects reject = fly_loop::frame_effects(in);
    ASSERT(effect_at(reject, 0) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(reject, 1) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(reject.count == 2);
    ASSERT(!reject.start_pending);
    ASSERT(reject.home.kind == fly_node::HomeKind::Reject);
    ASSERT(!reject.node_state_set);
    ASSERT(!reject.bootloader_pending);
    return 0;
}

/* FR4: ENTER_BOOTLOADER cancels homing, stops playback and sine, and sets
 * the pending flag; nothing else is emitted. */
static int test_bootloader(void) {
    fly_loop::FrameFacts in = {};
    in.kind = fly_loop::FrameKind::Bootloader;
    const fly_loop::FrameEffects fx = fly_loop::frame_effects(in);
    ASSERT(fx.count == 3);
    ASSERT(effect_at(fx, 0) == (uint8_t)fly_loop::FrameEffectKind::CancelHoming);
    ASSERT(effect_at(fx, 1) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fx, 2) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(fx.bootloader_pending);
    ASSERT(!fx.start_pending);
    ASSERT(!fx.node_state_set);
    return 0;
}

/* FR5: jog and move-to return stop playback/sine and the plans, with
 * current_steps passed by the caller. A different current_steps yields a
 * different plan — the facts, not a hardware read, drive the numbers. */
static int test_jog_moveto(void) {
    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0] = steps_facts(0);
    facts[1] = steps_facts(5000);
    facts[2] = steps_facts(0);

    fly_loop::FrameFacts in = {};
    in.kind = fly_loop::FrameKind::Jog;
    in.jog_up = true;
    in.axis_mask = 0x02;  /* axis 1 only */
    in.distance_mm = 10;
    in.speed_mm_s = 20;
    in.axis_facts = facts;
    const fly_loop::FrameEffects fx = fly_loop::frame_effects(in);
    ASSERT(fx.count == 2);
    ASSERT(effect_at(fx, 0) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fx, 1) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(fx.plan_count == 1);
    ASSERT(fx.plans[0].axis == 1);
    ASSERT(fx.plans[0].steps > 0);  /* up */

    /* Same frame with axis-1 current_steps changed must produce the same
     * jog plan (jog ignores current position), while move-to must differ. */
    facts[1].current_steps = 9000;
    const fly_loop::FrameEffects fx2 = fly_loop::frame_effects(in);
    ASSERT(fx2.plan_count == 1);
    ASSERT(fx2.plans[0].steps == fx.plans[0].steps);

    fly_loop::FrameFacts move = {};
    move.kind = fly_loop::FrameKind::MoveTo;
    move.axis_mask = 0x02;
    move.distance_mm = 50;
    move.axis_facts = facts;
    const fly_loop::FrameEffects fm = fly_loop::frame_effects(move);
    ASSERT(fm.count == 2);
    ASSERT(effect_at(fm, 0) == (uint8_t)fly_loop::FrameEffectKind::StopPlayback);
    ASSERT(effect_at(fm, 1) == (uint8_t)fly_loop::FrameEffectKind::StopSine);
    ASSERT(fm.plan_count == 1);
    ASSERT(fm.plans[0].axis == 1);
    ASSERT(fm.node_state_set);
    ASSERT(fm.node_state == MC_STATUS_HOLDING);

    /* current_steps flows into the move-to plan through the facts. */
    facts[1].current_steps = 0;
    const fly_loop::FrameEffects fm2 = fly_loop::frame_effects(move);
    ASSERT(fm2.plan_count == 1);
    ASSERT(fm2.plans[0].steps != fm.plans[0].steps);
    return 0;
}

static int test_home_normal_config(void) {
    uint16_t microsteps[MC_AXIS_COUNT] = {16, 16, 16, 16};
    int32_t q16[MC_AXIS_COUNT] = {MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16,
                                  MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16};
    fly_loop::FrameFacts in = {};
    in.kind = fly_loop::FrameKind::Home;
    in.home.axis_mask = 0x01;
    in.home.mode = MC_HOME_MODE_NORMAL;
    in.home.max_turns = 3;
    in.home.backoff_mm = 5;
    in.home.direction = 2;
    in.microsteps = &microsteps;
    in.steps_per_mm_q16 = &q16;
    const fly_loop::FrameEffects fx = fly_loop::frame_effects(in);
    ASSERT(fx.start_pending);
    ASSERT(fx.home.kind == fly_node::HomeKind::Normal);
    ASSERT(fx.home.set_max_travel);
    ASSERT(fx.home.set_backoff);
    ASSERT(fx.home.up_sign == -1);
    return 0;
}

}  // namespace

static int reg_fr1 = add_test("FR1-STOP-REID", test_stop_and_reidentify);
static int reg_fr2 = add_test("FR2-MOTOR-ENABLE-DISABLE", test_motor_enable_disable);
static int reg_fr3 = add_test("FR3-HOME", test_home);
static int reg_fr4 = add_test("FR4-BOOTLOADER", test_bootloader);
static int reg_fr5 = add_test("FR5-JOG-MOVE-TO", test_jog_moveto);
static int reg_fr6 = add_test("FR6-HOME-CONFIG", test_home_normal_config);

/* FR7: a frame without caller facts falls back to the empty defaults, and an
 * unknown frame kind emits nothing. */
static int test_missing_facts_and_unknown_kind(void) {
    fly_loop::FrameFacts jog = {};
    jog.kind = fly_loop::FrameKind::Jog;
    jog.axis_mask = 0x01;
    jog.distance_mm = 10;
    jog.speed_mm_s = 20;
    const fly_loop::FrameEffects fj = fly_loop::frame_effects(jog);
    ASSERT(fj.plan_count == 0);  /* no ready/homed facts -> nothing to plan */

    fly_loop::FrameFacts move = {};
    move.kind = fly_loop::FrameKind::MoveTo;
    move.axis_mask = 0x01;
    move.distance_mm = 10;
    const fly_loop::FrameEffects fm = fly_loop::frame_effects(move);
    ASSERT(fm.plan_count == 0);

    fly_loop::FrameFacts home = {};
    home.kind = fly_loop::FrameKind::Home;
    home.home.axis_mask = 0x01;
    home.home.mode = MC_HOME_MODE_NORMAL;
    const fly_loop::FrameEffects fh = fly_loop::frame_effects(home);
    ASSERT(fh.count >= 2);  /* the stop playback/sine pair */

    fly_loop::FrameFacts unknown = {};
    unknown.kind = (fly_loop::FrameKind)0xEE;
    const fly_loop::FrameEffects fu = fly_loop::frame_effects(unknown);
    ASSERT(fu.count == 0);
    return 0;
}
static int reg_fr7 = add_test("FR7-MISSING-FACTS", test_missing_facts_and_unknown_kind);
