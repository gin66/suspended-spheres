/* test_motion_limits.cpp — drum-derived motion limits and the smooth,
 * bounded tracking loop.  These exercise the production motion_core and
 * fly_node planners (no reimplemented conversion). */

#include "assert.h"
#include "motion_core.h"
#include "test_list.h"
#include "fly_node.h"

#include <stdlib.h>

static int64_t mlabs(int64_t v) { return v < 0 ? -v : v; }

/* ML1 — the drum is the input: steps/mm, max speed, max acceleration and
 * max stroke all follow from circumference, microsteps, the measured
 * step-rate cap and the configured linear envelope. */
static int test_ml1_drum_derivation(void) {
    mc_axis_motion_t a, b, c, f;

    /* 80 mm circumference, 1/16: 3200/80 = 40 steps/mm. */
    ASSERT(mc_derive_axis_motion(800, 16, 50000, 1300000, 1500000,
                                 &a) == 0);
    ASSERT(a.steps_per_mm_q16 == 40 * 65536);
    ASSERT(a.physical_speed_um_s == 1250000);   /* 50000 step/s / 40 */
    ASSERT(a.max_speed_um_s == 1250000);        /* min(v_max, physical) */
    ASSERT(a.max_speed_steps_s == 50000);
    ASSERT(a.max_accel_um_s2 == 1500000);
    ASSERT(a.max_accel_steps_s2 == 60000);      /* 1.5 m/s² × 40/mm */
    ASSERT(a.max_stroke_steps == 80000);        /* 2 m × 40/mm */

    /* 40 mm circumference: twice the steps/mm and stroke, half the
     * physical linear speed, twice the acceleration in steps/s². */
    ASSERT(mc_derive_axis_motion(400, 16, 50000, 1300000, 1500000,
                                 &b) == 0);
    ASSERT(b.steps_per_mm_q16 == 2 * a.steps_per_mm_q16);
    ASSERT(b.max_stroke_steps == 2 * a.max_stroke_steps);
    ASSERT(b.physical_speed_um_s * 2 == a.physical_speed_um_s);
    ASSERT(b.max_accel_steps_s2 == 2 * a.max_accel_steps_s2);

    /* Microstepping is part of the derivation: 32 µstep at 80 mm equals
     * 16 µstep at 40 mm. */
    ASSERT(mc_derive_axis_motion(800, 32, 50000, 1300000, 1500000,
                                 &c) == 0);
    ASSERT(c.steps_per_mm_q16 == b.steps_per_mm_q16);
    ASSERT(c.max_stroke_steps == b.max_stroke_steps);

    /* The configured linear v_max caps below a generous step-rate cap. */
    ASSERT(mc_derive_axis_motion(800, 16, 50000, 300000, 1500000,
                                 &c) == 0);
    ASSERT(c.max_speed_um_s == 300000);
    ASSERT(c.max_speed_steps_s == 12000);

    /* Circumference 0 is the explicit fallback, not a silent magic
     * limit; an out-of-range circumference is rejected. */
    ASSERT(mc_derive_axis_motion(0, 16, 0, 0, 0, &f) == 0);
    ASSERT(f.steps_per_mm_q16 == MC_STEPS_PER_MM_Q16);
    ASSERT(f.max_speed_um_s == MC_DEFAULT_V_MAX_UM_S);
    ASSERT(f.max_accel_um_s2 == MC_DEFAULT_A_MAX_UM_S2);
    ASSERT(mc_derive_axis_motion(100, 16, 0, 0, 0, &f) == -1);
    ASSERT(mc_derive_axis_motion(800, 16, 0, 0, 0, 0) == -1);
    return 0;
}

/* ML2 — applying a drum moves the calibration and all three limits
 * together; the existing planners read the axis limits. */
static int test_ml2_axis_limits_apply(void) {
    mc_core_reset();
    ASSERT(mc_set_axis_motion(0, 800, 16, 40000, 200000, 1000000) == 0);
    mc_axis_motion_t m;
    ASSERT(mc_axis_motion(0, &m) == 0);
    ASSERT(mc_axis_steps_per_mm_q16(0) == 40 * 65536);
    ASSERT(mc_axis_microsteps(0) == 16);
    ASSERT(m.max_speed_um_s == 200000);
    ASSERT(m.max_accel_um_s2 == 1000000);
    ASSERT(m.max_stroke_steps == 80000);
    ASSERT(mc_stop_decel_steps_s2(0) == 40000);   /* 1 m/s² × 40/mm */

    /* Transition duration follows the axis limits: 1.5 m at rest needs
     * 3·1.5/(2·0.2) = 11.25 s at the 200 mm/s cap. */
    int32_t d = 0;
    ASSERT(mc_transition_duration(200000, 0, 1700000, 0, &d) == 0);
    ASSERT(d == 11250000);

    /* A second drum change replaces the old limits; reset keeps them
     * (they are installation facts like the calibration). */
    ASSERT(mc_set_axis_motion(1, 400, 16, 40000, 300000, 1500000) == 0);
    ASSERT(mc_axis_motion(1, &m) == 0);
    ASSERT(m.max_speed_um_s == 300000);
    ASSERT(m.max_accel_steps_s2 == 120000);
    mc_core_reset();
    ASSERT(mc_axis_motion(1, &m) == 0);
    ASSERT(m.max_speed_um_s == 300000);

    /* Restore the firmware defaults for the remaining tests. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
    return 0;
}

/* ML3 — the homing search cap is derived from the calibration and
 * microsteps (worst-case unwind + wind over 6 m), with the documented
 * fallback when there is no calibration. */
static int test_ml3_homing_cap_derived(void) {
    ASSERT(mc_home_min_turns(MC_STEPS_PER_MM_Q16, 16) == 48);
    ASSERT(mc_home_min_turns(40 * 65536, 16) == 75);
    ASSERT(mc_home_min_turns(MC_STEPS_PER_MM_Q16, 0) == MC_HOME_MIN_TURNS);
    ASSERT(mc_home_min_turns(0, 16) == MC_HOME_MIN_TURNS);

    uint16_t micro[MC_AXIS_COUNT] = {};
    int32_t q16[MC_AXIS_COUNT] = {};
    micro[0] = 16;
    q16[0] = MC_STEPS_PER_MM_Q16;
    mc_home_t home = {};
    home.axis_mask = 0x01;
    home.max_turns = 10;
    fly_node::HomePlan p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.set_max_travel);
    ASSERT(p.max_travel_steps == (48 + 1) * 200 * 16);

    home.max_turns = 100;
    p = fly_node::plan_home(home, micro, q16);
    ASSERT(p.max_travel_steps == 101 * 200 * 16);
    return 0;
}

/* ML4 — the composite commanded motion (animation + correction) stays
 * inside the derived physical speed limit.  The 60 mm correction would
 * add ~22 mm/s to a 300 mm/s animation without the limiter (322.5 mm/s
 * measured); this fails on the unclamped tree. */
static int test_ml4_composite_speed_limit(void) {
    mc_core_reset();
    ASSERT(mc_axis_seed(0, 500000) == 0);
    const int64_t t0 = 1000000;
    mc_segment_t seg = {};
    seg.p0 = mc_um_to_code(560000);
    seg.v0 = mc_speed_encode(300000);
    int32_t d = 0;
    ASSERT(mc_correction_start(0, t0, -60000, 0, &d) == 0);
    ASSERT(mc_trajectory_push_managed(0, 0, t0, 4000000, &seg) == 0);

    int32_t max_v = 0;
    int32_t prev_step = mc_um_to_steps_axis(0, mc_eval(0, t0));
    int32_t prev_um = mc_steps_to_um_axis(0, prev_step);
    for (int64_t t = t0 + 2000; t <= t0 + d; t += 2000) {
        int16_t steps[4];
        uint16_t ticks = 0;
        ASSERT(mc_step_chunk(steps, &ticks, t, 2000) == 0);
        prev_step += steps[0];
        if (t % 20000 == 0) {
            const int32_t now_um = mc_steps_to_um_axis(0, prev_step);
            const int32_t v = (now_um - prev_um) * 50;  /* per 20 ms */
            if (v > max_v) max_v = v;
            prev_um = now_um;
        }
    }
    ASSERT(max_v <= MC_DEFAULT_V_MAX_UM_S + 20000);
    mc_core_reset();
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
    return 0;
}

/* ML5 — a reversal is acceleration-continuous: the axis comes up while the
 * animation goes down, and the correction starts/lands with zero
 * acceleration step (the old cubic jumped). */
static int test_ml5_smooth_reversal(void) {
    mc_core_reset();
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
    ASSERT(mc_axis_seed(0, 500000) == 0);
    const int64_t t0 = 1000000;
    const int64_t t1 = t0 + 30000;

    /* Axis coming up (negative speed). */
    mc_segment_t up = {};
    up.p0 = mc_um_to_code(500000);
    up.v0 = mc_speed_encode(-100000);
    ASSERT(mc_trajectory_push_managed(0, 0, t0, 30000, &up) == 0);

    /* Animation now plans the weight down: new frame at the same place
     * with +150 mm/s. */
    const int32_t p_now = mc_eval(0, t1);
    int32_t v_now = 0, a_now = 0;
    ASSERT(mc_axis_speed_um_s(0, t1, &v_now) == 0);
    ASSERT(mc_axis_accel_um_s2(0, t1, &a_now) == 0);
    mc_segment_t down = {};
    down.p0 = mc_um_to_code(p_now);
    down.v0 = mc_speed_encode(150000);
    const int32_t dp = p_now - mc_code_to_um(down.p0);
    const int32_t dv = v_now - mc_speed_decode(down.v0);
    const int32_t da = a_now - mc_segment_accel_um_s2(&down, 0);

    ASSERT(mc_trajectory_push_managed(0, 0, t1, 10000000, &down) == 0);
    int32_t d = 0;
    ASSERT(mc_correction_start_ex(0, t1, dp, dv, da, &d) == 0);
    ASSERT(d > 0);

    int32_t a_before = 0, a_after = 0, a_land_before = 0, a_land_after = 0;
    ASSERT(mc_axis_accel_um_s2(0, t1 - 1000, &a_before) == 0);
    ASSERT(mc_axis_accel_um_s2(0, t1 + 1000, &a_after) == 0);
    ASSERT(mlabs((int64_t)a_after - a_before) <= 20000);
    ASSERT(mc_axis_accel_um_s2(0, t1 + d - 1000, &a_land_before) == 0);
    ASSERT(mc_axis_accel_um_s2(0, t1 + d + 1000, &a_land_after) == 0);
    ASSERT(mlabs((int64_t)a_land_after - a_land_before) <= 20000);

    /* The whole reversal stays inside the configured acceleration and
     * speed envelope, with no stop-and-jump: velocity continuous. */
    mc_axis_motion_t m;
    ASSERT(mc_axis_motion(0, &m) == 0);
    int32_t prev_v = 0;
    int have = 0;
    for (int64_t t = t1 - 20000; t <= t1 + d + 20000; t += 1000) {
        int32_t v = 0, a = 0;
        ASSERT(mc_axis_speed_um_s(0, t, &v) == 0);
        ASSERT(mc_axis_accel_um_s2(0, t, &a) == 0);
        ASSERT(v >= -m.max_speed_um_s && v <= m.max_speed_um_s);
        ASSERT(a >= -9810000 && a <= m.max_accel_um_s2);
        if (have) ASSERT(mlabs((int64_t)v - prev_v) <= 5000);
        prev_v = v;
        have = 1;
    }
    mc_core_reset();
    return 0;
}

/* ML6 — panel motion-config frames pack/unpack and apply on the node
 * without changing the drum calibration. */
static int test_ml6_config_frames(void) {
    uint8_t buf[8];
    mc_motion_param_t m = {200, 400, 60000, 7};
    ASSERT(mc_pack_param_motion(&m, buf) == 0);
    mc_motion_param_t mo;
    ASSERT(mc_unpack_param_motion(buf, 8, &mo) == 0);
    ASSERT(mo.a_max_0p01m_s2 == 200 && mo.v_max_mm_s == 400 &&
           mo.max_steps_s == 60000 && mo.seq == 7);
    ASSERT(mc_unpack_param_motion(buf, 7, &mo) == -1);
    buf[0] = MC_PARAM_JOG;
    ASSERT(mc_unpack_param_motion(buf, 8, &mo) == -1);

    mc_home_a_t ha = {55, 12, 15, 3};
    ASSERT(mc_pack_param_home_a(&ha, buf) == 0);
    mc_home_a_t hao;
    ASSERT(mc_unpack_param_home_a(buf, 8, &hao) == 0);
    ASSERT(hao.pre_down_mm == 55 && hao.crawl_mm == 12 &&
           hao.crawl_speed_0p1mm_s == 15 && hao.seq == 3);

    mc_home_b_t hb = {45, 65, 4};
    ASSERT(mc_pack_param_home_b(&hb, buf) == 0);
    mc_home_b_t hbo;
    ASSERT(mc_unpack_param_home_b(buf, 8, &hbo) == 0);
    ASSERT(hbo.post_down_mm == 45 && hbo.pos0_mm == 65 && hbo.seq == 4);

    mc_jog_param_t j = {7, 25, 35, 1500};
    ASSERT(mc_pack_param_jog(&j, buf) == 0);
    mc_jog_param_t jo;
    ASSERT(mc_unpack_param_jog(buf, 8, &jo) == 0);
    ASSERT(jo.jog_margin_mm == 7 && jo.jog_distance_mm == 25 &&
           jo.jog_speed_mm_s == 35 && jo.move_to_duration_ms == 1500);

    /* Applying the MOTION frame keeps the drum's steps/mm. */
    mc_core_reset();
    ASSERT(mc_set_axis_motion(1, 800, 16, MC_DEFAULT_MAX_STEPS_S,
                              MC_DEFAULT_V_MAX_UM_S,
                              MC_DEFAULT_A_MAX_UM_S2) == 0);
    ASSERT(mc_set_axis_motion_limits(1, mo.max_steps_s,
                                     (int32_t)mo.v_max_mm_s * 1000,
                                     (int32_t)mo.a_max_0p01m_s2 * 10000) == 0);
    mc_axis_motion_t mm;
    ASSERT(mc_axis_motion(1, &mm) == 0);
    ASSERT(mm.steps_per_mm_q16 == 40 * 65536);
    ASSERT(mm.max_speed_um_s == 400000);
    ASSERT(mm.max_accel_um_s2 == 2000000);
    ASSERT(mc_set_axis_motion_limits(-1, 50000, 300000, 1500000) == -1);
    ASSERT(mc_set_axis_motion_limits(0, 0, 300000, 1500000) == -1);
    for (int i = 0; i < MC_AXIS_COUNT; ++i)
        ASSERT(mc_set_axis_motion(i, 0, MC_DEFAULT_MICROSTEPS,
                                  MC_DEFAULT_MAX_STEPS_S,
                                  MC_DEFAULT_V_MAX_UM_S,
                                  MC_DEFAULT_A_MAX_UM_S2) == 0);
    return 0;
}

/* ML7 — the panel's JOG frame changes the jog and move-to planners; the
 * compile-time values are the explicit fallback only. */
static int test_ml7_jog_config(void) {
    fly_node::PanelMotionConfig defaults = fly_node::panel_motion_config();
    fly_node::PanelMotionConfig c;
    c.jog_margin_mm = 12;
    c.jog_distance_mm = 30;
    c.jog_speed_mm_s = 40;
    c.move_to_duration_ms = 1000;
    fly_node::set_panel_motion_config(c);

    fly_node::AxisFacts facts[MC_AXIS_COUNT] = {};
    facts[0].driver_ready = true;
    facts[0].homed = true;
    facts[0].steps_per_mm_q16 = MC_STEPS_PER_MM_Q16;
    facts[0].span_steps = 50000;
    facts[0].current_steps = 20000;
    fly_node::AxisPlan plans[MC_AXIS_COUNT];
    ASSERT(fly_node::plan_jog(false, 0x01, 0, 0, facts, plans) == 1);
    /* 30 mm default distance, 40 mm/s speed. */
    ASSERT(plans[0].steps ==
           mc_um_to_steps_q16(30000, MC_STEPS_PER_MM_Q16));
    ASSERT(plans[0].speed_hz == (uint32_t)(((uint64_t)40 *
                                           MC_STEPS_PER_MM_Q16 + 32768) >> 16));
    ASSERT(plans[0].accel_hz2 == 38197);  /* derived 1.5 m/s² × 25.46/mm */

    /* Move-to at 1 s duration has a higher commanded speed than 2 s. */
    ASSERT(fly_node::plan_move_to(0x01, 600, facts, plans) == 1);
    const uint32_t fast_speed = plans[0].speed_hz;
    fly_node::set_panel_motion_config(defaults);
    ASSERT(fly_node::plan_move_to(0x01, 600, facts, plans) == 1);
    ASSERT(fast_speed > plans[0].speed_hz);
    return 0;
}

static int reg_ml1 = add_test("ML1 drum-derived motion limits", test_ml1_drum_derivation);
static int reg_ml2 = add_test("ML2 axis motion limits apply", test_ml2_axis_limits_apply);
static int reg_ml3 = add_test("ML3 derived homing cap", test_ml3_homing_cap_derived);
static int reg_ml4 = add_test("ML4 composite speed limit", test_ml4_composite_speed_limit);
static int reg_ml5 = add_test("ML5 smooth acceleration-continuous reversal", test_ml5_smooth_reversal);
static int reg_ml6 = add_test("ML6 panel motion frames", test_ml6_config_frames);
static int reg_ml7 = add_test("ML7 jog/move panel config", test_ml7_jog_config);
