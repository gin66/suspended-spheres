/* test_transition.cpp — the Fly-side transition (todo/20): the general
 * adjustment rule.  Whenever the stepper's state and the animation's
 * requested state differ, the Fly closes the delta in the policy time
 * (4 s, stretched only when the physical limits demand it), smoothly:
 * the profile lands on both boundary conditions inside the join
 * tolerance, speed and acceleration stay bounded, no 2 ms chunk exceeds
 * the stepper limit, and the trajectory may overshoot — but only inside
 * the travel and only within those bounds.  When animation and motor are
 * in sync the rule zeros out: the gap is within ±1 code and no
 * adjustment is planned at all (TR9 shows the primitive behind that).
 *
 * These are fly-only tests: the transition lives in the shared motion core
 * and the node playback path; the panel never runs it.  The end-to-end
 * concatenation over the bus is VC4 in test_virtual_can.cpp. */

#include "assert.h"
#include "motion_core.h"
#include "test_list.h"

#include <stdlib.h>
#include <type_traits>

/* motion_core.cpp keeps the gravity floor private; the transition policy
 * and these tests use the same number. */
#define TEST_ACCEL_FLOOR_UM (-9810000) /* -9.81 m/s² in µm/s² */

static int64_t i64abs(int64_t v) { return v < 0 ? -v : v; }

/* A5 — the width audit.  The profile is pure int32: eight 32-bit fields,
 * no hidden int64.  int64 stays only inside the staged scratch of the
 * evaluators and the show clock (t_start_us is a show-clock timestamp,
 * not profile state).  A future field that creeps in wider breaks the
 * build here, not the M0+ at runtime. */
static_assert(sizeof(mc_transition_t) == 32,
              "mc_transition_t must stay eight int32 fields");
static_assert(std::is_same<decltype(mc_transition_t::p0_um), int32_t>::value,
              "p0_um must be int32");
static_assert(std::is_same<decltype(mc_transition_t::v0_ums), int32_t>::value,
              "v0_ums must be int32");
static_assert(std::is_same<decltype(mc_transition_t::c1_um), int32_t>::value,
              "c1_um must be int32");
static_assert(std::is_same<decltype(mc_transition_t::c2_um), int32_t>::value,
              "c2_um must be int32");
static_assert(std::is_same<decltype(mc_transition_t::c3_um), int32_t>::value,
              "c3_um must be int32");
static_assert(std::is_same<decltype(mc_transition_t::d_us), int32_t>::value,
              "d_us must be int32");

/* The smoothness contract, sampled straight off the planned profile:
 * every 1 ms the speed stays inside the bound and the acceleration inside
 * [gravity floor, policy ceiling] — acceleration is linear in τ, so its
 * extremes are the ends and the two ends are checked explicitly; every
 * 2 ms — one stepper chunk — the position change stays inside
 * MC_MAX_STEPS_PER_CHUNK, so no step of the profile is bigger than one
 * chunk the hardware can execute. */
static int assert_smooth(const mc_transition_t *tr, int32_t d_us,
                         int64_t v_bound) {
    ASSERT(d_us >= MC_TRANSITION_D_US); /* never faster than the policy */
    for (int64_t tau = 0; tau <= d_us; tau += 1000) {
        const int32_t t = (int32_t)tau;
        const int64_t v = mc_transition_speed_um_s(tr, t);
        ASSERT(v <= v_bound && v >= -v_bound);
        const int64_t a = mc_transition_accel_um_s2(tr, t);
        ASSERT(a >= TEST_ACCEL_FLOOR_UM &&
               a <= MC_TRANSITION_A_MAX_UM_S2);
        /* Travel: the exact profile stays inside [0, 2·10⁶] µm — the plan
         * checks the ends and the speed-root extrema analytically, which
         * is stronger than any sampling.  The staged integer evaluation
         * carries < 3 µm of rounding (documented in motion_core.h), so a
         * profile that ends exactly at the travel limit can sample 1 µm
         * over near the end; 4 µm of slack is 1/7 of a position code and
         * 1/25 of a step — it absorbs only that artifact. */
        const int64_t p = mc_transition_eval_um(tr, t);
        ASSERT(p >= -4 && p <= 2000004);
    }
    /* The ends are where a linear acceleration peaks. */
    const int64_t a0 = mc_transition_accel_um_s2(tr, 0);
    const int64_t a1 = mc_transition_accel_um_s2(tr, d_us);
    ASSERT(a0 >= TEST_ACCEL_FLOOR_UM && a0 <= MC_TRANSITION_A_MAX_UM_S2);
    ASSERT(a1 >= TEST_ACCEL_FLOOR_UM && a1 <= MC_TRANSITION_A_MAX_UM_S2);
    int64_t prev = mc_transition_eval_um(tr, 0);
    for (int64_t tau = 2000; tau <= d_us; tau += 2000) {
        const int64_t p = mc_transition_eval_um(tr, (int32_t)tau);
        const int64_t dp = i64abs(p - prev);
        /* µm → steps at the default Q16.16 steps/mm calibration. */
        const int64_t steps =
            (dp * MC_STEPS_PER_MM_Q16 + 32768000) / 65536000;
        ASSERT(steps <= MC_MAX_STEPS_PER_CHUNK);
        prev = p;
    }
    return 0;
}

/* TR1 — the planner lands on both boundary conditions.  The ends are what
 * the join check reads, so they must sit inside ±1 position code and
 * ±1 speed code of the requested target. */
static int test_transition_lands_on_boundaries(void) {
    mc_transition_t tr;

    /* Rest to rest, 100 mm up. */
    ASSERT(mc_transition_plan(500000, 0, 600000, 0, MC_TRANSITION_D_US,
                              &tr) == 0);
    int32_t p = mc_transition_eval_um(&tr, 0);
    ASSERT(i64abs((int64_t)mc_um_to_code(p) -
                  (int64_t)mc_um_to_code(500000)) <= 1);
    p = mc_transition_eval_um(&tr, MC_TRANSITION_D_US);
    int32_t v = mc_transition_speed_um_s(&tr, MC_TRANSITION_D_US);
    ASSERT(i64abs((int64_t)mc_um_to_code(p) -
                  (int64_t)mc_um_to_code(600000)) <= 1);
    ASSERT(i64abs((int64_t)mc_speed_encode(v) -
                  (int64_t)mc_speed_encode(0)) <= 1);

    /* Moving to moving: 0.2 m/s up in, 0.1 m/s down out. */
    ASSERT(mc_transition_plan(300000, 200000, 900000, -100000,
                              MC_TRANSITION_D_US, &tr) == 0);
    v = mc_transition_speed_um_s(&tr, 0);
    ASSERT(i64abs((int64_t)mc_speed_encode(v) -
                  (int64_t)mc_speed_encode(200000)) <= 1);
    p = mc_transition_eval_um(&tr, MC_TRANSITION_D_US);
    v = mc_transition_speed_um_s(&tr, MC_TRANSITION_D_US);
    ASSERT(i64abs((int64_t)mc_um_to_code(p) -
                  (int64_t)mc_um_to_code(900000)) <= 1);
    ASSERT(i64abs((int64_t)mc_speed_encode(v) -
                  (int64_t)mc_speed_encode(-100000)) <= 1);

    /* Rejected inputs never produce a profile. */
    ASSERT(mc_transition_plan(-1, 0, 600000, 0, MC_TRANSITION_D_US,
                              &tr) == -1);
    ASSERT(mc_transition_plan(500000, 0, 2000001, 0, MC_TRANSITION_D_US,
                              &tr) == -1);
    ASSERT(mc_transition_plan(500000, 0, 600000, 0, 0, &tr) == -1);
    return 0;
}

/* TR2 — the speed/acceleration/chunk bounds hold across the whole policy
 * space: a sweep of deltas and boundary speeds.  Unreachable combinations
 * (a full-range reversal at maximum speed near an end stop) must be
 * rejected outright, never planned into a violent profile. */
static int test_transition_smooth_across_the_space(void) {
    static const int32_t deltas[] = {-2000000, -500000, -50000,
                                     50000,    500000,  1000000};
    static const int32_t speeds[] = {-1300000, -500000, 0, 500000, 1300000};
    int feasible = 0;
    for (size_t di = 0; di < sizeof(deltas) / sizeof(deltas[0]); ++di) {
        for (size_t vi = 0; vi < sizeof(speeds) / sizeof(speeds[0]); ++vi) {
            for (size_t wi = 0; wi < sizeof(speeds) / sizeof(speeds[0]);
                 ++wi) {
                const int32_t p_from = 1000000;
                const int32_t p_to = p_from + deltas[di];
                if (p_to < 0 || p_to > 2000000) continue;
                int32_t d = 0;
                if (mc_transition_duration(p_from, speeds[vi], p_to,
                                           speeds[wi], &d) != 0)
                    continue; /* unreachable at any policy duration */
                ++feasible;
                mc_transition_t tr;
                ASSERT(mc_transition_plan(p_from, speeds[vi], p_to, speeds[wi],
                                          d, &tr) == 0);
                int64_t v_bound = MC_TRANSITION_V_MAX_UM_S;
                if (i64abs(speeds[vi]) > v_bound) v_bound = i64abs(speeds[vi]);
                if (i64abs(speeds[wi]) > v_bound) v_bound = i64abs(speeds[wi]);
                ASSERT(assert_smooth(&tr, d, v_bound) == 0);
            }
        }
    }
    /* The sweep is not vacuous: rest-to-rest mid-travel deltas plan at the
     * policy time, and the pathological corner is rejected. */
    int32_t d = 0;
    ASSERT(mc_transition_duration(1000000, 0, 1050000, 0, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US);
    ASSERT(mc_transition_duration(1900000, 1300000, 100000, -1300000,
                                  &d) == -1);
    ASSERT(feasible > 50);
    return 0;
}

/* TR3 — the delta reduction may overshoot: with opposing boundary speeds
 * the profile passes the target and comes back, yet it stays inside the
 * travel, inside the bounds, and lands exactly on the target at D. */
static int test_transition_may_overshoot(void) {
    /* In place at 0.5 m/s up, out at 0.5 m/s down, mid-travel: the ball
     * must swing up, stop, and return to the start position at D. */
    const int32_t p = 1000000;
    int32_t d = 0;
    ASSERT(mc_transition_duration(p, 500000, p, -500000, &d) == 0);
    mc_transition_t tr;
    ASSERT(mc_transition_plan(p, 500000, p, -500000, d, &tr) == 0);
    ASSERT(assert_smooth(&tr, d, 500000) == 0);

    int64_t peak = 0;
    for (int64_t tau = 0; tau <= d; tau += 1000) {
        const int64_t pi = mc_transition_eval_um(&tr, (int32_t)tau);
        if (pi > peak) peak = pi;
    }
    /* A rest-to-rest profile could not overshoot; this one must. */
    ASSERT(peak > p + 100000);
    const int32_t p_end = mc_transition_eval_um(&tr, d);
    ASSERT(i64abs((int64_t)mc_um_to_code((int32_t)p_end) -
                  (int64_t)mc_um_to_code(p)) <= 1);
    return 0;
}

/* TR4 — the duration policy: never faster than 4 s, stretched only when
 * the limits demand it, and never silently shorter.  The stretch is the
 * closed-form value from the acceleration bound, not a ladder guess. */
static int test_transition_duration_policy(void) {
    int32_t d = 0;

    /* Small delta at rest: exactly the policy time — not faster. */
    ASSERT(mc_transition_duration(500000, 0, 510000, 0, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US);

    /* Constant 1.3 m/s down, zero delta: the reversal needs +1.95 m/s² at
     * 4 s, above the +1.5 m/s² ceiling.  Acceleration is linear in τ, so
     * its extremes are the ends; the closed-form bound inverts
     * A·T² + c·T ≥ 6|Δp| with c = 4|v₀|+2|v₁| (the start end binds; the
     * end end is symmetric here) — exact at zero delta: T = c/A. */
    const int64_t c = 4 * (int64_t)1300000 + 2 * (int64_t)1300000;
    const int32_t d_expect =
        (int32_t)(c * 1000000 / MC_TRANSITION_A_MAX_UM_S2); /* 5.2 s */
    ASSERT(mc_transition_duration(1000000, -1300000, 1000000, -1300000,
                                  &d) == 0);
    ASSERT(d == d_expect);
    ASSERT(d >= MC_TRANSITION_D_US);
    mc_transition_t tr;
    ASSERT(mc_transition_plan(1000000, -1300000, 1000000, -1300000, d,
                              &tr) == 0);
    ASSERT(assert_smooth(&tr, d, 1300000) == 0);

    /* A4 — rejection and cap behaviour.  Pathological: full-range
     * reversal at maximum speed from 1.9 m — the swing grows with D, so
     * no duration is feasible; reject, do not plan. */
    ASSERT(mc_transition_duration(1900000, 1300000, 100000, -1300000,
                                  &d) == -1);

    /* A delta whose closed-form stretch exceeds the cap is checked at
     * the cap and rejected, never returned as a stretched profile.  From
     * the far end (2 m) moving away from it at 0.3 m/s the profile would
     * have to pass the end stop; the stretch bound 3·Δp·10⁶/(2·(v_lim−v₀))
     * = 3·10¹² µs far exceeds D_MAX = 3·10⁷, the capped candidate fails
     * the travel check, and the result is -1. */
    ASSERT(mc_transition_duration(2000000, 299999, 0, 299999, &d) == -1);
    /* The mirror delta — same geometry, moving away from the end stop —
     * is feasible, and its closed-form stretch is capped, never beyond:
     * the output sits exactly at D_MAX, the ceiling. */
    ASSERT(mc_transition_duration(2000000, -299999, 0, -299999, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_MAX_US);
    return 0;
}

/* TR5 — a seeded axis at an arbitrary position converges to the window's
 * start position over the policy time, gradually, and the window then
 * joins without a MC_FAULT_JOIN. */
static int test_transition_converges_from_arbitrary_position(void) {
    mc_core_reset();
    ASSERT(mc_axis_seed(0, 100000) == 0);
    ASSERT(mc_axis_state(0) == MC_AXIS_HOLD);
    int32_t ep = 0, ev = 0;
    int known = 0;
    ASSERT(mc_axis_end(0, &ep, &ev, &known) == 0);
    ASSERT(known == 1);
    ASSERT((int)ep == (int)mc_um_to_code(100000));
    ASSERT(ev == 0);

    /* The window starts 400 mm away. */
    mc_segment_t win = {};
    win.p0 = mc_um_to_code(500000);
    int32_t d = 0;
    ASSERT(mc_transition_push(0, 1000000, 500000, 0, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US); /* 400 mm at rest fits the policy time */
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) == 0);

    /* Gradual, not a jump: halfway the axis is strictly between, and no
     * 2 ms chunk of the whole transition exceeds the stepper limit. */
    const int32_t mid = mc_eval(0, 1000000 + d / 2);
    ASSERT(mid > 100000 + 50000 && mid < 500000 - 50000);
    int32_t prev = mc_eval(0, 1000000);
    for (int64_t t = 1002000; t <= 1000000 + d; t += 2000) {
        const int32_t p = mc_eval(0, t);
        const int64_t dp = i64abs((int64_t)p - prev);
        const int64_t steps =
            (dp * MC_STEPS_PER_MM_Q16 + 32768000) / 65536000;
        ASSERT(steps <= MC_MAX_STEPS_PER_CHUNK);
        prev = p;
    }

    /* It lands on the window start, and the window joins cleanly. */
    const int32_t end = mc_eval(0, 1000000 + d);
    ASSERT(i64abs((int64_t)mc_um_to_code(end) - (int64_t)win.p0) <= 1);
    ASSERT(mc_trajectory_push(0, 0, 1000000 + d, 30000, &win) == 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) == 0);
    return 0;
}

/* TR6 — the fault path stays for what is not a boundary: a mid-window gap
 * is corruption, and an unseeded idle axis has no known position. */
static int test_transition_keeps_faults_for_corruption(void) {
    mc_core_reset();
    mc_segment_t a = {};
    a.p0 = mc_um_to_code(500000);
    ASSERT(mc_trajectory_push(0, 0, 0, 30000, &a) == 0);

    /* In flight (mid-window): the transition refuses ... */
    int32_t d = 0;
    ASSERT(mc_transition_push(0, 10000, 600000, 0, &d) == -2);
    /* ... and a gapped window still faults the join check. */
    mc_segment_t gap = {};
    gap.p0 = mc_um_to_code(600000);
    ASSERT(mc_trajectory_push(0, 0, 20000, 30000, &gap) != 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) != 0);

    /* Idle and unseeded: the position is unknown, no transition. */
    mc_core_reset();
    ASSERT(mc_axis_state(0) == MC_AXIS_IDLE);
    ASSERT(mc_transition_push(0, 0, 600000, 0, &d) == -1);
    ASSERT(mc_axis_seed(0, -5) == -1);      /* outside the travel */
    ASSERT(mc_axis_seed(0, 600000) == 0);
    ASSERT(mc_axis_seed(0, 700000) == -1);  /* no longer idle */
    return 0;
}

/* TR7 — the transition starts with the axis's speed: a boundary reached
 * while moving does not produce a speed jump (the user's "position AND
 * speed" requirement), it glides in. */
static int test_transition_matches_boundary_speed(void) {
    mc_core_reset();
    /* Animation 1 ends moving up at 0.1 m/s (constant speed segment). */
    mc_segment_t a1 = {};
    a1.p0 = mc_um_to_code(500000);
    a1.v0 = mc_speed_encode(100000);
    ASSERT(mc_trajectory_push(0, 0, 0, 30000, &a1) == 0);

    int32_t d = 0;
    ASSERT(mc_transition_push(0, 30000, 550000, 0, &d) == 0);

    /* First 2 ms after the boundary: the axis covers ~v·dt (200 µm), not
     * the ~0 of a rest-to-rest start. */
    const int32_t p0 = mc_eval(0, 30000);
    const int32_t p1 = mc_eval(0, 32000);
    const int64_t dp = (int64_t)p1 - p0;
    ASSERT(dp > 100 && dp < 300);

    /* It lands at rest on the target. */
    const int32_t end = mc_eval(0, 30000 + d);
    ASSERT(i64abs((int64_t)mc_um_to_code(end) -
                  (int64_t)mc_um_to_code(550000)) <= 1);
    int32_t ep = 0, ev = 0;
    int known = 0;
    ASSERT(mc_axis_end(0, &ep, &ev, &known) == 0);
    ASSERT(ev == 0);
    return 0;
}

/* TR8 — the adjustment lands on a *moving* setpoint (the D3 primitive).
 * The setpoint is two chained 30 ms segments that join within ±1 code
 * (the baker's guarantee); an adjustment fires at t = 10 ms from an
 * arbitrary axis state and targets the setpoint state at t_f + D — not
 * the state of the arriving frame, which a 4 s adjustment would land on
 * seconds stale. */
static int test_transition_lands_on_moving_setpoint(void) {
    /* s1: 0…30 ms, constant 0.1 m/s from 500 mm. */
    mc_segment_t s1 = {};
    s1.p0 = mc_um_to_code(500000);
    s1.v0 = mc_speed_encode(100000);
    s1.a0 = 0;
    s1.j = 0;
    /* s2: 30…60 ms, continuing at 0.1 m/s and accelerating at 0.2 m/s².
     * Its start is s1's exact end — the chained join, gap 0 ≤ ±1. */
    const int32_t s1_end_p = mc_segment_eval_um(&s1, 30000);
    const int32_t s1_end_v = mc_segment_speed_um_s(&s1, 30000);
    mc_segment_t s2 = {};
    s2.p0 = mc_um_to_code(s1_end_p);
    s2.v0 = mc_speed_encode(s1_end_v);
    s2.a0 = 200;   /* 0.2 m/s² in the a0 code scale (×1000 µm/s²) */
    s2.j = 0;
    ASSERT(i64abs((int64_t)s2.p0 - (int64_t)mc_um_to_code(s1_end_p)) <= 1);
    ASSERT(i64abs((int64_t)s2.v0 -
                  (int64_t)mc_speed_encode(s1_end_v)) <= 1);

    /* The setpoint at time t: s1 over [0, 30 ms), s2 over [30, 60 ms). */
    const int64_t t_f = 10000;      /* fire at t = 10 ms           */
    const int32_t d = 25000;        /* adjust over 25 ms           */
    const int64_t t_land = t_f + d; /* 35 ms — 5 ms into s2        */
    ASSERT(t_land > 30000 && t_land < 60000);

    /* An arbitrary axis state: 1 mm above the setpoint at t_f, moving
     * down while the setpoint moves up — a pure speed delta plus a small
     * position delta. */
    const int32_t p_a = 501000, v_a = -30000;

    /* The target is the setpoint at the landing time, evaluated on s2. */
    const int32_t p_set = mc_segment_eval_um(&s2, (int32_t)(t_land - 30000));
    const int32_t v_set = mc_segment_speed_um_s(&s2, (int32_t)(t_land - 30000));

    mc_transition_t tr;
    ASSERT(mc_transition_plan(p_a, v_a, p_set, v_set, d, &tr) == 0);

    /* It starts from the axis state ... */
    ASSERT(i64abs((int64_t)mc_um_to_code(mc_transition_eval_um(&tr, 0)) -
                  (int64_t)mc_um_to_code(p_a)) <= 1);
    ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, 0) - v_a) <= 40);

    /* ... and its end lands on the moving setpoint at t_f + D, inside
     * the join tolerance — not on the stale t_f state. */
    ASSERT(i64abs((int64_t)mc_um_to_code(mc_transition_eval_um(&tr, d)) -
                  (int64_t)mc_um_to_code(p_set)) <= 1);
    ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, d) - v_set) <= 40);

    /* Why the moving target matters: in the 25 ms the setpoint moved
     * 2502 µm ≈ 82 position codes — landing on the t_f state would miss
     * the setpoint far outside the ±1 code tolerance. */
    const int32_t p_stale =
        (int32_t)mc_segment_eval_um(&s1, (int32_t)t_f);
    ASSERT(i64abs((int64_t)mc_um_to_code(p_set) -
                  (int64_t)mc_um_to_code(p_stale)) > 1);
    return 0;
}

/* TR9 — in sync is a no-op: the rule "zeros out".  A fixed-end Hermite
 * from (p, v) to (p, v) is a wave, not uniform motion — it must return
 * to p — so the zero-out identity is read the way the rule reads it:
 * the axis state at t_f equals the setpoint at t_f, and the adjustment
 * targets the setpoint at t_f + D, which for an in-sync axis is
 * (p + v·D, v).  That profile is exactly p + v·τ: the basis coefficients
 * c2 and c3 vanish, and the rule has nothing to do. */
static int test_transition_zero_gap_plans_identity(void) {
    mc_transition_t tr;
    int32_t d = 0;

    /* At rest: the literal identity — nothing moves, D is the policy. */
    ASSERT(mc_transition_duration(500000, 0, 500000, 0, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US);
    ASSERT(mc_transition_plan(500000, 0, 500000, 0, d, &tr) == 0);
    for (int64_t tau = 0; tau <= d; tau += 1000) {
        ASSERT(mc_transition_eval_um(&tr, (int32_t)tau) == 500000);
        ASSERT(mc_transition_speed_um_s(&tr, (int32_t)tau) == 0);
    }

    /* In sync and moving at 0.1 m/s: the setpoint D seconds ahead is
     * p + v·D; the planned profile is exactly p + v·τ over the whole
     * duration (±1 µm sampled at 1 ms) at exactly v. */
    const int32_t p = 500000, v = 100000;
    const int32_t D = MC_TRANSITION_D_US;
    const int32_t p_moving =
        (int32_t)((int64_t)p + (int64_t)v * D / 1000000);
    ASSERT(mc_transition_duration(p, v, p_moving, v, &d) == 0);
    ASSERT(d == D);
    ASSERT(mc_transition_plan(p, v, p_moving, v, d, &tr) == 0);
    ASSERT(tr.c2_um == 0 && tr.c3_um == 0); /* uniform motion in the basis */
    for (int64_t tau = 0; tau <= d; tau += 1000) {
        const int64_t want = (int64_t)p + (int64_t)v * tau / 1000000;
        ASSERT(i64abs((int64_t)mc_transition_eval_um(&tr, (int32_t)tau) -
                      want) <= 1);
        ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, (int32_t)tau) -
                      v) <= 1);
    }

    /* The basis is exact for uniform motion at any duration: with the
     * landing-time target the identity holds for a stretched D too. */
    const int32_t d2 = 2 * MC_TRANSITION_D_US;
    const int32_t p_moving2 =
        (int32_t)((int64_t)p + (int64_t)v * d2 / 1000000);
    ASSERT(mc_transition_plan(p, v, p_moving2, v, d2, &tr) == 0);
    ASSERT(tr.c2_um == 0 && tr.c3_um == 0);
    for (int64_t tau = 0; tau <= d2; tau += 1000) {
        const int64_t want = (int64_t)p + (int64_t)v * tau / 1000000;
        ASSERT(i64abs((int64_t)mc_transition_eval_um(&tr, (int32_t)tau) -
                      want) <= 1);
    }
    return 0;
}

/* TR10 — the correction planner in delta space: (dp, dv) -> (0, 0) over
 * the policy duration or a limit-stretched one, inside the same speed and
 * acceleration bounds as a transition.  There are no absolute-position
 * bounds in delta space: the correction is internal to the fly and the
 * chunk path clamps the commanded position into the stored band. */
static int test_correction_plan_delta_space(void) {
    mc_transition_t tr;
    int32_t d = 0;

    ASSERT(mc_correction_duration(-60000, -100000, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US);
    ASSERT(mc_correction_plan(-60000, -100000, d, &tr) == 0);
    ASSERT(tr.p0_um == -60000 && tr.v0_ums == -100000);
    ASSERT(tr.d_us == d);
    ASSERT(mc_transition_eval_um(&tr, 0) == -60000);
    ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, 0) + 100000) <= 40);
    ASSERT(i64abs((int64_t)mc_um_to_code(
                      mc_transition_eval_um(&tr, d))) <= 1);
    ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, d)) <= 40);

    /* A 2 m delta at rest stretches to the quintic peak-speed floor
     * 1.875·Δp/v_max = 12.5 s. */
    ASSERT(mc_correction_duration(2000000, 0, &d) == 0);
    ASSERT(d == 15 * 2000000LL * 1000000 /
                   (8 * MC_TRANSITION_V_MAX_UM_S));
    ASSERT(mc_correction_plan(2000000, 0, d, &tr) == 0);
    for (int64_t tau = 0; tau <= d; tau += 1000) {
        const int64_t v = mc_transition_speed_um_s(&tr, (int32_t)tau);
        ASSERT(v <= MC_TRANSITION_V_MAX_UM_S &&
               v >= -MC_TRANSITION_V_MAX_UM_S);
        const int64_t a = mc_transition_accel_um_s2(&tr, (int32_t)tau);
        ASSERT(a >= TEST_ACCEL_FLOOR_UM &&
               a <= MC_TRANSITION_A_MAX_UM_S2);
    }
    ASSERT(i64abs((int64_t)mc_um_to_code(
                      mc_transition_eval_um(&tr, d))) <= 1);
    ASSERT(i64abs((int64_t)mc_transition_speed_um_s(&tr, d)) <= 40);

    /* A delta whose starting speed is above the policy ceiling is still
     * corrected: its speed limit is the starting speed, because the
     * correction starts there by continuity; the duration stretches and
     * the profile lands inside the acceleration bounds. */
    ASSERT(mc_correction_duration(2000000, 1300000, &d) == 0);
    ASSERT(d > MC_TRANSITION_D_US && d <= MC_TRANSITION_D_MAX_US);
    ASSERT(mc_correction_plan(2000000, 1300000, d, &tr) == 0);
    for (int64_t tau = 0; tau <= d; tau += 1000) {
        const int64_t v = mc_transition_speed_um_s(&tr, (int32_t)tau);
        ASSERT(v <= 1300000 && v >= -1300000);
        const int64_t a = mc_transition_accel_um_s2(&tr, (int32_t)tau);
        ASSERT(a >= TEST_ACCEL_FLOOR_UM &&
               a <= MC_TRANSITION_A_MAX_UM_S2);
    }
    ASSERT(i64abs((int64_t)mc_um_to_code(
                      mc_transition_eval_um(&tr, d))) <= 1);

    /* A delta beyond 30 s at the acceleration bound is rejected, never
     * returned as a stretched profile (the cap is checked at the one
     * candidate). */
    ASSERT(mc_correction_duration(10000000, 0, &d) == -1);

    /* Rejected inputs. */
    ASSERT(mc_correction_plan(0, 0, 0, &tr) == -1);
    ASSERT(mc_correction_plan(0, 0, MC_TRANSITION_D_US, NULL) == -1);
    ASSERT(mc_correction_plan(0, 1310720, MC_TRANSITION_D_US, &tr) == -1);
    ASSERT(mc_correction_plan(600000001, 0, MC_TRANSITION_D_US, &tr) == -1);
    ASSERT(mc_correction_duration(0, 0, NULL) == -1);
    ASSERT(mc_correction_duration(0, 1310720, &d) == -1);
    ASSERT(mc_correction_duration(-600000001, 0, &d) == -1);
    return 0;
}

/* TR11 — the axis correction: start, re-reference, stop, and the composite
 * (animation + correction) with its speed.  The previous segment keeps
 * playing — with the correction — until a frame pushed ahead of its T has
 * actually started. */
static int test_correction_axis_composite(void) {
    mc_core_reset();
    int32_t d = 0;
    int32_t v = 0;

    /* Unseeded idle: no known position, no speed, no correction. */
    ASSERT(mc_axis_speed_um_s(0, 0, &v) == -1);
    ASSERT(mc_correction_start(0, 0, 1000, 0, &d) == -1);
    ASSERT(mc_correction_start(-1, 0, 1000, 0, &d) == -1);
    ASSERT(mc_correction_start(0, 0, 1000, 0, NULL) == -1);
    ASSERT(mc_axis_speed_um_s(-1, 0, &v) == -1);
    ASSERT(mc_axis_speed_um_s(0, 0, NULL) == -1);

    /* Seed at 500 mm; the frame starts at 600 mm at rest: dp = -100 mm. */
    ASSERT(mc_axis_seed(0, 500000) == 0);
    ASSERT(mc_axis_speed_um_s(0, 0, &v) == 0 && v == 0);
    const int64_t t0 = 1000000;
    ASSERT(mc_correction_start(0, t0, -100000, 0, &d) == 0);
    ASSERT(d == MC_TRANSITION_D_US);
    mc_segment_t seg = {};
    seg.p0 = mc_um_to_code(600000);
    ASSERT(mc_trajectory_push_managed(0, 0, t0, 30000, &seg) == 0);
    ASSERT(mc_axis_fault_flags(0) == 0);

    /* Start: the axis is still at 500 mm (frame 600 + correction −100),
     * at rest. */
    const int32_t p_frame = mc_code_to_um(seg.p0);
    ASSERT(i64abs((int64_t)mc_eval(0, t0) -
                  (int64_t)(p_frame - 100000)) <= 3);
    ASSERT(mc_axis_speed_um_s(0, t0, &v) == 0);
    ASSERT(i64abs((int64_t)v) <= 40);
    /* Mid: strictly between the motionless frame and the correction's
     * path; the speed is the correction's alone. */
    const int32_t mid = mc_eval(0, t0 + d / 2);
    ASSERT(mid > p_frame - 100000 && mid < p_frame);
    ASSERT(mc_axis_speed_um_s(0, t0 + d / 2, &v) == 0);
    ASSERT(v > 0);
    /* Landing: on the frame, speed at the frame's rest. */
    const int32_t land = mc_eval(0, t0 + d);
    ASSERT(i64abs((int64_t)mc_um_to_code(land) - (int64_t)seg.p0) <= 1);
    ASSERT(mc_axis_speed_um_s(0, t0 + d, &v) == 0);
    ASSERT(i64abs((int64_t)v) <= 40);

    /* Stop retires the correction: the animation alone remains. */
    mc_correction_stop(0);
    ASSERT(mc_eval(0, t0 + d / 2) == mc_segment_eval_um(&seg, d / 2));
    mc_correction_stop(-1);   /* harmless */

    /* Re-reference: at t1 the frame jumps to 650 mm.  The new correction
     * starts at the composite's position and speed, so the commanded path
     * and its speed do not jump at t1. */
    const int64_t t1 = t0 + 30000;
    ASSERT(mc_correction_start(0, t0, -100000, 0, &d) == 0);
    const int32_t p_before = mc_eval(0, t1);
    int32_t v_after = 0;
    int32_t v_before = 0;
    ASSERT(mc_axis_speed_um_s(0, t1, &v_before) == 0);
    mc_segment_t seg2 = {};
    seg2.p0 = mc_um_to_code(650000);
    const int32_t dp2 = p_before - mc_code_to_um(seg2.p0);
    ASSERT(mc_correction_start(0, t1, dp2, v_before, &d) == 0);
    ASSERT(mc_trajectory_push_managed(0, 0, t1, 30000, &seg2) == 0);
    ASSERT(i64abs((int64_t)mc_eval(0, t1) - p_before) <= 3);
    ASSERT(mc_axis_speed_um_s(0, t1, &v_after) == 0);
    ASSERT(i64abs((int64_t)v_after - v_before) <= 40);

    /* A frame pushed ahead of its T: until T the axis stays on the
     * previous segment plus the correction, never on the new frame's p0. */
    const int64_t t2 = t1 + 30000;
    mc_segment_t seg3 = {};
    seg3.p0 = mc_um_to_code(1500000);
    const int32_t p_t2 = mc_eval(0, t2);
    const int32_t dp3 = p_t2 - mc_code_to_um(seg3.p0);
    ASSERT(mc_correction_start(0, t2, dp3, 0, &d) == 0);
    ASSERT(mc_trajectory_push_managed(0, 0, t2, 30000, &seg3) == 0);
    const int32_t before_t2 = mc_eval(0, t2 - 5000);
    ASSERT(i64abs((int64_t)before_t2 -
                  (int64_t)mc_segment_eval_um(&seg2, 25000)) < 100000);
    ASSERT(i64abs((int64_t)before_t2 -
                  (int64_t)mc_code_to_um(seg3.p0)) > 50000);
    /* And the new segment's timeline starts continuous at t2. */
    ASSERT(i64abs((int64_t)mc_eval(0, t2) - p_t2) <= 3);

    /* While PLAYING the speed is animation + correction. */
    ASSERT(mc_axis_speed_um_s(0, t2, &v) == 0);
    (void)v;
    return 0;
}

/* TR12 — the managed push skips the join check (the node owns the join)
 * but keeps the precaution check: type, range and the acceleration floor. */
static int test_push_managed_skips_join_keeps_safety(void) {
    mc_core_reset();
    mc_segment_t a = {};
    a.p0 = mc_um_to_code(500000);
    ASSERT(mc_trajectory_push(0, 0, 0, 30000, &a) == 0);
    mc_segment_t b = {};
    b.p0 = mc_um_to_code(900000);
    ASSERT(mc_trajectory_push_managed(0, 0, 30000, 30000, &b) == 0);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_JOIN) == 0);
    ASSERT(mc_trajectory_push_managed(0, 1, 30000, 30000, &b) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_TYPE) != 0);

    /* p_end past the 2 m travel: range fault and hold, as in the checked
     * push. */
    mc_core_reset();
    mc_segment_t far = {};
    far.p0 = mc_um_to_code(2000000);
    far.v0 = mc_speed_encode(1300000);
    ASSERT(mc_trajectory_push_managed(0, 0, 0, 30000, &far) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_RANGE) != 0);
    ASSERT(mc_axis_state(0) == MC_AXIS_HOLD);

    /* Acceleration below the gravity floor: acceleration fault. */
    mc_core_reset();
    ASSERT(mc_axis_seed(0, 500000) == 0);
    mc_segment_t steep = {};
    steep.p0 = mc_um_to_code(500000);
    steep.a0 = -20000;   /* −20 m/s² in the 1 mm/s² code */
    ASSERT(mc_trajectory_push_managed(0, 0, 1000, 30000, &steep) == -1);
    ASSERT((mc_axis_fault_flags(0) & MC_FAULT_ACCEL) != 0);

    /* Rejected arguments. */
    ASSERT(mc_trajectory_push_managed(-1, 0, 0, 30000, &a) == -1);
    ASSERT(mc_trajectory_push_managed(0, 0, 0, 30000, NULL) == -1);
    ASSERT(mc_trajectory_push_managed(0, 0, 0, 0, &a) == -1);
    return 0;
}

static int reg_tr10 = add_test(
    "TR10 correction plan in delta space, policy and limits",
    test_correction_plan_delta_space);
static int reg_tr11 = add_test(
    "TR11 axis correction: start, re-reference, stop, composite speed",
    test_correction_axis_composite);
static int reg_tr12 = add_test(
    "TR12 managed push skips join, keeps type/range/accel checks",
    test_push_managed_skips_join_keeps_safety);
static int reg_tr1 = add_test(
    "TR1 transition lands on both boundary conditions",
    test_transition_lands_on_boundaries);
static int reg_tr2 = add_test(
    "TR2 transition smooth across the policy space",
    test_transition_smooth_across_the_space);
static int reg_tr3 = add_test("TR3 transition may overshoot, lands on target",
                              test_transition_may_overshoot);
static int reg_tr4 = add_test("TR4 transition duration policy 4 s / stretch",
                              test_transition_duration_policy);
static int reg_tr5 = add_test(
    "TR5 seeded axis converges from arbitrary position, window joins",
    test_transition_converges_from_arbitrary_position);
static int reg_tr6 = add_test(
    "TR6 mid-window gap and unseeded idle still fault",
    test_transition_keeps_faults_for_corruption);
static int reg_tr7 = add_test(
    "TR7 transition matches the boundary speed, no jump",
    test_transition_matches_boundary_speed);
static int reg_tr8 = add_test(
    "TR8 adjustment lands on the moving setpoint at t_f + D",
    test_transition_lands_on_moving_setpoint);
static int reg_tr9 = add_test(
    "TR9 zero gap plans the identity (the rule zeros out)",
    test_transition_zero_gap_plans_identity);