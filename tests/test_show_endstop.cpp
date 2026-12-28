/* test_show_endstop.cpp — host reproduction of the 28 Dec endstop incident
 * (todo/18), against the production node loop and the production show path.
 *
 * Bench scenario, mirrored exactly:
 *   - four axes homed; the bench axes travel ~1.4-1.5 m end to end while the
 *     pattern is baked for the nominal 2 m stroke (the panel maps HBP codes
 *     through l_min = 2000 mm);
 *   - the panel streams one SYNC + motion frames (no jog, no move-to);
 *   - the production node loop (fly_loop::iterate) consumes them and drives
 *     playback -> show_node -> mc_step_chunk.
 *
 * Safety property: the cumulative position the show commands to the steppers
 * must never leave the physically playable band [top_margin, top_margin +
 * l_axis].  A command beyond it is an endstop hit.
 *
 * Against the shipped code this test FAILS: the node's only push of wiring
 * sign and span into motion_core lives in axisFacts(), which is wired to
 * jog/move-to command frames only.  A show never sends those, so the show
 * path runs with default signs and no span clamp and drives straight into
 * the endstop.  With the per-iteration push the same run stays in band.
 */

#include "assert.h"
#include "fly_bsp_stub.h"
#include "fly_iterate.h"
#include "homing.h"
#include "motion_core.h"
#include "playback.h"
#include "playback_bsp_pc.h"
#include "show_core/show_core.h"
#include "test_list.h"

namespace {

/* 1900 mm of the 2000 mm wire scale: inside the nominal band the pattern was
 * baked for, ~450 mm beyond the real endstop of the bench axes. */
constexpr uint16_t kP0_1900mm = (uint16_t)(65535ULL * 1900 / 2000);

homing_trace::Entry s_trace[homing::kSgLogSize];
homing::Controller s_ctrl;
fly_loop::AppState s;

void service_can(void*) {}
/* Panel-like frame supply: the show's SYNC, once after boot.  The motion
 * frames of a real stream are irrelevant here: what matters is that the node
 * loop sees a show start and that no jog/move-to ever arrives. */
bool s_sync_sent = false;
bool next_frame(void*, fly_loop::RawFrame* out) {
    if (s_sync_sent || stub::now_ms() < 600) return false;
    s_sync_sent = true;
    fly_loop::RawFrame f = {};
    f.id = (uint16_t)mc_id_make(0, MC_TYPE_SYNC);
    f.dlc = 8;
    mc_sync_t sync = {};
    sync.t_us_low = 2000000;
    sync.dt_us = 4000;
    sync.n = 100;  /* window length; the engine only needs it nonzero */
    sync.seq = 0;
    mc_pack_sync(&sync, f.data);
    *out = f;
    return true;
}
int board_id(void*) { return 0; }
bool take_reidentify(void*) { return false; }
bool owns_motion_field(void*, int) { return true; }
void axis_input(void*, uint8_t, fly_loop::AxisInput* out) {
    out->driver_ready = true;
    out->steps_per_mm_q16 = 1668861;  /* bench calibration, q16 steps/mm */
    out->current_steps = 0;
}
bool send_can(void*, int, const uint8_t*, uint8_t) { return true; }

/* The bench geometry the panel persisted after HOME ALL X2: real usable
 * strokes ~1.4-1.5 m, not the nominal 2 m the pattern assumes. */
const mc_geometry_t* geometry(void*) {
    static mc_geometry_t g = {};
    if (g.top_margin_0p1mm == 0) {
        g.top_margin_0p1mm = 100;    /* 10 mm  */
        g.bottom_margin_0p1mm = 200; /* 20 mm */
        g.l_min_0p1mm = 20000;       /* 2000 mm nominal */
        g.l_axis_0p1mm[0] = 14955;
        g.l_axis_0p1mm[1] = 14521;
        g.l_axis_0p1mm[2] = 14031;
        g.l_axis_0p1mm[3] = 14697;
    }
    return &g;
}
void poll_console(void*) {}
bool take_reinit(void*) { return false; }
uint8_t take_diag(void*) { return 0; }
uint8_t diag_level(void*) { return 0; }
uint8_t thermal_sample(void*, uint8_t, uint8_t* ot, uint8_t* otpw,
                       uint8_t* fault) {
    *ot = 0; *otpw = 0; *fault = 0;
    return 0;
}
void status_poll(void*, uint8_t) {}
void set_motion_lock(void*, bool) {}
uint8_t supply_lost(void*) { return 0; }
void tmc_poll(void*, uint32_t) {}
uint8_t tmc_begin(void*) { return 0x0F; }
int mcu_temp(void*) { return 25; }
void log_line(void*, const char*) {}
bool console_stats(void*) { return true; }

const fly_loop::Runtime kRuntime = {
    nullptr,        service_can,   next_frame,     board_id,
    send_can,       geometry,      take_reidentify, owns_motion_field,
    axis_input,     poll_console,  take_reinit,    take_diag,
    supply_lost,    tmc_poll,      tmc_begin,      mcu_temp,
    log_line,       console_stats,
    diag_level,     thermal_sample, status_poll,   set_motion_lock,
};

void reset_all() {
    /* motion_core keeps span/floor/sign across mc_core_reset() (persistence
     * semantics); a host scenario must clear them explicitly or a previous
     * test's geometry leaks into the next one. */
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_set_axis_span_um(i, 0);
        mc_set_axis_floor_um(i, 0);
        mc_set_axis_hw_sign(i, 1);
    }
    stub::reset();
    stub::set_now_ms(0);
    homing::init(s_ctrl, homing::Config{}, s_trace);
    playback::stop();
    playback::begin();  /* the node boots the playback module once */
    mc_posmap_t map = {};
    for (int i = 0; i < 4; ++i) map.position[i] = (uint8_t)i;
    map.seq = 1;
    playback::set_posmap(map);
    playback_fake::reset();
    s_sync_sent = false;
}

int test_show_stays_inside_real_band(void) {
    reset_all();
    s_ctrl.homed_mask = 0x0F;  /* bench: all four axes homed */

    /* Boot window first: the effect list (and with it the playback poll)
     * only arms 500 ms after the first iterate, exactly as on the board. */
    for (int tick = 0; tick < 120; ++tick) {
        stub::advance_ms(5);
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    }

    /* The show starts: one SYNC through the production CAN path.  No jog and
     * no move-to frame ever arrives — a show is syncs plus motion frames. */
    for (int tick = 0; tick < 40; ++tick) {
        stub::advance_ms(5);
        fly_loop::iterate(stub::ops(), kRuntime, s_ctrl, s);
    }
    ASSERT(s_sync_sent);

    /* The show's motion command, at the primitives show_node's tick uses.
     * The mapping uses the playback module's production defaults (top 0,
     * l_min 2000 mm nominal) because no production caller ever sets real
     * geometry: that is exactly the nominal-2 m fallback the incident hit.
     * p0 = 1900 mm of the wire scale: in band on the nominal geometry,
     * ~450 mm beyond the real endstop of the bench axes. */
    const int64_t q = 1668861;
    auto steps_of_um = [q](int32_t um) -> int32_t {
        return (int32_t)(((int64_t)um * q) / 65536 / 1000);
    };
    stub::set_position(1, steps_of_um(10 * 1000));  /* start at top margin */
    stub::set_position(2, steps_of_um(10 * 1000));
    const int64_t t0 = 2000000, tseg = 2000000;
    /* Streamed like a real pattern: one small segment per window, the
     * cumulative wire position climbing toward 1900 mm. */
    int32_t cum[4] = {0, 0, 0, 0};
    int pushed = 0;
    const int32_t d_code = 1554;  /* v0 * tseg in code units, join-safe */
    /* Window 0 joins from the held (homed) position: code 0. */
    for (int w = 0; w <= 40; ++w) {
        mc_segment_t seg = {};
        seg.p0 = (uint16_t)(d_code * w);
        seg.v0 = 593;  /* 23.72 mm/s: p0 advance per window, join-safe */
        seg.a0 = 0;
        mc_hbp_segment_to_physical(&seg, 0, 20000);
        if (mc_trajectory_push(1, 0, t0 + (int64_t)w * tseg, tseg, &seg) != 0)
            break;
        if (mc_trajectory_push(2, 0, t0 + (int64_t)w * tseg, tseg, &seg) != 0)
            break;
        ++pushed;
        for (int64_t t = 0; t < tseg; t += 2000) {
            int16_t steps[4];
            uint16_t ticks;
            if (mc_step_chunk(steps, &ticks, t0 + (int64_t)w * tseg + t,
                              2000) != 0)
                goto done;
            for (int i = 0; i < 4; ++i) cum[i] += steps[i];
        }
    }
done:
    /* Not vacuous: the show must really have streamed. */
    ASSERT(pushed >= 5);
    /* Safety property: the commanded travel never leaves the playable band
     * [top_margin, top_margin + l_axis] of the stored bench geometry. */
    const mc_geometry_t *g = geometry(nullptr);
    for (int axis = 1; axis <= 2; ++axis) {
        const int32_t band_um = (int32_t)g->top_margin_0p1mm * 100 +
                                (int32_t)g->l_axis_0p1mm[axis] * 100;
        const int32_t limit = steps_of_um(band_um - 10 * 1000);
        const int32_t travel = cum[axis] >= 0 ? cum[axis] : -cum[axis];
        ASSERT(travel <= limit);
    }
    return 0;
}

static int reg = add_test("SE1 show never leaves the real band (todo/18 repro)",
                          test_show_stays_inside_real_band);

}  // namespace