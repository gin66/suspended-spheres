/* test_fly_loop.cpp — loop composition: order and exclusions. */

#include "assert.h"
#include "fly_loop.h"
#include "fly_node.h"
#include "test_list.h"

namespace {

fly_loop::Effects effects_for(const fly_loop::Facts& facts,
                             fly_loop::State& state,
                             fly_node::Heartbeat* status_beat,
                             fly_node::Heartbeat* health_beat,
                             fly_node::Heartbeat* position_beat,
                             uint32_t now = 1000) {
    return fly_loop::poll(now, facts, state, status_beat, health_beat,
                          position_beat);
}

bool has_effect(const fly_loop::Effects& e, fly_loop::EffectKind kind,
                uint8_t mask = 0xFF) {
    for (uint8_t i = 0; i < e.count; ++i) {
        if (e.effects[i].kind == kind) {
            if (mask == 0xFF) return true;
            if (e.effects[i].mask == mask) return true;
        }
    }
    return false;
}

uint8_t effect_at(const fly_loop::Effects& e, uint8_t index) {
    if (index >= e.count) return 0xFF;
    return (uint8_t)e.effects[index].kind;
}

fly_loop::Facts idle_ready(void) {
    fly_loop::Facts facts;
    facts.tmc_ready = fly_loop::kTmcAll;
    return facts;
}

/* FL1/FL2/FL3/FL4: VM-loss guard (unchanged behaviour, new list API). */

static int test_loss_edge(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.supply_lost_mask = 0x01;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(e.disable_axes);
    ASSERT(e.tmc_ready_changed);
    ASSERT(e.tmc_ready == 0);
    ASSERT(e.wait_driver);
    ASSERT(state.supply_lost);
    ASSERT(e.node_state == MC_STATUS_WAIT_DRIVER);
    ASSERT(has_effect(e, fly_loop::EffectKind::SupplyLoss));

    /* Repeat in the same lost state: nothing emitted */
    const fly_loop::Effects e2 = effects_for(facts, state, &sb, &hb, &pb, 2000);
    ASSERT(!e2.disable_axes);
    ASSERT(!e2.tmc_ready_changed);
    ASSERT(!e2.wait_driver);
    ASSERT(!has_effect(e2, fly_loop::EffectKind::SupplyLoss));
    return 0;
}

static int test_busy_emits_nothing(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.homing_busy = true;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(!has_effect(e, fly_loop::EffectKind::SupplyLoss));
    ASSERT(!e.wait_driver);
    ASSERT(!state.supply_lost);

    /* The loss mask is cached (no UART work), so the guard still runs while
     * span/playback/sine or an axis is busy, but not during homing: DRV_STATUS
     * reads fail transiently in a search and the crawl back-down, which is how
     * an otherwise good home got its axes disabled mid-crawl. */
    for (int i = 0; i < 4; i++) {
        fly_loop::State s2;
        fly_node::Heartbeat sb2, hb2, pb2;
        fly_loop::Facts f = idle_ready();
        f.supply_lost_mask = 0x01;
        f.span_busy = (i == 0);
        f.playback_active = (i == 1);
        f.sine_active = (i == 2);
        f.axis_running_mask = (i == 3) ? 0x01 : 0x00;
        const fly_loop::Effects e2 =
            effects_for(f, s2, &sb2, &hb2, &pb2);
        ASSERT(has_effect(e2, fly_loop::EffectKind::SupplyLoss));
        ASSERT(e2.wait_driver);
        ASSERT(s2.supply_lost);
    }

    fly_loop::State s3;
    fly_node::Heartbeat sb3, hb3, pb3;
    fly_loop::Facts f3 = idle_ready();
    f3.tmc_ready = 0x0E;  /* one axis not ready: guard does not run */
    f3.supply_lost_mask = 0x01;
    const fly_loop::Effects e3 = effects_for(f3, s3, &sb3, &hb3, &pb3);
    ASSERT(!has_effect(e3, fly_loop::EffectKind::SupplyLoss));
    ASSERT(!e3.wait_driver);
    ASSERT(!s3.supply_lost);
    return 0;
}

static int test_recovery_clears_lost(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts edge = idle_ready();
    edge.supply_lost_mask = 0x01;
    (void)effects_for(edge, state, &sb, &hb, &pb);
    ASSERT(state.supply_lost);

    fly_loop::Facts recovery = idle_ready();  /* mask now zero */
    const fly_loop::Effects e = effects_for(recovery, state, &sb, &hb, &pb, 2000);
    ASSERT(!e.disable_axes);
    ASSERT(e.tmc_ready_changed);
    ASSERT(e.tmc_ready == 0);
    ASSERT(!e.wait_driver);
    ASSERT(!state.supply_lost);
    ASSERT(has_effect(e, fly_loop::EffectKind::SupplyLoss));
    ASSERT(e.node_state != MC_STATUS_WAIT_DRIVER);

    /* A further sample with the mask still zero emits nothing */
    const fly_loop::Effects e2 = effects_for(recovery, state, &sb, &hb, &pb, 3000);
    ASSERT(!has_effect(e2, fly_loop::EffectKind::SupplyLoss));
    return 0;
}

static int test_cadence_and_quiet_sample(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;

    /* Inside the 1 s cadence: nothing runs, nothing advances */
    fly_loop::Facts facts = idle_ready();
    facts.supply_lost_mask = 0x01;
    const fly_loop::Effects e0 = effects_for(facts, state, &sb, &hb, &pb, 500);
    ASSERT(!has_effect(e0, fly_loop::EffectKind::SupplyLoss));
    ASSERT(state.last_check_ms == 0);

    /* First real sample, mask zero: nothing emitted, state untouched */
    const fly_loop::Effects e1 = effects_for(idle_ready(), state, &sb, &hb, &pb, 1000);
    ASSERT(!has_effect(e1, fly_loop::EffectKind::SupplyLoss));
    ASSERT(state.last_check_ms == 1000);
    ASSERT(!state.supply_lost);
    return 0;
}

/* FL5: DIAG is ordered before playback, sine and homing poll, and only
 * runs while homing is idle. */

static int test_guard_order_and_idle(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_latch_mask = 0x02;
    facts.axis_running_mask = 0x02;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);

    ASSERT(effect_at(e, 0) == (uint8_t)fly_loop::EffectKind::DiagAbortAxes);
    ASSERT(effect_at(e, 1) == (uint8_t)fly_loop::EffectKind::DiagStopGenerators);
    ASSERT(effect_at(e, 2) == (uint8_t)fly_loop::EffectKind::DiagInvalidateHomes);
    ASSERT(effect_at(e, 3) == (uint8_t)fly_loop::EffectKind::DiagFault);
    ASSERT(effect_at(e, 4) == (uint8_t)fly_loop::EffectKind::PlaybackPoll);
    ASSERT(effect_at(e, 5) == (uint8_t)fly_loop::EffectKind::SinePoll);
    ASSERT(effect_at(e, 6) == (uint8_t)fly_loop::EffectKind::TmcPoll);
    ASSERT(effect_at(e, 7) == (uint8_t)fly_loop::EffectKind::HomingPoll);
    ASSERT(!has_effect(e, fly_loop::EffectKind::SupplyLoss));

    /* A DIAG mask while homing is busy: no abort, no TMC poll. */
    fly_loop::State state2;
    fly_node::Heartbeat sb2, hb2, pb2;
    fly_loop::Facts busy = idle_ready();
    busy.homing_busy = true;
    busy.diag_latch_mask = 0x02;
    busy.axis_running_mask = 0x02;
    const fly_loop::Effects e2 =
        effects_for(busy, state2, &sb2, &hb2, &pb2);
    ASSERT(!has_effect(e2, fly_loop::EffectKind::DiagAbortAxes));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::DiagStopGenerators));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::DiagInvalidateHomes));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::DiagFault));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::TmcPoll));
    return 0;
}

/* FL6: guard hit aborts that mask, stops playback and sine, cancels span,
 * invalidates those homes, and faults. Position is not read. */

static int test_guard_hit(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_latch_mask = 0x02;   /* axis 1 */
    facts.axis_running_mask = 0x02;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(e.effects[0].mask == 0x02);   /* abort mask */
    ASSERT(e.effects[2].mask == 0x02);   /* invalidate mask */
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagAbortAxes, 0x02));
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagStopGenerators));
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagInvalidateHomes, 0x02));
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagFault));
    ASSERT(e.node_state == MC_STATUS_FAULT);
    /* No position effect exists anywhere in the list. */
    for (uint8_t i = 0; i < e.count; ++i) {
        ASSERT(e.effects[i].kind != fly_loop::EffectKind::ReinitTmcBegin);
    }
    return 0;
}

/* FL7: bootloader pending leaves the BootloaderStep effect alone. */

static int test_bootloader_pending(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.bootloader_pending = true;
    facts.diag_latch_mask = 0x01;
    facts.reinit_requested = true;
    facts.board_id = 2;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(e.count == 1);
    ASSERT(e.effects[0].kind == fly_loop::EffectKind::BootloaderStep);
    ASSERT(e.node_state == facts.current_state);
    return 0;
}

/* FL8: reinit returns abort-homing, stop all axes, disable all axes, TMC
 * begin. Node state is IDLE only when begin reports every driver ready. */

static int test_reinit(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.reinit_requested = true;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    for (uint8_t i = 0; i + 3 < e.count; ++i) {
        if (e.effects[i].kind == fly_loop::EffectKind::ReinitAbortHoming) {
            ASSERT(e.effects[i + 1].kind == fly_loop::EffectKind::ReinitStopAllAxes);
            ASSERT(e.effects[i + 2].kind == fly_loop::EffectKind::ReinitDisableAllAxes);
            ASSERT(e.effects[i + 3].kind == fly_loop::EffectKind::ReinitTmcBegin);
            break;
        }
    }
    ASSERT(has_effect(e, fly_loop::EffectKind::ReinitAbortHoming));
    ASSERT(has_effect(e, fly_loop::EffectKind::ReinitStopAllAxes));
    ASSERT(has_effect(e, fly_loop::EffectKind::ReinitDisableAllAxes));
    ASSERT(has_effect(e, fly_loop::EffectKind::ReinitTmcBegin));
    ASSERT(fly_loop::reinit_state(fly_loop::kTmcAll) == MC_STATUS_IDLE);
    ASSERT(fly_loop::reinit_state(fly_loop::kTmcAll & ~0x01u) == MC_STATUS_WAIT_DRIVER);
    return 0;
}

/* FL9: board_id < 0 resets all three heartbeats; nothing is sent. */

static int test_heartbeats_reset(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_node::heartbeat_status(&sb, 2, 7, 100);  /* some state from before */
    fly_loop::Facts facts = idle_ready();
    facts.board_id = -1;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(has_effect(e, fly_loop::EffectKind::HeartbeatReset));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatStatusSend));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatHealthSend));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatPositionSend));
    ASSERT(sb.board_id == -1);
    ASSERT(hb.board_id == -1);
    ASSERT(pb.board_id == -1);
    return 0;
}

/* FL10: board_id >= 0 sends follow the existing fly_node heartbeat functions. */

static int test_heartbeats_send(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.board_id = 1;
    /* First poll: status is due on assignment (state change); health and
     * position wait out their phase offsets, exactly like the live loop. */
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb, 100000);
    ASSERT(has_effect(e, fly_loop::EffectKind::HeartbeatStatusSend));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatHealthSend));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatPositionSend));
    ASSERT(!has_effect(e, fly_loop::EffectKind::HeartbeatReset));

    /* After the phase offsets elapse: health and position are due, status is
     * not (the state did not change and the period has not elapsed). */
    const fly_loop::Effects e2 =
        effects_for(facts, state, &sb, &hb, &pb, 100600);
    ASSERT(has_effect(e2, fly_loop::EffectKind::HeartbeatHealthSend));
    ASSERT(has_effect(e2, fly_loop::EffectKind::HeartbeatPositionSend));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::HeartbeatStatusSend));
    return 0;
}

/* FL11: derive runs after the frame effects; a home that start accepted is
 * HOMING at the end of the iteration. */

static int test_derive_home_accepted(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.homing_busy = true;  /* start accepted: homing holds the axes */
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(!has_effect(e, fly_loop::EffectKind::TmcPoll));
    ASSERT(e.node_state == MC_STATUS_HOMING);
    return 0;
}

/* FL12: a home that start rejected leaves the previous state. */

static int test_derive_home_rejected(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.current_state = MC_STATUS_HOLDING;  /* previous, untouched */
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(e.node_state == MC_STATUS_HOLDING);
    return 0;
}

/* FL13: a guard fault is still FAULT after derive. */

static int test_derive_guard_fault(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_latch_mask = 0x01;
    facts.axis_running_mask = 0x01;
    facts.current_state = MC_STATUS_HOLDING;  /* derive alone would keep HOLDING */
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb);
    ASSERT(e.node_state == MC_STATUS_FAULT);
    return 0;
}

/* FL14: a held DIAG requests one DRV_STATUS sample at the 1 s mark and does
 * not trip yet. */

static int test_thermal_sample_request(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x02;

    const fly_loop::Effects e0 = effects_for(facts, state, &sb, &hb, &pb, 500);
    ASSERT(!has_effect(e0, fly_loop::EffectKind::ThermalSample));
    ASSERT(!e0.thermal_latched);

    const fly_loop::Effects e1 = effects_for(facts, state, &sb, &hb, &pb, 1500);
    ASSERT(has_effect(e1, fly_loop::EffectKind::ThermalSample, 0x02));
    ASSERT(!has_effect(e1, fly_loop::EffectKind::ThermalDecelerate));
    ASSERT(!e1.thermal_latched);
    return 0;
}

/* FL15: after the sample the next poll trips the whole board and drops every
 * normal poll effect. */

static int test_thermal_trip(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x02;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 1000),
                      fly_loop::EffectKind::ThermalSample));

    fly_precaution::thermal_sample(&state.thermal, 0x02, 0x00, 0x0F);
    facts.axis_running_mask = 0x02;  // still moving: decelerate, no disable yet
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb, 1001);
    ASSERT(has_effect(e, fly_loop::EffectKind::ThermalDecelerate, 0x0F));
    ASSERT(!has_effect(e, fly_loop::EffectKind::ThermalDisableDrivers));
    ASSERT(has_effect(e, fly_loop::EffectKind::ThermalStopGenerators));
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagInvalidateHomes, 0x0F));
    ASSERT(has_effect(e, fly_loop::EffectKind::DiagFault));
    ASSERT(!has_effect(e, fly_loop::EffectKind::PlaybackPoll));
    ASSERT(!has_effect(e, fly_loop::EffectKind::TmcPoll));
    ASSERT(!has_effect(e, fly_loop::EffectKind::ReinitTmcBegin));
    ASSERT(e.thermal_latched);
    ASSERT(e.thermal_trip);
    ASSERT(e.thermal_kind == fly_precaution::ThermalKind::Thermal);
    ASSERT(e.node_state == MC_STATUS_FAULT);
    return 0;
}

/* FL17: once the decelerating stop reaches standstill the drivers are
 * disabled once to remove the heat. */

static int test_thermal_disable_after_stop(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x01;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    effects_for(facts, state, &sb, &hb, &pb, 1000);
    fly_precaution::thermal_sample(&state.thermal, 0x01, 0x00, 0x0F);

    facts.axis_running_mask = 0x01;
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 1001),
                      fly_loop::EffectKind::ThermalDecelerate));

    facts.axis_running_mask = 0;
    const fly_loop::Effects e =
        effects_for(facts, state, &sb, &hb, &pb, 1100);
    ASSERT(has_effect(e, fly_loop::EffectKind::ThermalDisableDrivers));
    ASSERT(!has_effect(e, fly_loop::EffectKind::ThermalDecelerate));
    ASSERT(state.thermal.drivers_disabled);

    const fly_loop::Effects e2 =
        effects_for(facts, state, &sb, &hb, &pb, 1200);
    ASSERT(!has_effect(e2, fly_loop::EffectKind::ThermalDisableDrivers));
    return 0;
}

/* FL16: the latch survives with DIAG clear and emits no second trip. */

static int test_thermal_stays_latched(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x01;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    effects_for(facts, state, &sb, &hb, &pb, 1000);
    fly_precaution::thermal_sample(&state.thermal, 0x00, 0x01, 0x0F);
    ASSERT(effects_for(facts, state, &sb, &hb, &pb, 1001).thermal_latched);

    facts.diag_present_mask = 0;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb, 9000);
    ASSERT(e.thermal_latched);
    ASSERT(!has_effect(e, fly_loop::EffectKind::ThermalDecelerate));
    ASSERT(!has_effect(e, fly_loop::EffectKind::PlaybackPoll));
    ASSERT(e.node_state == MC_STATUS_FAULT);
    return 0;
}

/* FL18: a DIAG held during homing is still sampled. A non-thermal result is
 * the endstop (no trip, re-armed); a thermal result trips even during the
 * search. */

static int test_thermal_homing_reads_flags(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.homing_busy = true;
    facts.diag_present_mask = 0x01;

    ASSERT(!has_effect(effects_for(facts, state, &sb, &hb, &pb, 0),
                       fly_loop::EffectKind::ThermalSample));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 1000),
                      fly_loop::EffectKind::ThermalSample));

    fly_precaution::thermal_sample(&state.thermal, 0x00, 0x00, 0x0F);
    const fly_loop::Effects e1 = effects_for(facts, state, &sb, &hb, &pb, 1001);
    ASSERT(!e1.thermal_latched);
    ASSERT(!has_effect(e1, fly_loop::EffectKind::ThermalDecelerate));

    /* Still held: the sample is re-armed, not latched as an endstop. */
    ASSERT(!has_effect(effects_for(facts, state, &sb, &hb, &pb, 1500),
                       fly_loop::EffectKind::ThermalSample));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 2001),
                      fly_loop::EffectKind::ThermalSample));

    /* A real OT during the search trips. */
    fly_precaution::thermal_sample(&state.thermal, 0x01, 0x00, 0x0F);
    const fly_loop::Effects e2 = effects_for(facts, state, &sb, &hb, &pb, 2002);
    ASSERT(e2.thermal_latched);
    ASSERT(e2.thermal_trip);
    ASSERT(e2.thermal_kind == fly_precaution::ThermalKind::Thermal);
    ASSERT(e2.node_state == MC_STATUS_FAULT);
    return 0;
}

/* FL19: decelerate on every iteration while any axis runs; disable only when
 * all four are stopped. */

static int test_thermal_waits_for_all_stopped(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x01;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    effects_for(facts, state, &sb, &hb, &pb, 1000);

    facts.axis_running_mask = 0x04;  // axis 2 still moving
    fly_precaution::thermal_sample(&state.thermal, 0x01, 0x00, 0x0F, 0x00);
    const fly_loop::Effects e1 = effects_for(facts, state, &sb, &hb, &pb, 1001);
    ASSERT(has_effect(e1, fly_loop::EffectKind::ThermalDecelerate, 0x0F));
    ASSERT(!has_effect(e1, fly_loop::EffectKind::ThermalDisableDrivers));

    const fly_loop::Effects e2 = effects_for(facts, state, &sb, &hb, &pb, 1100);
    ASSERT(has_effect(e2, fly_loop::EffectKind::ThermalDecelerate));
    ASSERT(!has_effect(e2, fly_loop::EffectKind::ThermalDisableDrivers));

    facts.axis_running_mask = 0;
    const fly_loop::Effects e3 = effects_for(facts, state, &sb, &hb, &pb, 1200);
    ASSERT(has_effect(e3, fly_loop::EffectKind::ThermalDisableDrivers));
    ASSERT(!has_effect(e3, fly_loop::EffectKind::ThermalDecelerate));
    return 0;
}

/* FL20: a re-init request cannot clear or bypass the thermal latch. */

static int test_thermal_blocks_reinit(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x01;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    effects_for(facts, state, &sb, &hb, &pb, 1000);
    fly_precaution::thermal_sample(&state.thermal, 0x01, 0x00, 0x0F, 0x00);
    ASSERT(effects_for(facts, state, &sb, &hb, &pb, 1001).thermal_latched);

    facts.diag_present_mask = 0;
    facts.reinit_requested = true;
    const fly_loop::Effects e = effects_for(facts, state, &sb, &hb, &pb, 2000);
    ASSERT(!has_effect(e, fly_loop::EffectKind::ReinitTmcBegin));
    ASSERT(!has_effect(e, fly_loop::EffectKind::ReinitAbortHoming));
    ASSERT(e.thermal_latched);
    return 0;
}

/* FL21: the DRV_STATUS poll is one axis per 250 ms, round-robin over the
 * ready drivers. */

static int test_tmc_status_round_robin(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();

    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 0),
                      fly_loop::EffectKind::TmcStatusPoll, 0x01));
    ASSERT(!has_effect(effects_for(facts, state, &sb, &hb, &pb, 100),
                       fly_loop::EffectKind::TmcStatusPoll));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 250),
                      fly_loop::EffectKind::TmcStatusPoll, 0x02));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 500),
                      fly_loop::EffectKind::TmcStatusPoll, 0x04));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 750),
                      fly_loop::EffectKind::TmcStatusPoll, 0x08));
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 1000),
                      fly_loop::EffectKind::TmcStatusPoll, 0x01));

    /* A missing driver is skipped, not polled. */
    fly_loop::State s2;
    fly_node::Heartbeat sb2, hb2, pb2;
    fly_loop::Facts f2 = idle_ready();
    f2.tmc_ready = 0x0B;  // axes 0, 1, 3
    ASSERT(has_effect(effects_for(f2, s2, &sb2, &hb2, &pb2, 0),
                      fly_loop::EffectKind::TmcStatusPoll, 0x01));
    ASSERT(has_effect(effects_for(f2, s2, &sb2, &hb2, &pb2, 250),
                      fly_loop::EffectKind::TmcStatusPoll, 0x02));
    ASSERT(has_effect(effects_for(f2, s2, &sb2, &hb2, &pb2, 500),
                      fly_loop::EffectKind::TmcStatusPoll, 0x08));
    ASSERT(has_effect(effects_for(f2, s2, &sb2, &hb2, &pb2, 750),
                      fly_loop::EffectKind::TmcStatusPoll, 0x01));
    return 0;
}

/* FL22 (todo/15, bench 27 Dec): a held DIAG with clean, valid registers is a
 * broken DIAG connection (jumper/wiring), reported as a suspect — never a
 * trip, never latched — and the suspect clears when the line goes low. */
static int test_thermal_clean_diag_reports_suspect(void) {
    fly_loop::State state;
    fly_node::Heartbeat sb, hb, pb;
    fly_loop::Facts facts = idle_ready();
    facts.diag_present_mask = 0x01;
    effects_for(facts, state, &sb, &hb, &pb, 0);
    ASSERT(has_effect(effects_for(facts, state, &sb, &hb, &pb, 1000),
                      fly_loop::EffectKind::ThermalSample));
    fly_precaution::thermal_sample(&state.thermal, 0x00, 0x00, 0x01, 0x00);
    const fly_loop::Effects e1 = effects_for(facts, state, &sb, &hb, &pb, 1001);
    ASSERT(!e1.thermal_latched);
    ASSERT(!e1.thermal_trip);
    ASSERT(has_effect(e1, fly_loop::EffectKind::DiagSuspectSet, 0x01));
    ASSERT(!has_effect(e1, fly_loop::EffectKind::ThermalDecelerate));
    ASSERT(!has_effect(e1, fly_loop::EffectKind::ThermalDisableDrivers));

    facts.diag_present_mask = 0;
    const fly_loop::Effects e2 = effects_for(facts, state, &sb, &hb, &pb, 2000);
    ASSERT(has_effect(e2, fly_loop::EffectKind::DiagSuspectClear, 0x01));
    ASSERT(!e2.thermal_latched);
    return 0;
}

static int reg_fl1 = add_test("FL1", test_loss_edge);
static int reg_fl2 = add_test("FL2", test_busy_emits_nothing);
static int reg_fl3 = add_test("FL3", test_recovery_clears_lost);
static int reg_fl4 = add_test("FL4", test_cadence_and_quiet_sample);
static int reg_fl5 = add_test("FL5", test_guard_order_and_idle);
static int reg_fl6 = add_test("FL6", test_guard_hit);
static int reg_fl7 = add_test("FL7", test_bootloader_pending);
static int reg_fl8 = add_test("FL8", test_reinit);
static int reg_fl9 = add_test("FL9", test_heartbeats_reset);
static int reg_fl10 = add_test("FL10", test_heartbeats_send);
static int reg_fl11 = add_test("FL11", test_derive_home_accepted);
static int reg_fl12 = add_test("FL12", test_derive_home_rejected);
static int reg_fl13 = add_test("FL13", test_derive_guard_fault);
static int reg_fl14 = add_test("FL14", test_thermal_sample_request);
static int reg_fl15 = add_test("FL15", test_thermal_trip);
static int reg_fl16 = add_test("FL16", test_thermal_stays_latched);
static int reg_fl17 = add_test("FL17", test_thermal_disable_after_stop);
static int reg_fl18 = add_test("FL18", test_thermal_homing_reads_flags);
static int reg_fl19 = add_test("FL19", test_thermal_waits_for_all_stopped);
static int reg_fl20 = add_test("FL20", test_thermal_blocks_reinit);
static int reg_fl21 = add_test("FL21", test_tmc_status_round_robin);
static int reg_fl22 = add_test("FL22", test_thermal_clean_diag_reports_suspect);

}  // namespace
