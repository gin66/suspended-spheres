#include "can_node.h"

#include <Arduino.h>
#include <hardware/clocks.h>
#include <hardware/irq.h>
#include <hardware/pio.h>
#include <hardware/timer.h>
#include <pico/multicore.h>
#include <pico/stdlib.h>
#include <pico/unique_id.h>

#include "board_pins.h"
#include "can_core.h"
#include "homing.h"
#include "homing_ctrl.h"
#include "motion_core.h"
#include "playback.h"
#include "stepper_axes.h"
#include "tmc2209.h"
#include "fly_node.h"

#ifndef SS_FW_VERSION
#define SS_FW_VERSION "0.1.0"
#endif
#ifndef SS_BUILD_ID
#define SS_BUILD_ID 0
#endif

extern "C" {
#include "can2040.h"
}

namespace can_node {
namespace {

constexpr uint8_t kQueueLength = 16;
constexpr uint32_t kBitrate = 1000000;

struct can2040 cbus;
Frame queue[kQueueLength];
volatile uint8_t head = 0;
volatile uint8_t tail = 0;
volatile uint32_t rx_count = 0;
volatile uint32_t tx_count = 0;
volatile uint32_t error_count = 0;
volatile uint32_t drop_count = 0;
volatile bool ready_flag = false;

uint8_t own_flash_id[8] = {};
uint8_t own_uuid[MC_UUID_LEN] = {};
mc_version_t own_version = {};
volatile bool disc_pending = false;
volatile uint32_t disc_due_us = 0;
volatile bool version_pending = false;
volatile uint32_t version_due_us = 0;

/* Identity and map policy. The IRQ updates the board id and the re-identify
 * latch; tick() installs POSMAP/GEOMETRY. The queries live in lib/can_core
 * (doc/todo/hostgate-10). */
can_core::State s_node;

volatile bool s_posmap_pending = false;
volatile uint8_t s_posmap_data[8];

/* Drum calibration: one PARAM/DRUM frame.  The IRQ copies; tick() converts
 * and applies, so the ACK path stays short. */
volatile bool s_drum_pending = false;
volatile uint8_t s_drum_data[8];
volatile bool s_motion_pending = false;
volatile uint8_t s_motion_data[8];
volatile bool s_home_a_pending = false;
volatile uint8_t s_home_a_data[8];
volatile bool s_home_b_pending = false;
volatile uint8_t s_home_b_data[8];
volatile bool s_jog_pending = false;
volatile uint8_t s_jog_data[8];
/* Panel motion values; explicit fallbacks until the frames arrive. */
uint32_t s_motion_max_steps_s = MC_DEFAULT_MAX_STEPS_S;
int32_t s_motion_v_max_um_s = MC_DEFAULT_V_MAX_UM_S;
int32_t s_motion_a_max_um_s2 = MC_DEFAULT_A_MAX_UM_S2;

/* DIR-pin polarity: one PARAM/DIRPOL frame. The IRQ copies; tick() unpacks
 * and applies the per-axis polarity, so the ACK path stays short. */
volatile bool s_dirpol_pending = false;
volatile uint8_t s_dirpol_data[8];

/* Span clear (thread exchange): one PARAM/SPAN_CLEAR frame. The IRQ copies;
 * tick() retires the axis's RAM span count, so the ACK path stays short. */
volatile bool s_spanclear_pending = false;
volatile uint8_t s_spanclear_data[8];

volatile bool s_geometry_pending = false;
volatile uint8_t s_geometry_data[8];
volatile bool s_geometry_l_pending = false;
volatile uint8_t s_geometry_l_data[8];

void parse_version(void) {
    (void)mc_version_stamp(SS_FW_VERSION, (uint32_t)SS_BUILD_ID,
#ifdef SS_FW_DIRTY
                           1,
#else
                           0,
#endif
                           &own_version);
}

/* The ACK must be armed within about 7 µs at 1 Mbit/s. These two run inside
 * the can2040 IRQ, so they stay in RAM with can2040 itself. */
void __not_in_flash_func(on_can)(struct can2040*, uint32_t notify,
                                 struct can2040_msg* msg) {
    if (notify == CAN2040_NOTIFY_RX) {
        rx_count++;
        const uint16_t id = (uint16_t)msg->id;

        const can_core::Decision d =
            can_core::classify(id, msg->dlc, msg->data, s_node, own_uuid);

        switch (d.action) {
            case can_core::Action::RequestDisc:
                /* The addressing document staggers advertisements by up to
                 * 9 ms so unidentified boards do not all answer at once. */
                disc_due_us = time_us_32() + 1000u * d.stagger_ms;
                disc_pending = true;
                break;
            case can_core::Action::Assigned:
                s_node.board_id = d.board_id;
                disc_pending = false;
                break;
            case can_core::Action::ScheduleVersion: {
                /* One response per request.  A query to field 127 reaches
                 * every board; field 127 is not copied into the response. */
                version_due_us = time_us_32() + 1000u * d.stagger_ms;
                version_pending = true;
                break;
            }
            case can_core::Action::CopyPosmap:
                /* Copy only; tick() validates and applies it outside the IRQ. */
                for (uint8_t i = 0; i < 8; i++)
                    s_posmap_data[i] = msg->data[i];
                s_posmap_pending = true;
                break;
            case can_core::Action::CopyDrum:
                for (uint8_t i = 0; i < 8; i++)
                    s_drum_data[i] = msg->data[i];
                s_drum_pending = true;
                break;
            case can_core::Action::CopyMotion:
                for (uint8_t i = 0; i < 8; i++) s_motion_data[i] = msg->data[i];
                s_motion_pending = true;
                break;
            case can_core::Action::CopyHomeA:
                for (uint8_t i = 0; i < 8; i++) s_home_a_data[i] = msg->data[i];
                s_home_a_pending = true;
                break;
            case can_core::Action::CopyHomeB:
                for (uint8_t i = 0; i < 8; i++) s_home_b_data[i] = msg->data[i];
                s_home_b_pending = true;
                break;
            case can_core::Action::CopyJog:
                for (uint8_t i = 0; i < 8; i++) s_jog_data[i] = msg->data[i];
                s_jog_pending = true;
                break;
            case can_core::Action::CopyDirpol:
                for (uint8_t i = 0; i < 8; i++)
                    s_dirpol_data[i] = msg->data[i];
                s_dirpol_pending = true;
                break;
            case can_core::Action::CopySpanClear:
                for (uint8_t i = 0; i < 8; i++)
                    s_spanclear_data[i] = msg->data[i];
                s_spanclear_pending = true;
                break;
            case can_core::Action::CopyGeometry:
                for (uint8_t i = 0; i < 8; i++)
                    s_geometry_data[i] = msg->data[i];
                s_geometry_pending = true;
                break;
            case can_core::Action::CopyGeometryL:
                for (uint8_t i = 0; i < 8; i++)
                    s_geometry_l_data[i] = msg->data[i];
                s_geometry_l_pending = true;
                break;
            case can_core::Action::Reidentify:
                /* The master reboots into an empty node table, or has a board
                 * ID it cannot map. Dropping the RAM ID here, in the receive
                 * path, lets the ASK that follows re-discover this board. The
                 * main loop stops the axes. */
                s_node.board_id = -1;
                disc_pending = false;
                s_node.reidentify_requested = true;
                break;
            case can_core::Action::None:
                break;
        }

        /* Drop the type-0 traffic of the other 119 positions and the
         * parameter frames here, before the queue. */
        if (!d.queue) return;

        uint8_t next = (uint8_t)((head + 1) % kQueueLength);
        if (next == tail) {
            drop_count++;
            return;
        }
        queue[head].id = id;
        queue[head].dlc = msg->dlc > 8 ? 8 : msg->dlc;
        for (uint8_t i = 0; i < 8; i++) {
            queue[head].data[i] = msg->data[i];
        }
        __dmb();
        head = next;
    } else if (notify == CAN2040_NOTIFY_TX) {
        tx_count++;
    } else {
        error_count++;
    }
}

void __not_in_flash_func(pio1_irq)() {
    can2040_pio_irq_handler(&cbus);
}

}  // namespace

void begin() {
    if (get_core_num() != 1) {
        panic("can_node::begin must run on core 1");
    }

    can2040_setup(&cbus, 1);

    // can2040 uses raw PIO registers and does not claim its state machines.
    // Claim all four so FastAccelStepper's allocator cannot reuse the block.
    for (uint sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++) {
        pio_sm_claim(pio1, sm);
    }

    pico_unique_board_id_t uid;
    pico_get_unique_board_id(&uid);
    for (uint8_t i = 0; i < 8; i++) {
        own_flash_id[i] = uid.id[i];
    }
    mc_uuid_from_flash_id(own_flash_id, own_uuid);
    parse_version();

    can2040_callback_config(&cbus, on_can);
    irq_set_exclusive_handler(PIO1_IRQ_0, pio1_irq);
    irq_set_priority(PIO1_IRQ_0, 1);
    irq_set_enabled(PIO1_IRQ_0, true);

    can2040_start(&cbus, clock_get_hz(clk_sys), kBitrate, board::kCanRxPin,
                  board::kCanTxPin);

    __dmb();
    ready_flag = true;
}

bool ready() {
    return ready_flag;
}

bool poll(Frame* out) {
    if (tail == head) {
        return false;
    }
    __dmb();
    *out = queue[tail];
    tail = (uint8_t)((tail + 1) % kQueueLength);
    return true;
}

can_core::State& state() { return s_node; }

bool send(uint16_t id, const uint8_t data[8], uint8_t dlc) {
    struct can2040_msg msg;
    msg.id = id;
    msg.dlc = dlc > 8 ? 8 : dlc;
    for (uint8_t i = 0; i < 8; i++) {
        msg.data[i] = i < msg.dlc ? data[i] : 0;
    }
    return can2040_transmit(&cbus, &msg) == 0;
}

void apply_posmap(void) {
    if (!s_posmap_pending) return;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; i++) data[i] = s_posmap_data[i];
    __dmb();
    s_posmap_pending = false;

    mc_posmap_t map;
    if (mc_unpack_param_posmap(data, 8, &map) != 0) return;
    can_core::set_posmap(s_node, map);
    /* The show engine has its own copy; keep it in step with the RX filter. */
    playback::set_posmap(map);
}

void apply_motion(void) {
    if (!s_motion_pending) return;
    __dmb();
    s_motion_pending = false;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) data[i] = s_motion_data[i];
    mc_motion_param_t m;
    if (mc_unpack_param_motion(data, 8, &m) != 0) return;
    s_motion_max_steps_s = m.max_steps_s;
    s_motion_v_max_um_s = (int32_t)m.v_max_mm_s * 1000;
    s_motion_a_max_um_s2 = (int32_t)m.a_max_0p01m_s2 * 10000;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        mc_set_axis_motion_limits(i, s_motion_max_steps_s,
                                  s_motion_v_max_um_s, s_motion_a_max_um_s2);
    }
}

void apply_home_a(void) {
    if (!s_home_a_pending) return;
    __dmb();
    s_home_a_pending = false;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) data[i] = s_home_a_data[i];
    mc_home_a_t h;
    if (mc_unpack_param_home_a(data, 8, &h) != 0) return;
    homing_ctrl.defaults.pre_down_mm = (int32_t)h.pre_down_mm;
    homing_ctrl.defaults.crawl_mm = (int32_t)h.crawl_mm;
    homing_ctrl.defaults.crawl_speed_0p1mm_s = h.crawl_speed_0p1mm_s;
}

void apply_home_b(void) {
    if (!s_home_b_pending) return;
    __dmb();
    s_home_b_pending = false;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) data[i] = s_home_b_data[i];
    mc_home_b_t h;
    if (mc_unpack_param_home_b(data, 8, &h) != 0) return;
    homing_ctrl.defaults.settle_mm = (int32_t)h.post_down_mm;
    homing_ctrl.defaults.backoff_mm = (int32_t)h.pos0_mm;
}

void apply_jog(void) {
    if (!s_jog_pending) return;
    __dmb();
    s_jog_pending = false;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) data[i] = s_jog_data[i];
    mc_jog_param_t j;
    if (mc_unpack_param_jog(data, 8, &j) != 0) return;
    fly_node::PanelMotionConfig c;
    c.jog_margin_mm = j.jog_margin_mm;
    c.jog_distance_mm = j.jog_distance_mm;
    c.jog_speed_mm_s = j.jog_speed_mm_s;
    c.move_to_duration_ms = j.move_to_duration_ms;
    fly_node::set_panel_motion_config(c);
}

void apply_drum(void) {
    if (!s_drum_pending) return;
    __dmb();
    s_drum_pending = false;

    uint8_t data[8];
    for (uint8_t i = 0; i < 8; ++i) data[i] = s_drum_data[i];
    uint16_t circ[MC_AXES_PER_NODE];
    if (mc_unpack_param_drum(data, 8, circ) != 0) return;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        mc_set_axis_motion(i, circ[i], tmc2209::microsteps(i),
                           s_motion_max_steps_s, s_motion_v_max_um_s,
                           s_motion_a_max_um_s2);
    }
}

void apply_dirpol(void) {
    if (!s_dirpol_pending) return;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; i++) data[i] = s_dirpol_data[i];
    __dmb();
    s_dirpol_pending = false;

    mc_dirpol_t d;
    if (mc_unpack_param_dirpol(data, 8, &d) != 0) return;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        stepper_axes::setDirPolarity(
            (uint8_t)i, d.inverted[i] == MC_DIR_INVERTED);
    }
}

/* Thread exchange (NFR-MAINT-002): retire one axis's RAM span count.  The
 * node stops capping a home at the retired count and holds the axis at no
 * range until a new double home (FR-MOT-017); the panel pushes the no-range
 * geometry behind this frame.  No new search cap is chosen here. */
void apply_spanclear(void) {
    if (!s_spanclear_pending) return;
    uint8_t data[8];
    for (uint8_t i = 0; i < 8; i++) data[i] = s_spanclear_data[i];
    __dmb();
    s_spanclear_pending = false;

    uint8_t axis = 0;
    if (mc_unpack_span_clear(data, 8, &axis) != 0) return;
    homing::setSpanTurns(homing_ctrl, axis, 0);
}

void apply_geometry(void) {
    bool changed = false;
    if (s_geometry_pending) {
        uint8_t data[8];
        for (uint8_t i = 0; i < 8; ++i) data[i] = s_geometry_data[i];
        __dmb();
        s_geometry_pending = false;
        if (can_core::apply_geometry(s_node, data)) changed = true;
    }
    if (s_geometry_l_pending) {
        uint8_t data[8];
        for (uint8_t i = 0; i < 8; ++i) data[i] = s_geometry_l_data[i];
        __dmb();
        s_geometry_l_pending = false;
        if (can_core::apply_geometry_l(s_node, data)) changed = true;
    }
    if (changed) {
        playback::set_geometry(s_node.geometry.top_margin_0p1mm,
                               s_node.geometry.l_min_0p1mm);
    }
}

void tick() {
    apply_posmap();
    apply_motion();
    apply_drum();
    apply_home_a();
    apply_home_b();
    apply_jog();
    apply_dirpol();
    apply_spanclear();
    apply_geometry();
    if (version_pending) {
        int bid = s_node.board_id;
        if (can_core::due(time_us_32(), version_due_us)) {
            uint8_t payload[8];
            if (bid >= 0 && mc_pack_version_rsp(&own_version, payload) == 0) {
                int id = mc_id_make(bid, MC_TYPE_VERSION_RSP);
                if (id >= 0 &&
                    send((uint16_t)id, payload, 8)) {
                    version_pending = false;
                }
            } else {
                version_pending = false;
            }
        }
    }

    if (!disc_pending || s_node.board_id >= 0) {
        return;
    }
    if (!can_core::due(time_us_32(), disc_due_us)) {
        return;
    }

    uint8_t payload[8];
    mc_pack_uuid(own_uuid, payload);
    if (send((uint16_t)mc_id_make(0, MC_TYPE_DISC), payload, 8)) {
        disc_pending = false;
    } else {
        disc_due_us = time_us_32() + 1000u * can_core::kSendRetryMs;
    }
}

Stats stats() {
    // The counters are updated by the core 1 IRQ and read here on core 0.
    // Each 32-bit read is atomic; the four values need not share an instant.
    Stats s;
    s.rx = rx_count;
    s.tx = tx_count;
    s.error = error_count;
    s.dropped = drop_count;
    return s;
}

}  // namespace can_node
