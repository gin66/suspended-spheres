#include "can_core.h"

namespace can_core {

namespace {
/* Keep the IRQ classify path free of libgcc division calls (they live in
 * flash). Inputs are small bytes: uuid byte <= 255, board id <= 29. */
uint32_t mod10_ram(uint32_t v) {
    while (v >= 10u) v -= 10u;
    return v;
}
}  // namespace

int assigned_board_id(const State& state) { return state.board_id; }

int MC_RAM_FUNC(motor_for_field)(const State& state, int field) {
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (state.position_field[i] == field) return (int)i;
    }
    return -1;
}

bool MC_RAM_FUNC(owns_motion_field)(const State& state, int field) {
    return motor_for_field(state, field) >= 0;
}

int position_for_axis(const State& state, int axis) {
    if (axis < 0 || axis >= MC_AXES_PER_NODE) return -1;
    return (int)state.position[axis];
}

const mc_geometry_t& geometry(const State& state) { return state.geometry; }

bool take_reidentify_request(State& state) {
    if (!state.reidentify_requested) return false;
    state.reidentify_requested = false;
    return true;
}

void set_posmap(State& state, const mc_posmap_t& map) {
    int16_t field[MC_AXES_PER_NODE];
    posmap_fields(map, field);
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        state.position[i] = map.position[i];
        state.position_field[i] = field[i];
    }
}

bool apply_geometry(State& state, const uint8_t data[8]) {
    return mc_unpack_geometry(data, 8, &state.geometry) == 0;
}

bool apply_geometry_l(State& state, const uint8_t data[8]) {
    mc_position_bits_t b;
    if (mc_unpack_position_bits(data, &b) != 0 ||
        b.sub != MC_PARAM_GEOMETRY_L) {
        return false;
    }
    state.geometry.l_axis_0p1mm[0] = (uint16_t)b.axis0;
    state.geometry.l_axis_0p1mm[1] = (uint16_t)b.axis1;
    state.geometry.l_axis_0p1mm[2] = (uint16_t)b.axis2;
    state.geometry.l_axis_0p1mm[3] = (uint16_t)b.axis3;
    return true;
}

void posmap_fields(const mc_posmap_t& map,
                   int16_t field[MC_AXES_PER_NODE]) {
    if (field == nullptr) {
        return;
    }
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        field[i] = map.position[i] == MC_POS_UNASSIGNED
                       ? (int16_t)-1
                       : (int16_t)mc_position_field(map.position[i]);
    }
}

int32_t drum_steps_per_mm_q16(uint16_t circumference_0p1mm) {
    int32_t q =
        mc_steps_per_mm_q16_from_circumference_0p1mm(circumference_0p1mm);
    if (q == 0) {
        q = MC_STEPS_PER_MM_Q16;
    }
    return q;
}

bool due(uint32_t now_us, uint32_t at_us) {
    return (int32_t)(now_us - at_us) >= 0;
}

Decision MC_RAM_FUNC(classify)(uint16_t id, uint8_t dlc,
                              const uint8_t data[8], const State& state,
                              const uint8_t* own_uuid) {
    Decision d;
    d.action = Action::None;
    d.queue = true;
    d.board_id = state.board_id;
    d.stagger_ms = 0;

    if (mc_id_valid((int)id) <= 0) {
        d.queue = false;
        return d;
    }
    const int type = mc_id_type((int)id);
    const int field = mc_id_field((int)id);

    if (type == MC_TYPE_ASK && state.board_id < 0) {
        d.action = Action::RequestDisc;
        d.stagger_ms = own_uuid != nullptr ? mod10_ram(own_uuid[0]) : 0u;
    } else if (type == MC_TYPE_ASSIGN) {
        int assigned = state.board_id;
        if (own_uuid != nullptr &&
            mc_assign_board(&assigned, field, data, own_uuid) == 0) {
            d.action = Action::Assigned;
            d.board_id = assigned;
        }
    } else if (type == MC_TYPE_VERSION_REQ && state.board_id >= 0 &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::ScheduleVersion;
        d.stagger_ms = mod10_ram((uint32_t)state.board_id);
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_POSMAP &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyPosmap;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_DRUM &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyDrum;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_MOTION &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyMotion;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_HOME_A &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyHomeA;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_HOME_B &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyHomeB;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_JOG &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyJog;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_DIRPOL &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyDirpol;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_SPAN_CLEAR &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopySpanClear;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_GEOMETRY &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyGeometry;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               (data[0] & 0x0Fu) == MC_PARAM_GEOMETRY_L &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyGeometryL;
    } else if (type == MC_TYPE_COMMAND && dlc >= 8 && data != nullptr &&
               data[0] == MC_CMD_REIDENTIFY &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::Reidentify;
        d.board_id = -1;
    }

    if (type == MC_TYPE_PARAM) {
        /* PARAM/TAKE is the one PARAM the node loop applies: the frame queue
         * carries it to fly_loop, which feeds the playback mapping
         * (FR-MOT-017, todo/41).  Every other PARAM is applied in the CAN
         * path and stays out of the queue. */
        d.queue = dlc >= 8 && data != nullptr &&
                  data[0] == MC_PARAM_TAKE &&
                  (field == MC_BOARD_ALL || field == state.board_id);
    } else if (type == MC_TYPE_MISS || type == MC_TYPE_SPAN_REPORT) {
        d.queue = false;
    } else if (type == MC_TYPE_MOTION) {
        d.queue = owns_motion_field(state, field);
    }
    return d;
}

}  // namespace can_core
