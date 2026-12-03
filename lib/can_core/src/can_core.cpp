#include "can_core.h"

namespace can_core {

bool owns_field(const State& state, int field) {
    for (uint8_t i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (state.position_field[i] == field) {
            return true;
        }
    }
    return false;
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

Decision classify(uint16_t id, uint8_t dlc, const uint8_t data[8],
                  const State& state, const uint8_t* own_uuid) {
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
        d.stagger_ms = own_uuid != nullptr ? (uint32_t)(own_uuid[0] % 10u) : 0u;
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
        d.stagger_ms = (uint32_t)state.board_id % 10u;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_POSMAP &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyPosmap;
    } else if (type == MC_TYPE_PARAM && dlc >= 8 && data != nullptr &&
               data[0] == MC_PARAM_DRUM &&
               (field == MC_BOARD_ALL || field == state.board_id)) {
        d.action = Action::CopyDrum;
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

    if (type == MC_TYPE_PARAM || type == MC_TYPE_MISS ||
        type == MC_TYPE_SPAN_REPORT) {
        d.queue = false;
    } else if (type == MC_TYPE_MOTION) {
        d.queue = owns_field(state, field);
    }
    return d;
}

}  // namespace can_core
