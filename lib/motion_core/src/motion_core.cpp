/* motion_core.cpp — the shared integer core (host, firmware, WASM).
 *
 * No float or double lives here (H3).  All divisions are integer; the
 * derivation documents are motion_streaming_whitepaper.md and
 * Fly_Micro4_addressing.md.
 */

#include "motion_core.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/*  Compile-time limits (H2)                                           */
/* ------------------------------------------------------------------ */

int32_t  mc_get_ticks_per_s(void)          { return MC_TICKS_PER_S; }
int32_t  mc_get_min_cmd_ticks(void)        { return MC_MIN_CMD_TICKS; }
int16_t  mc_get_max_steps_per_chunk(void)  { return MC_MAX_STEPS_PER_CHUNK; }

/* ------------------------------------------------------------------ */
/*  Units and quantization (U1–U8)                                     */
/* ------------------------------------------------------------------ */

int32_t  mc_code_to_um(uint16_t code) {
    return (int32_t)((int64_t)code * 2000000 / 65535);
}

uint16_t mc_um_to_code(int32_t um) {
    /* round(z / 2000 mm × 65535) = round(z × 65535 / 2 000 000) */
    int64_t r = (int64_t)um * 65535 + 1000000;
    if (um < 0)
        r = (int64_t)um * 65535 - 999999;   /* round half away from zero */
    return (uint16_t)(r / 2000000);
}

int16_t  mc_speed_encode(int32_t speed_um_s) {
    /* 0.04 µm/ms LSB; the rails are the int16 ends (U5) */
    if (speed_um_s < -1310720 || speed_um_s > 1310719)
        return -1;                          /* rejected, not wrapped */
    if (speed_um_s < 0)
        return (int16_t)(-((-speed_um_s + 20) / 40));
    if (speed_um_s > 0)
        return (int16_t)((speed_um_s + 20) / 40);
    return 0;
}

int32_t  mc_speed_decode(int16_t speed_code) {
    return (int32_t)speed_code * 40;
}

int mc_um_in_range(int32_t um) {
    return (um >= 0 && um <= 2000000) ? 1 : 0;
}

/* ------------------------------------------------------------------ */
/*  11-bit identifiers (I1–I10, Fly_Micro4_addressing.md §2, §4)       */
/* ------------------------------------------------------------------ */

int mc_raw_to_motor_field(int raw) {
    if (raw < 0 || raw > 119)
        return -1;
    return (raw < MC_MOTOR_FIELD_SKIP) ? raw : raw + 1;
}

int MC_RAM_FUNC(mc_motor_field_valid)(int field) {
    return (field >= 0 && field <= MC_MOTOR_FIELD_MAX &&
            field != MC_MOTOR_FIELD_SKIP) ? 1 : 0;
}

/* Identifier map (Fly_Micro4_addressing.md §4):
 *   bit 10 = 1  motion:  [9:3] motor field  [2:0] window  (1024 ids)
 *   bit 10 = 0  control: [9:6] type  [5:1] board  [0]=0   (1024 ids)
 * Katapult's 0x1E8/0x1E9 decode to the reserved type 7 and 0x3F0/0x3F1 to
 * type 15, so they stay illegal. */
int mc_id_motion(int field, int window) {
    if (!mc_motor_field_valid(field))
        return -1;
    if (window < 0 || window > MC_WINDOW_MAX)
        return -1;
    return MC_MOTION_BIT | (field << 3) | window;
}

int mc_id_make(int field, int type) {
    if (type == 0) {                     /* motion, window 0 */
        return mc_id_motion(field, 0);
    }
    if (field < 0 || field > MC_BOARD_ALL)
        return -1;
    switch (type) {
    case 2:   /* sync: broadcast, canonical board 0 */
    case 8:   /* DISC: broadcast */
    case 11:  /* ASK: broadcast */
        return (field == 0) ? (type << 6) : -1;
    case 3:
    case 4:
    case 5:
    case 6:   /* board frames, or 31 for all */
    case 12:  /* VERSION_REQ: board 0…29, or 31 for all */
        return (field <= 29 || field == MC_BOARD_ALL)
                   ? ((type << 6) | (field << 1)) : -1;
    case 9:   /* MISS: node → master, board only */
    case 10:  /* ASSIGN: board only */
    case 13:  /* VERSION_RSP: board only */
    case 14:  /* HEALTH: board only */
        return (field <= 29) ? ((type << 6) | (field << 1)) : -1;
    case 1:   /* SPAN_REPORT: node → master, board only */
        return (field <= 29) ? ((type << 6) | (field << 1)) : -1;
    default:  /* 0, 7 and 15 reserved */
        return -1;
    }
}

int MC_RAM_FUNC(mc_id_valid)(int id) {
    if (id < 0 || id > MC_ID_MAX)
        return 0;
    if (id & MC_MOTION_BIT) {
        const int field = (id >> 3) & 0x7F;
        return mc_motor_field_valid(field) ? 1 : 0;
    }
    if (id & 1) return 0;                /* control bit 0 must be 0 */
    const int type = (id >> 6) & 0x0F;
    const int board = (id >> 1) & 0x1F;
    switch (type) {
    case 2:
    case 8:
    case 11:
        return (board == 0) ? 1 : 0;
    case 3:
    case 4:
    case 5:
    case 6:
    case 12:
        return (board <= 29 || board == MC_BOARD_ALL) ? 1 : 0;
    case 9:
    case 10:
    case 13:
    case 14:
        return (board <= 29) ? 1 : 0;
    case 1:   /* SPAN_REPORT: node → master, board only */
        return (board <= 29) ? 1 : 0;
    default:
        return 0;
    }
}

int MC_RAM_FUNC(mc_id_field)(int id) {
    if (id < 0 || id > MC_ID_MAX)
        return -1;
    if (id & MC_MOTION_BIT)
        return (id >> 3) & 0x7F;
    return (id >> 1) & 0x1F;
}

int MC_RAM_FUNC(mc_id_type)(int id) {
    if (id < 0 || id > MC_ID_MAX)
        return -1;
    if (id & MC_MOTION_BIT)
        return 0;
    return (id >> 6) & 0x0F;
}

int mc_id_window(int id) {
    if (id < 0 || id > MC_ID_MAX || (id & MC_MOTION_BIT) == 0)
        return -1;
    return id & MC_WINDOW_MAX;
}

int mc_id_motor(int id) {
    if (id < 0 || id > MC_ID_MAX)
        return -1;
    if (mc_id_type(id) != 0)
        return -1;
    int field = mc_id_field(id);
    return mc_motor_field_valid(field) ? field : -1;
}

int mc_id_board(int id) {
    if (id < 0 || id > MC_ID_MAX)
        return -1;
    int type = mc_id_type(id);
    if ((type >= 3 && type <= 6) || type == 9 || type == 10 ||
        (type >= 12 && type <= 14))
        return mc_id_field(id);
    return -1;
}

int mc_id_node(int id) {
    return mc_id_board(id);
}

int mc_board_first_motor(int board) {
    if (board < 0 || board >= MC_BOARD_COUNT)
        return -1;
    return mc_raw_to_motor_field(board * MC_AXES_PER_NODE);
}

int mc_board_owns_motor(int board, int motor) {
    if (board < 0 || board >= MC_BOARD_COUNT)
        return 0;
    if (!mc_motor_field_valid(motor))
        return 0;
    int first_raw = board * MC_AXES_PER_NODE;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis)
        if (mc_raw_to_motor_field(first_raw + axis) == motor)
            return 1;
    return 0;
}

int mc_board_accepts_id(int board, int id) {
    if (mc_id_valid(id) <= 0)
        return 0;
    if (board < 0 || board >= MC_BOARD_COUNT)
        return 0;

    int type = mc_id_type(id);
    int field = mc_id_field(id);

    if (type == 0)                           /* motion for own motors */
        return mc_board_owns_motor(board, field);
    if (type == 2 || type == 8 || type == 11)
        return 1;                            /* system broadcasts */
    if (type == 10)                          /* ASSIGN to this board */
        return field == board ? 1 : 0;
    if (type == 9 || type == 13 || type == 14)
        return 0;                            /* node → master only */
    return (field == board || field == MC_BOARD_ALL) ? 1 : 0;
}

int mc_node_first_motor(int node) {
    return mc_board_first_motor(node);
}

int mc_node_owns_motor(int node, int motor) {
    return mc_board_owns_motor(node, motor);
}

int mc_node_accepts_id(int node, int id) {
    return mc_board_accepts_id(node, id);
}

/* Position-addressed motion.  A ball/position uses the same skip-63 wire
 * encoding as the old board×4+axis motor field, so the 11-bit map is
 * unchanged; only the meaning of the field moves from the board to the
 * grid position. */
int mc_position_field(int position) {
    return mc_raw_to_motor_field(position);
}

int mc_posmap_motor(const uint8_t position[MC_AXES_PER_NODE], int field) {
    if (position == 0 || !mc_motor_field_valid(field))
        return -1;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis) {
        if (position[axis] == MC_POS_UNASSIGNED)
            continue;
        if (mc_position_field(position[axis]) == field)
            return axis;
    }
    return -1;
}

int mc_posmap_valid(const uint8_t position[MC_AXES_PER_NODE]) {
    if (position == 0)
        return 0;
    uint8_t seen[MC_MOTOR_FIELD_MAX + 1];
    for (int i = 0; i <= MC_MOTOR_FIELD_MAX; ++i)
        seen[i] = 0;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis) {
        const uint8_t p = position[axis];
        if (p == MC_POS_UNASSIGNED)
            continue;
        if (p > 119)
            return 0;
        /* p <= 119 was enforced above, so mc_position_field never returns a
         * negative field here; only the duplicate check can fail. */
        const int field = mc_position_field(p);
        if (seen[field])
            return 0;
        seen[field] = 1;
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/*  Motion frame: one cubic segment per motor (P1–P3, P10; §4.2)       */
/* ------------------------------------------------------------------ */

static void put_u16le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16le(const uint8_t *p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

int mc_pack_frame(int type, const mc_segment_t *seg, uint8_t buf[8]) {
    if (seg == 0 || buf == 0 || type != 0)
        return -1;
    put_u16le(buf + 0, seg->p0);
    put_u16le(buf + 2, (uint16_t)seg->v0);
    put_u16le(buf + 4, (uint16_t)seg->a0);
    put_u16le(buf + 6, (uint16_t)seg->j);
    return 0;
}

int mc_unpack_frame(const uint8_t buf[8], int len, int expect_type,
                    mc_segment_t *seg) {
    if (buf == 0 || len != 8 || expect_type != 0 || seg == 0)
        return -1;
    mc_segment_t tmp;
    tmp.p0 = get_u16le(buf + 0);
    tmp.v0 = (int16_t)get_u16le(buf + 2);
    tmp.a0 = (int16_t)get_u16le(buf + 4);
    tmp.j  = (int16_t)get_u16le(buf + 6);
    *seg = tmp;
    return 0;
}

int mc_pack_node_frame(const mc_node_positions_t *f, uint8_t buf[8]) {
    if (f == 0 || buf == 0)
        return -1;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        put_u16le(buf + i * 2, f->pos[i]);
    return 0;
}

int mc_unpack_node_frame(const uint8_t buf[8], int len,
                         mc_node_positions_t *f) {
    if (buf == 0 || len != 8 || f == 0)
        return -1;
    mc_node_positions_t tmp;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        tmp.pos[i] = get_u16le(buf + i * 2);
    tmp.per_node = 1;
    *f = tmp;
    return 0;
}

/* ------------------------------------------------------------------ */
/*  Sync, status and commissioning payloads (P4–P8; §4.5)              */
/* ------------------------------------------------------------------ */

static void put_u32le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int mc_pack_sync(const mc_sync_t *s, uint8_t buf[8]) {
    if (s == 0 || buf == 0)
        return -1;
    put_u32le(buf + 0, s->t_us_low);
    put_u16le(buf + 4, s->dt_us);
    buf[6] = s->n;
    buf[7] = s->seq;
    return 0;
}

int mc_unpack_sync(const uint8_t buf[8], mc_sync_t *s) {
    if (buf == 0 || s == 0)
        return -1;
    mc_sync_t tmp;
    tmp.t_us_low = get_u32le(buf + 0);
    tmp.dt_us = get_u16le(buf + 4);
    tmp.n = buf[6];
    tmp.seq = buf[7];
    *s = tmp;
    return 0;
}

void mc_sync_time_reset(mc_sync_time_t *t) {
    if (t == 0)
        return;
    t->last_low = 0;
    t->high_us = 0;
    t->valid = 0;
}

int64_t mc_sync_time_unwrap(mc_sync_time_t *t, uint32_t low) {
    if (t == 0)
        return -1;
    if (!t->valid) {
        t->valid = 1;
        t->last_low = low;
        return (int64_t)low;
    }
    if (low < t->last_low)
        t->high_us += (int64_t)1 << 32;
    t->last_low = low;
    return t->high_us + (int64_t)low;
}

int mc_pack_status(const mc_status_t *s, uint8_t buf[8]) {
    if (s == 0 || buf == 0)
        return -1;
    buf[0] = s->state;
    buf[1] = s->fault_flags;
    for (int i = 0; i < 4; ++i)
        buf[2 + i] = s->following_error[i];
    buf[6] = s->buffer_depth;
    buf[7] = s->last_seq;
    return 0;
}

int mc_unpack_status(const uint8_t buf[8], mc_status_t *s) {
    if (buf == 0 || s == 0)
        return -1;
    mc_status_t tmp;
    tmp.state = buf[0];
    tmp.fault_flags = buf[1];
    for (int i = 0; i < 4; ++i)
        tmp.following_error[i] = buf[2 + i];
    tmp.buffer_depth = buf[6];
    tmp.last_seq = buf[7];
    *s = tmp;
    return 0;
}

static int command_action_valid(uint8_t action) {
    return action == MC_CMD_UP || action == MC_CMD_DOWN ||
           action == MC_CMD_STOP || action == MC_CMD_ENTER_BOOTLOADER ||
           action == MC_CMD_MOVE_TO || action == MC_CMD_MOTOR_ENABLE ||
           action == MC_CMD_MOTOR_DISABLE || action == MC_CMD_REIDENTIFY;
}

int mc_command_field_ok(uint8_t action, int field) {
    if (field < 0 || field > 127)
        return 0;
    if (action == MC_CMD_ENTER_BOOTLOADER || action == MC_CMD_MOVE_TO)
        return field <= 29 ? 1 : 0;
    if (action == MC_CMD_UP || action == MC_CMD_DOWN ||
        action == MC_CMD_STOP || action == MC_CMD_MOTOR_ENABLE ||
        action == MC_CMD_MOTOR_DISABLE || action == MC_CMD_REIDENTIFY)
        return (field <= 29 || field == MC_BOARD_ALL) ? 1 : 0;
    return 0;
}

int mc_pack_command(const mc_command_t *c, uint8_t buf[8]) {
    if (c == 0 || buf == 0)
        return -1;
    if (!command_action_valid(c->action))
        return -1;
    if ((c->axis_mask & (uint8_t)~MC_AXIS_MASK_ALL) != 0)
        return -1;
    buf[0] = c->action;
    buf[1] = c->axis_mask;
    put_u16le(buf + 2, c->distance_mm);
    put_u16le(buf + 4, c->speed_mm_s);
    buf[6] = c->seq;
    buf[7] = 0;
    return 0;
}

int mc_unpack_command(const uint8_t buf[8], int len, mc_command_t *c) {
    if (buf == 0 || c == 0 || len != 8)
        return -1;
    if (!command_action_valid(buf[0]))
        return -1;
    if ((buf[1] & (uint8_t)~MC_AXIS_MASK_ALL) != 0)
        return -1;
    mc_command_t tmp;
    tmp.action = buf[0];
    tmp.axis_mask = buf[1];
    tmp.distance_mm = get_u16le(buf + 2);
    tmp.speed_mm_s = get_u16le(buf + 4);
    tmp.seq = buf[6];
    *c = tmp;
    return 0;
}

int mc_pack_home(uint8_t axis_mask, uint8_t buf[8]) {
    if (buf == 0 || (axis_mask & (uint8_t)~MC_AXIS_MASK_ALL) != 0)
        return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = axis_mask;
    return 0;
}

int mc_unpack_home(const uint8_t buf[8], int len, uint8_t *axis_mask) {
    if (buf == 0 || axis_mask == 0 || len != 8)
        return -1;
    if ((buf[0] & (uint8_t)~MC_AXIS_MASK_ALL) != 0)
        return -1;
    *axis_mask = buf[0];
    return 0;
}

int mc_pack_home_ex(const mc_home_t *h, uint8_t buf[8]) {
    if (h == 0 || buf == 0)
        return -1;
    if ((h->axis_mask & (uint8_t)~MC_AXIS_MASK_ALL) != 0 ||
        h->axis_mask == 0)
        return -1;
    if (h->mode != MC_HOME_MODE_NORMAL && h->mode != MC_HOME_MODE_SPAN)
        return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = h->axis_mask;
    buf[1] = h->mode;
    put_u16le(buf + 3, h->max_turns);
    put_u16le(buf + 5, h->backoff_mm);
    buf[7] = h->flags;
    return 0;
}

int mc_unpack_home_ex(const uint8_t buf[8], int len, mc_home_t *h) {
    if (buf == 0 || h == 0 || len != 8)
        return -1;
    if ((buf[0] & (uint8_t)~MC_AXIS_MASK_ALL) != 0 || buf[0] == 0)
        return -1;
    if (buf[1] != MC_HOME_MODE_NORMAL && buf[1] != MC_HOME_MODE_SPAN)
        return -1;
    /* Byte 2 is reserved: an old panel's direction code is ignored, the
     * polarity of an axis comes from PARAM/DIRPOL, never from a HOME. */
    h->axis_mask = buf[0];
    h->mode = buf[1];
    h->max_turns = get_u16le(buf + 3);
    h->backoff_mm = get_u16le(buf + 5);
    h->flags = buf[7];
    return 0;
}

int mc_pack_span_report(const mc_span_report_t *r, uint8_t buf[8]) {
    if (r == 0 || buf == 0 || r->axis >= MC_AXES_PER_NODE)
        return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = r->axis;
    buf[1] = r->status;
    put_u16le(buf + 2, r->turns_x100);
    put_u32le(buf + 4, (uint32_t)r->accept_steps);
    return 0;
}

int mc_unpack_span_report(const uint8_t buf[8], mc_span_report_t *r) {
    if (buf == 0 || r == 0 || buf[0] >= MC_AXES_PER_NODE)
        return -1;
    r->axis = buf[0];
    r->status = buf[1];
    r->turns_x100 = get_u16le(buf + 2);
    r->accept_steps = (int32_t)get_u32le(buf + 4);
    return 0;
}

int mc_pack_param_posmap(const mc_posmap_t *m, uint8_t buf[8]) {
    if (m == 0 || buf == 0 || !mc_posmap_valid(m->position))
        return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = MC_PARAM_POSMAP;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis)
        buf[1 + axis] = m->position[axis];
    buf[5] = m->seq;
    return 0;
}

int mc_unpack_param_posmap(const uint8_t buf[8], int len, mc_posmap_t *m) {
    if (buf == 0 || m == 0 || len != 8)
        return -1;
    if (buf[0] != MC_PARAM_POSMAP)
        return -1;
    mc_posmap_t tmp;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis)
        tmp.position[axis] = buf[1 + axis];
    tmp.seq = buf[5];
    if (!mc_posmap_valid(tmp.position))
        return -1;
    *m = tmp;
    return 0;
}

int mc_pack_param_drum(const uint16_t circumference_0p1mm[MC_AXES_PER_NODE],
                       uint8_t buf[8]) {
    if (circumference_0p1mm == 0 || buf == 0)
        return -1;
    uint64_t v = 0;
    for (int i = 0; i < MC_AXES_PER_NODE; ++i) {
        if (circumference_0p1mm[i] > 0x0FFFu)
            return -1;
        v |= (uint64_t)(circumference_0p1mm[i] & 0x0FFFu) << (12 * i);
    }
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    buf[0] = MC_PARAM_DRUM;
    for (int i = 0; i < 6; ++i)
        buf[1 + i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
    return 0;
}

int mc_unpack_param_drum(const uint8_t buf[8], int len,
                         uint16_t circumference_0p1mm[MC_AXES_PER_NODE]) {
    if (buf == 0 || circumference_0p1mm == 0 || len != 8)
        return -1;
    if (buf[0] != MC_PARAM_DRUM)
        return -1;
    uint64_t v = 0;
    for (int i = 0; i < 6; ++i)
        v |= (uint64_t)buf[1 + i] << (8 * i);
    for (int i = 0; i < MC_AXES_PER_NODE; ++i)
        circumference_0p1mm[i] = (uint16_t)((v >> (12 * i)) & 0x0FFFu);
    return 0;
}

int mc_pack_param_dirpol(const mc_dirpol_t *d, uint8_t buf[8]) {
    if (d == 0 || buf == 0)
        return -1;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis)
        if (d->inverted[axis] != MC_DIR_NORMAL &&
            d->inverted[axis] != MC_DIR_INVERTED)
            return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = MC_PARAM_DIRPOL;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis)
        buf[1 + axis] = d->inverted[axis];
    buf[5] = d->seq;
    return 0;
}

int mc_unpack_param_dirpol(const uint8_t buf[8], int len, mc_dirpol_t *d) {
    if (buf == 0 || d == 0 || len != 8)
        return -1;
    if (buf[0] != MC_PARAM_DIRPOL)
        return -1;
    mc_dirpol_t tmp;
    for (int axis = 0; axis < MC_AXES_PER_NODE; ++axis) {
        const uint8_t v = buf[1 + axis];
        if (v != MC_DIR_NORMAL && v != MC_DIR_INVERTED)
            return -1;
        tmp.inverted[axis] = v;
    }
    tmp.seq = buf[5];
    *d = tmp;
    return 0;
}

int mc_pack_span_clear(uint8_t axis, uint8_t buf[8]) {
    if (axis >= MC_AXES_PER_NODE || buf == 0)
        return -1;
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    buf[0] = MC_PARAM_SPAN_CLEAR;
    buf[1] = axis;
    return 0;
}

int mc_unpack_span_clear(const uint8_t buf[8], int len, uint8_t *axis) {
    if (buf == 0 || axis == 0 || len != 8)
        return -1;
    if (buf[0] != MC_PARAM_SPAN_CLEAR || buf[1] >= MC_AXES_PER_NODE)
        return -1;
    for (int i = 2; i < 8; ++i)
        if (buf[i] != 0)
            return -1;
    *axis = buf[1];
    return 0;
}

int mc_pack_version_req(uint8_t buf[8]) {
    if (buf == 0)
        return -1;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    return 0;
}

int mc_pack_version_rsp(const mc_version_t *v, uint8_t buf[8]) {
    if (v == 0 || buf == 0)
        return -1;
    buf[0] = v->major;
    buf[1] = v->minor;
    buf[2] = v->patch;
    buf[3] = v->flags;
    buf[4] = (uint8_t)(v->build & 0xFFu);
    buf[5] = (uint8_t)((v->build >> 8) & 0xFFu);
    buf[6] = (uint8_t)((v->build >> 16) & 0xFFu);
    buf[7] = (uint8_t)((v->build >> 24) & 0xFFu);
    return 0;
}

int mc_unpack_version_rsp(const uint8_t buf[8], mc_version_t *v) {
    if (buf == 0 || v == 0)
        return -1;
    mc_version_t tmp;
    tmp.major = buf[0];
    tmp.minor = buf[1];
    tmp.patch = buf[2];
    tmp.flags = buf[3];
    tmp.build = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) |
                ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);
    *v = tmp;
    return 0;
}

int mc_version_parse(const char *text, mc_version_t *v) {
    if (text == 0 || v == 0)
        return -1;
    if (*text == 'v')
        ++text;
    uint8_t parts[3];
    for (int i = 0; i < 3; ++i) {
        if (*text < '0' || *text > '9')
            return -1;
        /* No leading zero: "0" is legal, "00" and "01" are not. */
        if (*text == '0' && text[1] >= '0' && text[1] <= '9')
            return -1;
        unsigned value = 0;
        while (*text >= '0' && *text <= '9') {
            value = value * 10u + (unsigned)(*text - '0');
            if (value > 255u)
                return -1;
            ++text;
        }
        parts[i] = (uint8_t)value;
        if (i < 2) {
            if (*text != '.')
                return -1;
            ++text;
        }
    }
    if (*text != '\0')
        return -1;
    v->major = parts[0];
    v->minor = parts[1];
    v->patch = parts[2];
    v->flags = 0;
    v->build = 0;
    return 0;
}

int mc_version_stamp(const char *text, uint32_t build, int dirty,
                     mc_version_t *v) {
    if (v == 0)
        return -1;
    if (mc_version_parse(text, v) != 0) {
        v->major = 0;
        v->minor = 0;
        v->patch = 0;
    }
    v->flags = dirty ? MC_VERSION_FLAG_DIRTY : 0;
    v->build = build;
    return 0;
}

int mc_pack_health(const mc_health_t *h, uint8_t buf[8]) {
    if (h == 0 || buf == 0)
        return -1;
    buf[0] = (uint8_t)h->mcu_temp_c;
    buf[1] = (uint8_t)((h->otpw_mask & 0x0Fu) |
                       ((h->ot_mask & 0x0Fu) << 4));
    buf[2] = (uint8_t)((h->diag_mask & 0x0Fu) |
                       ((h->diag_suspect_mask & 0x0Fu) << 4));
    buf[3] = (uint8_t)h->ntc_t0_c;
    buf[4] = (uint8_t)h->ntc_bed_c;
    buf[5] = h->valid_mask;
    buf[6] = h->seq;
    buf[7] = (uint8_t)(h->homed_mask & 0x0Fu);
    return 0;
}

int mc_unpack_health(const uint8_t buf[8], mc_health_t *h) {
    if (buf == 0 || h == 0)
        return -1;
    mc_health_t tmp;
    tmp.mcu_temp_c = (int8_t)buf[0];
    tmp.otpw_mask = (uint8_t)(buf[1] & 0x0Fu);
    tmp.ot_mask = (uint8_t)((buf[1] >> 4) & 0x0Fu);
    tmp.diag_mask = (uint8_t)(buf[2] & 0x0Fu);
    tmp.diag_suspect_mask = (uint8_t)((buf[2] >> 4) & 0x0Fu);
    tmp.ntc_t0_c = (int8_t)buf[3];
    tmp.ntc_bed_c = (int8_t)buf[4];
    tmp.valid_mask = buf[5];
    tmp.seq = buf[6];
    tmp.homed_mask = (uint8_t)(buf[7] & 0x0Fu);
    *h = tmp;
    return 0;
}

static_assert(sizeof(mc_position_bits_t) == 8,
              "the position frame must stay one CAN payload");

int mc_pack_position_bits(const mc_position_bits_t *p, uint8_t buf[8]) {
    if (p == 0 || buf == 0) {
        return -1;
    }
    memcpy(buf, p, 8);
    return 0;
}

int mc_unpack_position_bits(const uint8_t buf[8], mc_position_bits_t *p) {
    if (buf == 0 || p == 0) {
        return -1;
    }
    memcpy(p, buf, 8);
    return 0;
}

int mc_pack_geometry(const mc_geometry_t *g, uint8_t buf[8]) {
    if (g == 0 || buf == 0) {
        return -1;
    }
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
    buf[0] = MC_PARAM_GEOMETRY;
    put_u16le(buf + 1, g->top_margin_0p1mm);
    put_u16le(buf + 3, g->l_min_0p1mm);
    put_u16le(buf + 5, g->bottom_margin_0p1mm);
    return 0;
}

int mc_unpack_geometry(const uint8_t buf[8], int len, mc_geometry_t *g) {
    if (buf == 0 || g == 0 || len != 8 || buf[0] != MC_PARAM_GEOMETRY) {
        return -1;
    }
    g->top_margin_0p1mm = get_u16le(buf + 1);
    g->l_min_0p1mm = get_u16le(buf + 3);
    g->bottom_margin_0p1mm = get_u16le(buf + 5);
    return 0;
}

int mc_pack_param_take(uint32_t take_max_um, uint8_t seq, uint8_t buf[8]) {
    if (buf == 0)
        return -1;
    buf[0] = MC_PARAM_TAKE;
    buf[1] = (uint8_t)(take_max_um & 0xFFu);
    buf[2] = (uint8_t)((take_max_um >> 8) & 0xFFu);
    buf[3] = (uint8_t)((take_max_um >> 16) & 0xFFu);
    buf[4] = (uint8_t)((take_max_um >> 24) & 0xFFu);
    buf[5] = seq;
    buf[6] = 0;
    buf[7] = 0;
    return 0;
}

int mc_unpack_param_take(const uint8_t buf[8], int len, uint32_t *take_max_um,
                         uint8_t *seq) {
    if (buf == 0 || take_max_um == 0 || seq == 0 || len != 8 ||
        buf[0] != MC_PARAM_TAKE) {
        return -1;
    }

    *take_max_um = (uint32_t)buf[1] | ((uint32_t)buf[2] << 8) |
                   ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 24);
    *seq = buf[5];
    return 0;
}

int mc_pack_param_motion(const mc_motion_param_t *m, uint8_t buf[8]) {
    if (m == 0 || buf == 0) return -1;
    if (m->v_max_mm_s == 0 || m->v_max_mm_s > 2000 ||
        m->a_max_0p01m_s2 == 0 || m->a_max_0p01m_s2 > 2000 ||
        m->max_steps_s == 0) return -1;
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    buf[0] = MC_PARAM_MOTION;
    buf[1] = (uint8_t)(m->a_max_0p01m_s2 & 0xFF);
    buf[2] = (uint8_t)(m->a_max_0p01m_s2 >> 8);
    buf[3] = (uint8_t)(m->v_max_mm_s & 0xFF);
    buf[4] = (uint8_t)(m->v_max_mm_s >> 8);
    buf[5] = (uint8_t)(m->max_steps_s & 0xFF);
    buf[6] = (uint8_t)(m->max_steps_s >> 8);
    buf[7] = m->seq;
    return 0;
}
int mc_unpack_param_motion(const uint8_t buf[8], int len,
                           mc_motion_param_t *m) {
    if (buf == 0 || m == 0 || len != 8 || buf[0] != MC_PARAM_MOTION)
        return -1;
    m->a_max_0p01m_s2 = (uint16_t)(buf[1] | (buf[2] << 8));
    m->v_max_mm_s = (uint16_t)(buf[3] | (buf[4] << 8));
    m->max_steps_s = (uint16_t)(buf[5] | (buf[6] << 8));
    m->seq = buf[7];
    if (m->v_max_mm_s == 0 || m->a_max_0p01m_s2 == 0 ||
        m->max_steps_s == 0) return -1;
    return 0;
}
int mc_pack_param_home_a(const mc_home_a_t *h, uint8_t buf[8]) {
    if (h == 0 || buf == 0) return -1;
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    buf[0] = MC_PARAM_HOME_A;
    buf[1] = (uint8_t)(h->pre_down_mm & 0xFF);
    buf[2] = (uint8_t)(h->pre_down_mm >> 8);
    buf[3] = (uint8_t)(h->crawl_mm & 0xFF);
    buf[4] = (uint8_t)(h->crawl_mm >> 8);
    buf[5] = (uint8_t)(h->crawl_speed_0p1mm_s & 0xFF);
    buf[6] = (uint8_t)(h->crawl_speed_0p1mm_s >> 8);
    buf[7] = h->seq;
    return 0;
}
int mc_unpack_param_home_a(const uint8_t buf[8], int len, mc_home_a_t *h) {
    if (buf == 0 || h == 0 || len != 8 || buf[0] != MC_PARAM_HOME_A)
        return -1;
    h->pre_down_mm = (uint16_t)(buf[1] | (buf[2] << 8));
    h->crawl_mm = (uint16_t)(buf[3] | (buf[4] << 8));
    h->crawl_speed_0p1mm_s = (uint16_t)(buf[5] | (buf[6] << 8));
    h->seq = buf[7];
    return 0;
}
int mc_pack_param_home_b(const mc_home_b_t *h, uint8_t buf[8]) {
    if (h == 0 || buf == 0) return -1;
    for (int i = 0; i < 8; ++i) buf[i] = 0;
    buf[0] = MC_PARAM_HOME_B;
    buf[1] = (uint8_t)(h->post_down_mm & 0xFF);
    buf[2] = (uint8_t)(h->post_down_mm >> 8);
    buf[3] = (uint8_t)(h->pos0_mm & 0xFF);
    buf[4] = (uint8_t)(h->pos0_mm >> 8);
    buf[7] = h->seq;
    return 0;
}
int mc_unpack_param_home_b(const uint8_t buf[8], int len, mc_home_b_t *h) {
    if (buf == 0 || h == 0 || len != 8 || buf[0] != MC_PARAM_HOME_B)
        return -1;
    h->post_down_mm = (uint16_t)(buf[1] | (buf[2] << 8));
    h->pos0_mm = (uint16_t)(buf[3] | (buf[4] << 8));
    h->seq = buf[7];
    return 0;
}
typedef struct { uint64_t sub:4; uint64_t margin:15; uint64_t dist:15; uint64_t speed:15; uint64_t move_ms:15; } mc_jog_bits_t;
int mc_pack_param_jog(const mc_jog_param_t *j, uint8_t buf[8]) {
    if (j == 0 || buf == 0) return -1;
    if (j->jog_margin_mm > 0x7FFF || j->jog_distance_mm > 0x7FFF ||
        j->jog_speed_mm_s > 0x7FFF || j->move_to_duration_ms > 0x7FFF)
        return -1;
    mc_jog_bits_t b = {};
    b.sub = MC_PARAM_JOG;
    b.margin = j->jog_margin_mm;
    b.dist = j->jog_distance_mm;
    b.speed = j->jog_speed_mm_s;
    b.move_ms = j->move_to_duration_ms;
    uint64_t v = 0;
    memcpy(&v, &b, sizeof(v));
    for (int i = 0; i < 8; ++i) buf[i] = (uint8_t)(v >> (8 * i));
    return 0;
}
int mc_unpack_param_jog(const uint8_t buf[8], int len, mc_jog_param_t *j) {
    if (buf == 0 || j == 0 || len != 8) return -1;
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v |= (uint64_t)buf[i] << (8 * i);
    mc_jog_bits_t b = {};
    memcpy(&b, &v, sizeof(b));
    if (b.sub != MC_PARAM_JOG) return -1;
    j->jog_margin_mm = (uint16_t)b.margin;
    j->jog_distance_mm = (uint16_t)b.dist;
    j->jog_speed_mm_s = (uint16_t)b.speed;
    j->move_to_duration_ms = (uint16_t)b.move_ms;
    return 0;
}

int32_t mc_hbp_to_physical_um(int32_t hbp_um, uint16_t top_margin_0p1mm,
                               uint16_t l_min_0p1mm) {
    if (hbp_um < 0)
        hbp_um = 0;
    if (hbp_um > 2000000)
        hbp_um = 2000000;
    const int64_t top_um = (int64_t)top_margin_0p1mm * 100;
    const int64_t l_um = (int64_t)l_min_0p1mm * 100;
    return (int32_t)(top_um + (int64_t)hbp_um * l_um / 2000000);
}

void mc_hbp_segment_to_physical(mc_segment_t *seg, uint16_t top_margin_0p1mm,
                                uint16_t l_min_0p1mm) {
    if (seg == 0)
        return;
    const int32_t p_um = mc_code_to_um(seg->p0);
    seg->p0 = (uint16_t)mc_um_to_code(
        mc_hbp_to_physical_um(p_um, top_margin_0p1mm, l_min_0p1mm));
    /* The segment time is unchanged; the scale applies to p, v, a and j. */
    const int64_t s_num = l_min_0p1mm;
    const int64_t s_den = 20000;  /* 2000 mm in 0.1 mm units */
    seg->v0 = (int16_t)((int64_t)seg->v0 * s_num / s_den);
    seg->a0 = (int16_t)((int64_t)seg->a0 * s_num / s_den);
    seg->j = (int16_t)((int64_t)seg->j * s_num / s_den);
}

/* Scale a signed wire value to the nearest integer code (half away from
 * zero), so a scaled coefficient carries at most half an LSB of error. */
static int64_t scale_round_nearest(int64_t value, int64_t num, int64_t den) {
    const int64_t prod = value * num;
    if (prod >= 0)
        return (prod + den / 2) / den;
    return -((-prod + den / 2) / den);
}

void mc_take_segment_to_physical(mc_segment_t *seg, uint16_t l_min_0p1mm,
                                 uint32_t take_max_um) {
    if (seg == 0)
        return;
    const int64_t l_um = (int64_t)l_min_0p1mm * 100;
    /* A take that fits the stroke plays its authored millimetres (FR-MOT-017). */
    if ((int64_t)take_max_um <= l_um)
        return;
    /* A larger take is scaled down, speeds included, so its maximum lands
     * on L_min.  One scale serves the whole take; the window length is
     * unchanged, so a and j scale with p and v. */
    const int64_t s_num = l_um;
    const int64_t s_den = (int64_t)take_max_um;
    const int32_t p_um = mc_code_to_um(seg->p0);
    seg->p0 = (uint16_t)mc_um_to_code(
        (int32_t)scale_round_nearest(p_um, s_num, s_den));
    seg->v0 = (int16_t)scale_round_nearest(seg->v0, s_num, s_den);
    seg->a0 = (int16_t)scale_round_nearest(seg->a0, s_num, s_den);
    seg->j = (int16_t)scale_round_nearest(seg->j, s_num, s_den);
}

uint16_t mc_position_payout_0p1mm(int32_t current_steps,
                                  int32_t steps_per_mm_q16) {
    if (steps_per_mm_q16 <= 0)
        return MC_POSITION_UNHOMED;
    /* mm = steps · 65536 / q16; 0.1 mm = mm · 10.  One coordinate
     * system: top is 0, downward is positive, and the step counter uses
     * the same numbers.  A count above the top (negative) pays out 0. */
    const int64_t v = (int64_t)current_steps * 65536LL * 10LL;
    if (v <= 0)
        return 0;
    const int64_t r = (v + steps_per_mm_q16 / 2) / steps_per_mm_q16;
    if (r > 65534)
        return 65534;
    return (uint16_t)r;
}

int32_t mc_position_from_endstop_0p1mm(uint16_t payout_0p1mm,
                                       uint16_t top_margin_0p1mm,
                                       uint16_t span_0p1mm,
                                       uint16_t bottom_margin_0p1mm) {
    if (payout_0p1mm == MC_POSITION_UNHOMED)
        return MC_POSITION_POS_UNHOMED;
    const int32_t top = (int32_t)top_margin_0p1mm;
    if (span_0p1mm == 0)
        return (int32_t)payout_0p1mm - top;
    const int64_t total =
        (int64_t)top + (int64_t)span_0p1mm + (int64_t)bottom_margin_0p1mm;
    const int64_t period = 2 * total;
    int64_t phase = (int64_t)payout_0p1mm % period;
    const int64_t height = phase <= total ? phase : period - phase;
    return (int32_t)(height - top);
}

uint16_t mc_folded_position_0p1mm(uint16_t payout_0p1mm,
                                  uint16_t top_margin_0p1mm,
                                  uint16_t span_0p1mm,
                                  uint16_t bottom_margin_0p1mm) {
    const int32_t p = mc_position_from_endstop_0p1mm(
        payout_0p1mm, top_margin_0p1mm, span_0p1mm, bottom_margin_0p1mm);
    if (p == MC_POSITION_POS_UNHOMED)
        return MC_POSITION_BITS_UNHOMED;
    const int32_t folded = p + (int32_t)top_margin_0p1mm;
    if (folded > 0x7FFE)
        return MC_POSITION_BITS_UNHOMED;
    return (uint16_t)folded;
}

static uint64_t fh_mix(uint64_t h) {
    h ^= h >> 23;
    h *= 0x2127599bf4325c37ULL;
    h ^= h >> 47;
    return h;
}

uint64_t mc_fasthash64(const uint8_t *buf, uint32_t len, uint64_t seed) {
    /* Klipper lib/fast-hash/fasthash.c, with a byte-copy load so an unaligned
     * address and a big-endian host produce the same little-endian value. */
    const uint64_t m = 0x880355f21e6d1965ULL;
    uint64_t h = seed ^ ((uint64_t)len * m);
    uint32_t whole = len / 8;
    for (uint32_t i = 0; i < whole; ++i) {
        uint64_t v = 0;
        for (int b = 0; b < 8; ++b)
            v |= (uint64_t)buf[i * 8 + (uint32_t)b] << (8 * b);
        h ^= fh_mix(v);
        h *= m;
    }
    const uint8_t *tail = buf + whole * 8;
    uint64_t v = 0;
    switch (len & 7u) {
    case 7: v ^= (uint64_t)tail[6] << 48; /* fallthrough */
    case 6: v ^= (uint64_t)tail[5] << 40; /* fallthrough */
    case 5: v ^= (uint64_t)tail[4] << 32; /* fallthrough */
    case 4: v ^= (uint64_t)tail[3] << 24; /* fallthrough */
    case 3: v ^= (uint64_t)tail[2] << 16; /* fallthrough */
    case 2: v ^= (uint64_t)tail[1] << 8;  /* fallthrough */
    case 1:
        v ^= (uint64_t)tail[0];
        h ^= fh_mix(v);
        h *= m;
        break;
    default:
        break;
    }
    return fh_mix(h);
}

int mc_uuid_from_flash_id(const uint8_t flash_id[8], uint8_t uuid[MC_UUID_LEN]) {
    if (flash_id == 0 || uuid == 0)
        return -1;
    uint64_t hash = mc_fasthash64(flash_id, 8, MC_UUID_SEED);
    for (int i = 0; i < MC_UUID_LEN; ++i)
        uuid[i] = (uint8_t)((hash >> (8 * i)) & 0xFFu);
    return 0;
}

int mc_uuid_equal(const uint8_t a[MC_UUID_LEN], const uint8_t b[MC_UUID_LEN]) {
    if (a == 0 || b == 0)
        return 0;
    for (int i = 0; i < MC_UUID_LEN; ++i)
        if (a[i] != b[i])
            return 0;
    return 1;
}

int mc_pack_uuid(const uint8_t uuid[MC_UUID_LEN], uint8_t buf[8]) {
    if (uuid == 0 || buf == 0)
        return -1;
    for (int i = 0; i < MC_UUID_LEN; ++i)
        buf[i] = uuid[i];
    buf[6] = 0;
    buf[7] = 0;
    return 0;
}

int mc_unpack_uuid(const uint8_t buf[8], uint8_t uuid[MC_UUID_LEN]) {
    if (buf == 0 || uuid == 0)
        return -1;
    for (int i = 0; i < MC_UUID_LEN; ++i)
        uuid[i] = buf[i];
    return 0;
}

void mc_pack_ask(uint8_t buf[8]) {
    if (buf == 0)
        return;
    for (int i = 0; i < 8; ++i)
        buf[i] = 0;
}

int MC_RAM_FUNC(mc_assign_board)(int *board_id, int field,
                                 const uint8_t payload[8],
                                 const uint8_t own_uuid[MC_UUID_LEN]) {
    if (board_id == 0 || payload == 0 || own_uuid == 0)
        return -1;
    if (field < 0 || field >= MC_BOARD_COUNT)
        return -1;
    for (int i = 0; i < MC_UUID_LEN; ++i)
        if (payload[i] != own_uuid[i])
            return -1;
    if (payload[6] != 0 || payload[7] != 0)
        return -1;
    *board_id = field;
    return 0;
}

uint32_t mc_katapult_data_id(uint8_t node) {
    return ((uint32_t)node << 1) + 0x100u;
}

int mc_katapult_node_byte_for_board(int board_id) {
    if (board_id < 0 || board_id >= MC_BOARD_COUNT)
        return -1;
    return (int)MC_KATAPULT_NODE_BYTE_BASE + board_id;
}

uintptr_t mc_katapult_signature_address(uint32_t reset_vector) {
    return (uintptr_t)reset_vector - MC_CANBOOT_SIG_OFFSET;
}

int mc_katapult_request_ok(uint64_t signature, int signature_aligned,
                           int slot_aligned) {
    if (!signature_aligned || !slot_aligned)
        return 0;
    return signature == MC_CANBOOT_SIGNATURE ? 1 : 0;
}

/* ------------------------------------------------------------------ */
/*  Bus budget (B1–B5, B7; whitepaper §3.3, §4.6, Appendix A)          */
/* ------------------------------------------------------------------ */

int32_t mc_bus_frame_cost_bits(void) {
    return 130;   /* ~111 bits + worst-case stuffing */
}

int32_t mc_bus_frame_time_us(void) {
    return 130;   /* at 1 Mbit/s */
}

int64_t mc_bus_ceiling_frames_s(void) {
    /* 1 000 000 µs / 130 µs ≈ 7692 ≈ "7 700 frames/s" */
    return 1000000 / 130;
}

int64_t mc_bus_motion_frames_s(int n, int dt_ms) {
    if ((n != 3 && n != 4) || (dt_ms != 10 && dt_ms != 11 && dt_ms != 15))
        return -1;
    /* round(120 000 / (N·Δt_ms)), denominator ≤ 60 so half-up add is 2×d/2 */
    int64_t den = (int64_t)n * dt_ms;
    return (120000 + den / 2) / den;
}

int mc_bus_load_percent_frames(int64_t frames_s) {
    if (frames_s < 0)
        return -1;
    /* percent = round(frames × 130 / 10 000) */
    return (int)((frames_s * 130 + 5000) / 10000);
}

int mc_bus_load_percent(int n, int dt_ms) {
    return mc_bus_load_percent_frames(mc_bus_motion_frames_s(n, dt_ms));
}

int mc_bus_load_percent_with_overhead(int n, int dt_ms) {
    /* 50 Hz sync + 30 × 1 Hz status + 30 × 1 Hz health = 110 frames/s
     * (whitepaper §4.6). */
    return mc_bus_load_percent_frames(
        mc_bus_motion_frames_s(n, dt_ms) + 110);
}

int mc_bus_budget_percent(void) {
    return 60;
}

int64_t mc_bus_frames_time_us(int64_t frames) {
    if (frames < 0)
        return -1;
    return frames * 130;
}

int mc_window_plan_ok(int64_t start_us, int64_t finish_us, int64_t T_us,
                      int64_t dt_us) {
    if (dt_us <= 0 || finish_us < start_us)
        return 0;
    int64_t lead = T_us - start_us;
    if (lead < 15000 || lead > 20000)
        return 0;
    return finish_us <= T_us + dt_us ? 1 : 0;
}

int mc_cadence_change(int n, int dt_ms, int segment_in_flight,
                      int at_boundary, int *cur_n, int *cur_dt_ms) {
    if (cur_n == 0 || cur_dt_ms == 0)
        return -1;
    if ((n != 3 && n != 4) || (dt_ms != 10 && dt_ms != 11 && dt_ms != 15))
        return -1;
    if (segment_in_flight || !at_boundary)
        return -1;
    *cur_n = n;
    *cur_dt_ms = dt_ms;
    return 0;
}

/* ------------------------------------------------------------------ */
/*  Playback polynomial (C1–C10; whitepaper §4.7)                      */
/* ------------------------------------------------------------------ */

#define MC_UM_PER_M       1000000
#define MC_ACCEL_FLOOR_UM (-9810000)   /* −9.81 m/s² in µm/s² */

typedef struct {
    mc_segment_t seg;
    mc_transition_t tr;      /* internal transition profile (full precision) */
    int tr_active;           /* 1: the axis runs tr, not seg */
    mc_transition_t corr;    /* tracking-loop correction (delta space) */
    int corr_active;         /* 1: mc_eval adds corr to the segment */
    int64_t corr_start_us;   /* master time the correction started */
    /* The segment the axis ran before the current push.  The node activates
     * a window up to the chunk lookahead ahead of its T, so mc_eval(t) can
     * be asked before seg's timeline starts: until then the axis is still
     * on the previous segment (the chunk stream says so), and the composite
     * position must not jump to the new frame's p0. */
    mc_segment_t prev_seg;
    int prev_valid;
    int64_t prev_start_us;
    int64_t prev_tseg_us;
    /* Managed show path: the chunk limiter keeps the composite commanded
     * position inside the derived speed/acceleration limits. */
    int managed;
    int lim_valid;
    int32_t lim_pos_um;
    int32_t lim_v_um_s;
    int64_t start_us;
    int64_t tseg_us;
    int state;
    int fault;
    int32_t held_um;
    int32_t step_pos;
} mc_axis_t;

static mc_axis_t g_axes[MC_AXIS_COUNT];

/* Per-axis drum calibration; deliberately not cleared by mc_core_reset(). */
static int32_t g_steps_per_mm_q16[MC_AXIS_COUNT] = {
    MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16,
    MC_STEPS_PER_MM_Q16, MC_STEPS_PER_MM_Q16};
/* Per-axis installation/motion inputs; the derived limits are computed
 * from these with the same q16 calibration the movers use. */
static uint16_t g_axis_microsteps[MC_AXIS_COUNT] = {
    MC_DEFAULT_MICROSTEPS, MC_DEFAULT_MICROSTEPS,
    MC_DEFAULT_MICROSTEPS, MC_DEFAULT_MICROSTEPS};
static uint32_t g_axis_max_steps_s[MC_AXIS_COUNT] = {
    MC_DEFAULT_MAX_STEPS_S, MC_DEFAULT_MAX_STEPS_S,
    MC_DEFAULT_MAX_STEPS_S, MC_DEFAULT_MAX_STEPS_S};
static int32_t g_axis_v_max_um_s[MC_AXIS_COUNT] = {
    MC_DEFAULT_V_MAX_UM_S, MC_DEFAULT_V_MAX_UM_S,
    MC_DEFAULT_V_MAX_UM_S, MC_DEFAULT_V_MAX_UM_S};
static int32_t g_axis_a_max_um_s2[MC_AXIS_COUNT] = {
    MC_DEFAULT_A_MAX_UM_S2, MC_DEFAULT_A_MAX_UM_S2,
    MC_DEFAULT_A_MAX_UM_S2, MC_DEFAULT_A_MAX_UM_S2};

/* The stored playable span in um (0 = unknown).  Positions and step
 * counts are the same numbers: top is 0, downward is positive.  Like the
 * drum calibration, deliberately not cleared by mc_core_reset(). */
static int32_t g_axis_span_um[MC_AXIS_COUNT] = {0, 0, 0, 0};
/* Playable floor in um (default 0).  The node sets the top margin so the
 * clamp band is exactly [top_margin, top_margin + l_axis] in the show's
 * from-endstop coordinates: the span end-to-end minus the bottom precaution
 * margin, the persisted panel span until the next double home. */
static int32_t g_axis_floor_um[MC_AXIS_COUNT] = {0, 0, 0, 0};

static int32_t abs_i32(int32_t v) {
    return v < 0 ? -v : v;
}

/* Integer Horner form, whitepaper §4.7. Division truncates toward zero. */
static int64_t seg_eval_um(const mc_segment_t *s, int64_t tau_us) {
    int64_t p = mc_code_to_um(s->p0);
    int64_t v = (int64_t)s->v0 * 40;                 /* µm/s          */
    int64_t a = (int64_t)s->a0 * 1000;               /* µm/s²         */
    int64_t j = (int64_t)s->j * MC_UM_PER_M;         /* µm/s³         */

    int64_t x = j * tau_us / 6 / MC_UM_PER_M + a / 2;
    x = x * tau_us / MC_UM_PER_M + v;
    x = x * tau_us / MC_UM_PER_M + p;
    return x;
}

static int64_t seg_speed_um_s(const mc_segment_t *s, int64_t tau_us) {
    int64_t v = (int64_t)s->v0 * 40;                 /* µm/s          */
    int64_t a = (int64_t)s->a0 * 1000;               /* µm/s²         */
    int64_t j = (int64_t)s->j * MC_UM_PER_M;         /* µm/s³         */

    /* v(τ) = v0 + a·τ/1e6 + j·τ²/(2·1e12) */
    return v + a * tau_us / MC_UM_PER_M
             + j * tau_us / MC_UM_PER_M * tau_us / 2 / MC_UM_PER_M;
}

static int32_t seg_accel_um_s2(const mc_segment_t *s, int64_t tau_us) {
    /* a(τ) = a0 + j·τ; with j in µm/s³ and τ in µs this is a0 + j_code·τ */
    return (int32_t)((int64_t)s->a0 * 1000 + (int64_t)s->j * tau_us);
}

int32_t mc_move_to_delta_steps(int32_t current_steps, int32_t target_um,
                               int32_t steps_per_mm_q16) {
    return mc_move_to_delta_steps_span(current_steps, target_um,
                                       steps_per_mm_q16, 0);
}

int32_t mc_move_to_delta_steps_span(int32_t current_steps, int32_t target_um,
                                    int32_t steps_per_mm_q16,
                                    int32_t span_steps) {
    if (steps_per_mm_q16 <= 0)
        return 0;
    /* target_um and the step count share one system: top is 0, down is
     * positive. */
    int64_t mag = mc_um_to_steps_q16(target_um, steps_per_mm_q16);
    /* FR-MOT-017: with a stored range the manual move-to is held at the
     * stroke, in step space so the hold is exact and not re-quantised. */
    if (span_steps > 0 && mag > span_steps)
        mag = span_steps;
    return (int32_t)(mag - current_steps);
}

int mc_transition_speed_accel(int32_t delta_steps, uint32_t duration_ms,
                              uint32_t *speed_hz, uint32_t *accel_hz2) {
    if (speed_hz == 0 || accel_hz2 == 0 || duration_ms == 0)
        return -1;
    const uint32_t d = (uint32_t)(delta_steps < 0 ? -delta_steps : delta_steps);
    if (d == 0) {
        *speed_hz = 32;
        *accel_hz2 = 32;
        return 0;
    }
    const uint64_t t2 = (uint64_t)duration_ms * duration_ms;
    uint64_t a = (4ull * d * 1000ull * 1000ull) / t2;
    uint64_t v = (2ull * d * 1000ull) / duration_ms;
    if (a < 32) a = 32;
    if (v < 32) v = 32;
    if (a > 0xFFFFFFFFull) a = 0xFFFFFFFFull;
    if (v > 0xFFFFFFFFull) v = 0xFFFFFFFFull;
    *speed_hz = (uint32_t)v;
    *accel_hz2 = (uint32_t)a;
    return 0;
}

int32_t mc_segment_eval_um(const mc_segment_t *seg, int64_t tau_us) {
    if (seg == 0 || tau_us < 0)
        return -1;
    return (int32_t)seg_eval_um(seg, tau_us);
}

int32_t mc_segment_speed_um_s(const mc_segment_t *seg, int64_t tau_us) {
    if (seg == 0 || tau_us < 0)
        return -1;
    return (int32_t)seg_speed_um_s(seg, tau_us);
}

int32_t mc_segment_accel_um_s2(const mc_segment_t *seg, int64_t tau_us) {
    if (seg == 0 || tau_us < 0)
        return -1;
    return seg_accel_um_s2(seg, tau_us);
}

void mc_core_reset(void) {
    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        g_axes[i].seg.p0 = 0;
        g_axes[i].seg.v0 = 0;
        g_axes[i].seg.a0 = 0;
        g_axes[i].seg.j  = 0;
        g_axes[i].start_us = 0;
        g_axes[i].tseg_us = 0;
        g_axes[i].state = MC_AXIS_IDLE;
        g_axes[i].fault = 0;
        g_axes[i].held_um = 0;
        g_axes[i].step_pos = 0;
        g_axes[i].tr_active = 0;
        g_axes[i].corr_active = 0;
        g_axes[i].corr_start_us = 0;
        g_axes[i].prev_valid = 0;
        g_axes[i].managed = 0;
        g_axes[i].lim_valid = 0;
        g_axes[i].lim_pos_um = 0;
        g_axes[i].lim_v_um_s = 0;
    }
}

/* ------------------------------------------------------------------ */
/*  Fly-side transition (todo/18): policy, planner, join repair        */
/* ------------------------------------------------------------------ */

static int64_t i64_abs(int64_t v) { return v < 0 ? -v : v; }

/* Round num/den (den != 0) to nearest, halves away from zero. */
static int64_t div_round(int64_t num, int64_t den) {
    if (den < 0) { num = -num; den = -den; }
    if (num >= 0) return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}

/* Floor integer square root (Newton from above; no libm on the Fly). */
static int64_t i64_isqrt(int64_t v) {
    if (v <= 0) return 0;
    int64_t x = 1;
    while (x <= 3037000499LL && x * x < v) x *= 2;
    for (;;) {
        const int64_t y = (x + v / x) / 2;
        if (y >= x) break;
        x = y;
    }
    return x;
}

/* s = τ/d in Q24 — the normalised basis the coefficients live in. */
#define TR_S_Q24 (1LL << 24)

static int64_t tr_s_q24(const mc_transition_t *tr, int32_t tau_us) {
    return div_round((int64_t)tau_us << 24, tr->d_us);
}

/* Acceleration at a basis point s:
 * a = (2c2 + 6c3·s + 12c4·s² + 20c5·s³)·10¹²/d², staged. */
static int64_t tr_accel(const mc_transition_t *tr, int64_t s_q24) {
    int64_t x = div_round(s_q24 * (20 * (int64_t)tr->c5_um), TR_S_Q24) +
                12 * (int64_t)tr->c4_um;
    x = div_round(s_q24 * x, TR_S_Q24) + 6 * (int64_t)tr->c3_um;
    x = div_round(s_q24 * x, TR_S_Q24) + 2 * (int64_t)tr->c2_um;
    return div_round(x * 1000000, tr->d_us) * 1000000 / tr->d_us;
}

int32_t mc_transition_accel_um_s2(const mc_transition_t *tr, int32_t tau_us) {
    if (tr == 0 || tau_us < 0)
        return -1;
    if (tau_us > tr->d_us)
        tau_us = tr->d_us;
    return (int32_t)tr_accel(tr, tr_s_q24(tr, tau_us));
}

int mc_transition_plan(int32_t p_from_um, int32_t v_from_ums,
                       int32_t p_to_um, int32_t v_to_ums,
                       int32_t d_us, mc_transition_t *out) {
    if (out == 0 || d_us <= 0)
        return -1;
    if (p_from_um < 0 || p_from_um > 2000000 ||
        p_to_um < 0 || p_to_um > 2000000)
        return -1;
    if (v_from_ums < -1310720 || v_from_ums > 1310719 ||
        v_to_ums < -1310720 || v_to_ums > 1310719)
        return -1;

    /* The baker's Hermite solve (hbp.cpp) in the normalised basis, one
     * rounded division per coefficient:  c1 = v0·d/10⁶,
     * c2 = 3Δp − (4v0+2v1)·d/2·10⁻⁶,  c3 = (v0+v1)·d/10⁶ − 2Δp.
     * Normalising at plan time is what keeps the evaluation exact: a
     * raw-τ Horner amplifies its rounding residual by τ², which breaks
     * the join tolerance once d passes ~8 s; here every stage rounds to
     * < 1 µm and nothing is amplified, for any d up to the ceiling. */
    const int64_t dp = (int64_t)p_to_um - p_from_um;
    out->p0_um = p_from_um;
    out->v0_ums = v_from_ums;
    out->c1_um = (int32_t)div_round((int64_t)v_from_ums * d_us, 1000000);
    out->c2_um = (int32_t)(3 * dp - div_round(
        (4 * (int64_t)v_from_ums + 2 * (int64_t)v_to_ums) * d_us, 2000000));
    out->c3_um = (int32_t)(div_round(
        ((int64_t)v_from_ums + v_to_ums) * d_us, 1000000) - 2 * dp);
    out->c4_um = 0;
    out->c5_um = 0;
    out->d_us = d_us;

    /* The ends must land inside the join tolerance the node checks with,
     * and the interior must stay inside the travel: overshoot is allowed,
     * hitting an end stop is not. */
    const int32_t p_end = mc_transition_eval_um(out, d_us);
    if (p_end < 0 || p_end > 2000000)
        return -1;
    if (i64_abs((int64_t)mc_um_to_code(p_end) -
                (int64_t)mc_um_to_code(p_to_um)) > 1)
        return -1;
    if (i64_abs((int64_t)mc_transition_speed_um_s(out, d_us) -
                (int64_t)v_to_ums) > 40)
        return -1;

    /* Interior extrema sit exactly at the zeros of the speed — a
     * quadratic in s: 3·c3·s² + 2·c2·s + c1 = 0.  Check those points
     * analytically; sampling can miss a dip between samples, and a
     * 48 µm dip is still a stop hit. */
    const int64_t c1 = out->c1_um, c2 = out->c2_um, c3 = out->c3_um;
    int64_t s_roots[2];
    int n_roots = 0;
    if (c3 != 0) {
        const int64_t disc = 4 * c2 * c2 - 12 * c3 * c1;
        if (disc >= 0) {
            const int64_t s = i64_isqrt(disc);
            s_roots[0] = div_round((-2 * c2 - s) * TR_S_Q24, 6 * c3);
            s_roots[1] = div_round((-2 * c2 + s) * TR_S_Q24, 6 * c3);
            n_roots = 2;
        }
    } else if (c2 != 0) {
        s_roots[0] = div_round(-c1 * TR_S_Q24, 2 * c2);
        n_roots = 1;
    }
    for (int k = 0; k < n_roots; ++k) {
        if (s_roots[k] <= 0 || s_roots[k] >= TR_S_Q24)
            continue;   /* extremum outside the profile */
        const int32_t pi = mc_transition_eval_um(
            out, (int32_t)div_round(s_roots[k] * d_us, TR_S_Q24));
        if (pi < 0 || pi > 2000000)
            return -1;
    }
    return 0;
}

int32_t mc_transition_eval_um(const mc_transition_t *tr, int32_t tau_us) {
    if (tr == 0 || tau_us < 0)
        return -1;
    if (tau_us > tr->d_us)
        tau_us = tr->d_us;
    /* p = p0 + s·(c1 + s·(c2 + s·(c3 + s·(c4 + s·c5)))), s = τ/d in Q24. */
    const int64_t s = tr_s_q24(tr, tau_us);
    int64_t x = div_round(s * tr->c5_um, TR_S_Q24) + tr->c4_um;
    x = div_round(s * x, TR_S_Q24) + tr->c3_um;
    x = div_round(s * x, TR_S_Q24) + tr->c2_um;
    x = div_round(s * x, TR_S_Q24) + tr->c1_um;
    return (int32_t)(tr->p0_um + div_round(s * x, TR_S_Q24));
}

int32_t mc_transition_speed_um_s(const mc_transition_t *tr, int32_t tau_us) {
    if (tr == 0 || tau_us < 0)
        return -1;
    if (tau_us > tr->d_us)
        tau_us = tr->d_us;
    /* v = (c1 + s·(2c2 + s·(3c3 + s·(4c4 + s·5c5))))·10⁶/d. */
    const int64_t s = tr_s_q24(tr, tau_us);
    int64_t x = div_round(s * (5 * (int64_t)tr->c5_um), TR_S_Q24) +
                4 * (int64_t)tr->c4_um;
    x = div_round(s * x, TR_S_Q24) + 3 * (int64_t)tr->c3_um;
    x = div_round(s * x, TR_S_Q24) + 2 * (int64_t)tr->c2_um;
    x = div_round(s * x, TR_S_Q24) + tr->c1_um;
    return (int32_t)div_round(x * 1000000, tr->d_us);
}

static int transition_duration_axis(int axis, int32_t p_from_um,
                                    int32_t v_from_ums, int32_t p_to_um,
                                    int32_t v_to_ums, int32_t *d_us) {
    if (d_us == 0)
        return -1;
    if (p_from_um < 0 || p_from_um > 2000000 ||
        p_to_um < 0 || p_to_um > 2000000)
        return -1;
    if (v_from_ums < -1310720 || v_from_ums > 1310719 ||
        v_to_ums < -1310720 || v_to_ums > 1310719)
        return -1;
    mc_axis_motion_t m;
    if (mc_axis_motion(axis, &m) != 0)
        return -1;
    const int64_t v_cap = m.max_speed_um_s;
    const int64_t a_cap = m.max_accel_um_s2;

    /* Closed-form duration — no search, no sampling.  Acceleration is
     * linear in τ, so its extremes are the ends, and the triangle
     * inequality over the Hermite basis gives |a| ≤ 6|Δp|/T² + c/T for
     * c = 4|v₀|+2|v₁| (start end) and c = 2|v₀|+4|v₁| (end end).
     * Inverting A·T² + c·T − 6|Δp| ≥ 0 bounds T from below: exact at
     * rest, conservative otherwise, never faster than the policy. */
    const int64_t adp = i64_abs((int64_t)p_to_um - p_from_um);
    const int64_t av0 = i64_abs(v_from_ums);
    const int64_t av1 = i64_abs(v_to_ums);
    const int64_t v_max = av0 > av1 ? av0 : av1;
    const int64_t v_lim = v_max > v_cap ?
                              v_max : v_cap;
    int64_t t = MC_TRANSITION_D_US;
    for (int k = 0; k < 2; ++k) {
        const int64_t c = k == 0 ? 4 * av0 + 2 * av1 : 2 * av0 + 4 * av1;
        const int64_t ta = div_round(
            (c + i64_isqrt(c * c +
             24 * (int64_t)a_cap * adp)) * 1000000,
            2 * (int64_t)a_cap);
        if (ta > t) t = ta;
    }
    /* Speed: the basis coefficients satisfy |c₀(s)|+|c₁(s)| ≤ 1, so
     * |v| ≤ max(|v₀|,|v₁|) + 1.5|Δp|/T.  Below the limit the Δp term
     * must fit the headroom; with the boundary at the limit it must fit
     * the limit itself (3|Δp|/v_lim is a valid closed form). */
    const int64_t tv = v_lim > v_max ?
        div_round(3 * adp * 1000000, 2 * (v_lim - v_max)) :
        div_round(3 * adp * 1000000, v_lim);
    if (tv > t) t = tv;
    if (t > MC_TRANSITION_D_MAX_US) t = MC_TRANSITION_D_MAX_US;

    mc_transition_t tr;
    if (mc_transition_plan(p_from_um, v_from_ums, p_to_um, v_to_ums,
                           (int32_t)t, &tr) != 0)
        return -1;

    /* Exact limit check at the one candidate — the closed forms are
     * bounds, this is the truth.  Speed vertex: dv/ds = 2·c2 + 6·c3·s = 0.
     * Acceleration ends: a(0) and a(1) from the basis. */
    if (tr.c3_um != 0) {
        const int64_t s_v =
            div_round(-(int64_t)tr.c2_um * TR_S_Q24, 3 * (int64_t)tr.c3_um);
        if (s_v > 0 && s_v < TR_S_Q24) {
            const int32_t v = mc_transition_speed_um_s(
                &tr, (int32_t)div_round(s_v * tr.d_us, TR_S_Q24));
            if (i64_abs(v) > v_lim)
                return -1;
        }
    }
    const int64_t a0 = tr_accel(&tr, 0);
    const int64_t a1 = tr_accel(&tr, TR_S_Q24);
    if (a0 < MC_ACCEL_FLOOR_UM || a0 > a_cap ||
        a1 < MC_ACCEL_FLOOR_UM || a1 > a_cap)
        return -1;

    *d_us = (int32_t)t;
    return 0;
}

int mc_transition_duration(int32_t p_from_um, int32_t v_from_ums,
                           int32_t p_to_um, int32_t v_to_ums,
                           int32_t *d_us) {
    return transition_duration_axis(0, p_from_um, v_from_ums, p_to_um,
                                    v_to_ums, d_us);
}

/* ------------------------------------------------------------------ */
/*  Fly-side correction: the tracking loop                             */
/* ------------------------------------------------------------------ */

/* Delta-space magnitude cap: a correction measures the distance between two
 * show positions (the wire travel is 0…2 000 000 µm), so this is generous —
 * it only keeps the int32 basis coefficients from overflowing on a caller
 * that hands over an absurd delta. */
static const int32_t kMaxCorrectionDeltaUm = 600000000;

static int i32_fits(int64_t v) {
    return v >= -2147483647LL && v <= 2147483647LL;
}

int mc_correction_plan_ex(int32_t dp_um, int32_t dv_ums, int32_t da_ums2,
                          int32_t d_us, mc_transition_t *out) {
    if (out == 0 || d_us <= 0)
        return -1;
    if (dp_um < -kMaxCorrectionDeltaUm || dp_um > kMaxCorrectionDeltaUm)
        return -1;
    if (dv_ums < -1310720 || dv_ums > 1310719)
        return -1;
    if (da_ums2 < -20000000 || da_ums2 > 20000000)
        return -1;

    /* Quintic Hermite in the normalised basis, matching the end state
     * (0, 0, 0).  c2 carries the initial acceleration; the solve below
     * derives c3..c5 from the three end conditions. */
    const int64_t T = d_us;
    const int64_t c1 = div_round((int64_t)dv_ums * T, 1000000);
    const int64_t t2 = div_round(T * T, 1000000);   /* T² in µs·s */
    const int64_t c2 = div_round((int64_t)da_ums2 * t2, 2000000);
    const int64_t d1 = -(int64_t)dp_um - c1 - c2;
    const int64_t d2 = -c1 - 2 * c2;
    const int64_t d3 = -2 * c2;
    const int64_t c5 = div_round(d3 + 12 * d1 - 6 * d2, 2);
    const int64_t c4 = d2 - 3 * d1 - 2 * c5;
    const int64_t c3 = d1 - c4 - c5;
    if (!i32_fits(c1) || !i32_fits(c2) || !i32_fits(c3) ||
        !i32_fits(c4) || !i32_fits(c5))
        return -1;
    out->p0_um = dp_um;
    out->v0_ums = dv_ums;
    out->c1_um = (int32_t)c1;
    out->c2_um = (int32_t)c2;
    out->c3_um = (int32_t)c3;
    out->c4_um = (int32_t)c4;
    out->c5_um = (int32_t)c5;
    out->d_us = d_us;

    const int32_t p_end = mc_transition_eval_um(out, d_us);
    if (i64_abs((int64_t)mc_um_to_code(p_end)) > 1)
        return -1;
    if (i64_abs((int64_t)mc_transition_speed_um_s(out, d_us)) > 40)
        return -1;
    if (i64_abs((int64_t)mc_transition_accel_um_s2(out, d_us)) > 2000)
        return -1;
    return 0;
}

int mc_correction_plan(int32_t dp_um, int32_t dv_ums, int32_t d_us,
                       mc_transition_t *out) {
    return mc_correction_plan_ex(dp_um, dv_ums, 0, d_us, out);
}

static int correction_exact_ok(int32_t dp_um, int32_t dv_ums,
                               int32_t da_ums2, int32_t d_us,
                               int64_t v_lim, int64_t a_lim, int samples) {
    mc_transition_t tr;
    if (mc_correction_plan_ex(dp_um, dv_ums, da_ums2, d_us, &tr) != 0)
        return 0;
    for (int k = 0; k <= samples; ++k) {
        const int32_t tau = (int32_t)((int64_t)d_us * k / samples);
        const int32_t v = mc_transition_speed_um_s(&tr, tau);
        if (i64_abs((int64_t)v) > v_lim)
            return 0;
        const int64_t a = tr_accel(&tr, tr_s_q24(&tr, tau));
        if (i64_abs(a) > a_lim)
            return 0;
    }
    return 1;
}

static int correction_duration_axis(int axis_id, int32_t dp_um,
                                    int32_t dv_ums, int32_t da_ums2,
                                    int32_t *d_us) {
    if (d_us == 0)
        return -1;
    if (dp_um < -kMaxCorrectionDeltaUm || dp_um > kMaxCorrectionDeltaUm)
        return -1;
    if (dv_ums < -1310720 || dv_ums > 1310719)
        return -1;
    if (da_ums2 < -20000000 || da_ums2 > 20000000)
        return -1;
    mc_axis_motion_t m;
    if (mc_axis_motion(axis_id, &m) != 0)
        return -1;
    const int64_t av = i64_abs((int64_t)dv_ums);
    const int64_t aa = i64_abs((int64_t)da_ums2);
    const int64_t v_lim = (int64_t)m.max_speed_um_s > av
                              ? (int64_t)m.max_speed_um_s : av;
    const int64_t a_lim = (int64_t)m.max_accel_um_s2 > aa
                              ? (int64_t)m.max_accel_um_s2 : aa;

    if (correction_exact_ok(dp_um, dv_ums, da_ums2, MC_TRANSITION_D_US,
                            v_lim, a_lim, 32)) {
        *d_us = MC_TRANSITION_D_US;
        return 0;
    }
    /* The peak of a quintic over T is not monotonic in T, so scan the
     * stretch interval in 250 ms steps and take the first feasible T
     * (the policy floor is only the preferred time, not a deadline). */
    for (int64_t t = MC_TRANSITION_D_US + 250000;
         t <= MC_TRANSITION_D_MAX_US; t += 250000) {
        if (!correction_exact_ok(dp_um, dv_ums, da_ums2, (int32_t)t,
                                 v_lim, a_lim, 16))
            continue;
        if (correction_exact_ok(dp_um, dv_ums, da_ums2, (int32_t)t,
                                v_lim, a_lim, 64)) {
            *d_us = (int32_t)t;
            return 0;
        }
    }
    return -1;
}

int mc_correction_duration(int32_t dp_um, int32_t dv_ums, int32_t *d_us) {
    return correction_duration_axis(0, dp_um, dv_ums, 0, d_us);
}

int mc_correction_duration_ex(int32_t dp_um, int32_t dv_ums,
                              int32_t da_ums2, int32_t *d_us) {
    return correction_duration_axis(0, dp_um, dv_ums, da_ums2, d_us);
}

int mc_correction_start_ex(int axis_id, int64_t t_start_us, int32_t dp_um,
                           int32_t dv_ums, int32_t da_ums2,
                           int32_t *d_us_out) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT || d_us_out == 0)
        return -1;
    mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state == MC_AXIS_IDLE)
        return -1;   /* position unknown; seed first */
    int32_t d = 0;
    if (correction_duration_axis(axis_id, dp_um, dv_ums, da_ums2, &d) != 0)
        return -1;
    if (mc_correction_plan_ex(dp_um, dv_ums, da_ums2, d, &ax->corr) != 0)
        return -1;
    ax->corr_active = 1;
    ax->corr_start_us = t_start_us;
    *d_us_out = d;
    return 0;
}

int mc_correction_start(int axis_id, int64_t t_start_us, int32_t dp_um,
                        int32_t dv_ums, int32_t *d_us_out) {
    return mc_correction_start_ex(axis_id, t_start_us, dp_um, dv_ums, 0,
                                  d_us_out);
}

void mc_correction_stop(int axis_id) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return;
    g_axes[axis_id].corr_active = 0;
    g_axes[axis_id].corr_start_us = 0;
}

int mc_axis_speed_um_s(int axis_id, int64_t t_us, int32_t *v_ums) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT || v_ums == 0)
        return -1;
    const mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state == MC_AXIS_PLAYING) {
        if (t_us < ax->start_us && ax->prev_valid) {
            int64_t pt = t_us - ax->prev_start_us;
            if (pt < 0) pt = 0;
            if (pt > ax->prev_tseg_us) pt = ax->prev_tseg_us;
            int32_t v = (int32_t)seg_speed_um_s(&ax->prev_seg, pt);
            if (ax->corr_active && t_us >= ax->corr_start_us)
                v += mc_transition_speed_um_s(
                    &ax->corr, (int32_t)(t_us - ax->corr_start_us));
            *v_ums = v;
            return 0;
        }
        int64_t tau = t_us - ax->start_us;
        if (tau < 0)
            tau = 0;
        if (tau > ax->tseg_us)
            tau = ax->tseg_us;
        int32_t v;
        if (ax->tr_active) {
            v = mc_transition_speed_um_s(&ax->tr, (int32_t)tau);
        } else {
            v = (int32_t)seg_speed_um_s(&ax->seg, tau);
            if (ax->corr_active && t_us >= ax->corr_start_us)
                v += mc_transition_speed_um_s(
                    &ax->corr, (int32_t)(t_us - ax->corr_start_us));
        }
        *v_ums = v;
        return 0;
    }
    if (ax->state == MC_AXIS_HOLD)
        *v_ums = 0;
    else
        return -1;
    return 0;
}

int mc_axis_accel_um_s2(int axis_id, int64_t t_us, int32_t *a_ums2) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT || a_ums2 == 0)
        return -1;
    const mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state == MC_AXIS_PLAYING) {
        if (t_us < ax->start_us && ax->prev_valid) {
            int64_t pt = t_us - ax->prev_start_us;
            if (pt < 0) pt = 0;
            if (pt > ax->prev_tseg_us) pt = ax->prev_tseg_us;
            int32_t a = seg_accel_um_s2(&ax->prev_seg, pt);
            if (ax->corr_active && t_us >= ax->corr_start_us)
                a += mc_transition_accel_um_s2(
                    &ax->corr, (int32_t)(t_us - ax->corr_start_us));
            *a_ums2 = a;
            return 0;
        }
        int64_t tau = t_us - ax->start_us;
        if (tau < 0)
            tau = 0;
        if (tau > ax->tseg_us)
            tau = ax->tseg_us;
        int32_t a;
        if (ax->tr_active) {
            a = mc_transition_accel_um_s2(&ax->tr, (int32_t)tau);
        } else {
            a = seg_accel_um_s2(&ax->seg, tau);
            if (ax->corr_active && t_us >= ax->corr_start_us)
                a += mc_transition_accel_um_s2(
                    &ax->corr, (int32_t)(t_us - ax->corr_start_us));
        }
        *a_ums2 = a;
        return 0;
    }
    if (ax->state == MC_AXIS_HOLD)
        *a_ums2 = 0;
    else
        return -1;
    return 0;
}

/* The axis end a joining frame is checked against: PLAYING -> the active
 * profile's planned end (a running transition reports its own end);
 * HOLD -> the held position at rest; IDLE -> *known = 0. */
int mc_axis_end(int axis_id, int32_t *p_code, int32_t *v_code,
                int *known) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return -1;
    const mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state == MC_AXIS_PLAYING) {
        if (ax->tr_active) {
            if (p_code != 0)
                *p_code = (int32_t)mc_um_to_code(
                    mc_transition_eval_um(&ax->tr, ax->tr.d_us));
            if (v_code != 0)
                *v_code = (int32_t)mc_speed_encode(
                    mc_transition_speed_um_s(&ax->tr, ax->tr.d_us));
        } else {
            if (p_code != 0)
                *p_code = (int32_t)mc_um_to_code((int32_t)seg_eval_um(
                    &ax->seg, ax->tseg_us));
            if (v_code != 0)
                *v_code = (int32_t)mc_speed_encode((int32_t)seg_speed_um_s(
                    &ax->seg, ax->tseg_us));
        }
        if (known != 0) *known = 1;
        return 0;
    }
    if (ax->state == MC_AXIS_HOLD) {
        if (p_code != 0)
            *p_code = (int32_t)mc_um_to_code(ax->held_um);
        if (v_code != 0) *v_code = 0;
        if (known != 0) *known = 1;
        return 0;
    }
    if (known != 0) *known = 0;
    return 0;
}

int mc_axis_seed(int axis_id, int32_t p_um) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return -1;
    if (p_um < 0 || p_um > 2000000)
        return -1;
    mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state != MC_AXIS_IDLE)
        return -1;
    ax->held_um = p_um;
    ax->step_pos = mc_um_to_steps_axis(axis_id, p_um);
    ax->state = MC_AXIS_HOLD;
    ax->fault = 0;
    ax->corr_active = 0;   /* a fresh seed starts with no correction */
    ax->managed = 0;
    ax->lim_valid = 1;
    ax->lim_pos_um = p_um;
    ax->lim_v_um_s = 0;
    return 0;
}

int mc_transition_push(int axis_id, int64_t t_start_us,
                       int32_t p_to_um, int32_t v_to_ums,
                       int32_t *d_us_out) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT || d_us_out == 0)
        return -1;
    if (p_to_um < 0 || p_to_um > 2000000 ||
        v_to_ums < -1310720 || v_to_ums > 1310719)
        return -1;
    mc_axis_t *ax = &g_axes[axis_id];

    int32_t p_from_um;
    int32_t v_from_ums;
    if (ax->state == MC_AXIS_PLAYING) {
        if (t_start_us < ax->start_us + ax->tseg_us)
            return -2;   /* mid-window: corruption, not a boundary */
        if (ax->tr_active) {
            p_from_um = mc_transition_eval_um(&ax->tr, ax->tr.d_us);
            v_from_ums = mc_transition_speed_um_s(&ax->tr, ax->tr.d_us);
        } else {
            p_from_um = (int32_t)seg_eval_um(&ax->seg, ax->tseg_us);
            v_from_ums = (int32_t)seg_speed_um_s(&ax->seg, ax->tseg_us);
        }
    } else if (ax->state == MC_AXIS_HOLD) {
        p_from_um = ax->held_um;
        v_from_ums = 0;
    } else {
        return -1;       /* IDLE: position unknown until seeded */
    }

    int32_t d_us = 0;
    mc_transition_t tr;
    if (transition_duration_axis(axis_id, p_from_um, v_from_ums, p_to_um,
                                 v_to_ums, &d_us) != 0)
        return -1;
    if (mc_transition_plan(p_from_um, v_from_ums, p_to_um, v_to_ums,
                           d_us, &tr) != 0)
        return -1;

    ax->tr = tr;
    ax->tr_active = 1;
    ax->start_us = t_start_us;
    ax->tseg_us = d_us;
    ax->state = MC_AXIS_PLAYING;
    ax->fault &= ~MC_FAULT_JOIN;   /* the delta is closed, not ignored */
    ax->held_um = mc_transition_eval_um(&tr, d_us);
    *d_us_out = d_us;
    return 0;
}

static int trajectory_push_common(int axis_id, int type, int64_t t_start_us,
                                  int64_t tseg_us, const mc_segment_t *seg,
                                  int check_join) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT || seg == 0 || tseg_us <= 0)
        return -1;

    mc_axis_t *ax = &g_axes[axis_id];

    if (type != 0) {
        ax->fault |= MC_FAULT_TYPE;
        return -1;
    }

    int32_t p0_um = mc_code_to_um(seg->p0);
    int64_t p_end = seg_eval_um(seg, tseg_us);
    int32_t a0_um = seg_accel_um_s2(seg, 0);
    int32_t a_end_um = seg_accel_um_s2(seg, tseg_us);

    /* p0 is a uint16 code, so mc_code_to_um(p0) is always 0…2,000,000. */
    if (p_end < 0 || p_end > 2000000) {
        ax->fault |= MC_FAULT_RANGE;
        ax->state = MC_AXIS_HOLD;
        ax->corr_active = 0;
        return -1;
    }
    if (a0_um < MC_ACCEL_FLOOR_UM || a_end_um < MC_ACCEL_FLOOR_UM) {
        ax->fault |= MC_FAULT_ACCEL;
        ax->state = MC_AXIS_HOLD;
        ax->corr_active = 0;
        return -1;
    }

    if (check_join && ax->state == MC_AXIS_PLAYING) {
        /* A window may not be accepted over a transition that has not
         * landed; the node waits for the landing before it activates. */
        if (ax->tr_active && t_start_us < ax->start_us + ax->tseg_us)
            return -1;
        int64_t prev_end;
        int32_t prev_v_code;
        if (ax->tr_active) {
            prev_end = mc_transition_eval_um(&ax->tr, ax->tr.d_us);
            prev_v_code = mc_speed_encode(
                mc_transition_speed_um_s(&ax->tr, ax->tr.d_us));
        } else {
            prev_end = seg_eval_um(&ax->seg, ax->tseg_us);
            prev_v_code =
                mc_speed_encode((int32_t)seg_speed_um_s(&ax->seg,
                                                        ax->tseg_us));
        }
        int32_t prev_end_code = mc_um_to_code((int32_t)prev_end);
        int32_t p_gap = (int32_t)seg->p0 - prev_end_code;
        int32_t v_gap = (int32_t)seg->v0 - prev_v_code;

        if (abs_i32(p_gap) > 1 || abs_i32(v_gap) > 1) {
            ax->state = MC_AXIS_HOLD;
            ax->fault |= MC_FAULT_JOIN;
            ax->corr_active = 0;
            if (ax->tr_active) {
                /* Hold where the axis actually was, not where the
                 * aborted transition aimed. */
                int64_t tau = t_start_us - ax->start_us;
                if (tau < 0)
                    tau = 0;
                if (tau > ax->tseg_us)
                    tau = ax->tseg_us;
                ax->held_um =
                    mc_transition_eval_um(&ax->tr, (int32_t)tau);
            } else {
                ax->held_um = (int32_t)prev_end;
            }
            ax->tr_active = 0;
            return -1;
        }
    } else if (check_join && ax->state == MC_AXIS_HOLD) {
        int32_t held_code = mc_um_to_code(ax->held_um);
        int32_t p_gap = (int32_t)seg->p0 - held_code;
        if (abs_i32(p_gap) > 1) {
            ax->fault |= MC_FAULT_JOIN;
            return -1;
        }
    }

    /* Keep the sub-step remainder across windows (whitepaper §4.7): only a
     * fresh axis is seeded from p0.  A running or held axis keeps its step
     * position, so the first chunk of the new segment absorbs the small
     * code-quantization gap instead of dropping it. */
    if (ax->state != MC_AXIS_PLAYING && ax->state != MC_AXIS_HOLD)
        ax->step_pos = mc_um_to_steps_axis(axis_id, p0_um);
    ax->managed = check_join ? 0 : 1;
    if (ax->state != MC_AXIS_PLAYING)
        ax->lim_valid = 0;
    if (ax->state == MC_AXIS_PLAYING) {
        /* Remember the segment being replaced: the node pushes a window up
         * to the chunk lookahead ahead of its T, and until that T the axis
         * is still on the previous segment. */
        ax->prev_seg = ax->seg;
        ax->prev_valid = 1;
        ax->prev_start_us = ax->start_us;
        ax->prev_tseg_us = ax->tseg_us;
    } else {
        ax->prev_valid = 0;
    }
    ax->seg = *seg;
    ax->start_us = t_start_us;
    ax->tseg_us = tseg_us;
    ax->state = MC_AXIS_PLAYING;
    ax->fault = 0;
    ax->tr_active = 0;   /* the window takes over from any transition */
    ax->held_um = (int32_t)p_end;
    return 0;
}

int mc_trajectory_push(int axis_id, int type, int64_t t_start_us,
                       int64_t tseg_us, const mc_segment_t *seg) {
    return trajectory_push_common(axis_id, type, t_start_us, tseg_us, seg, 1);
}

int mc_trajectory_push_managed(int axis_id, int type, int64_t t_start_us,
                               int64_t tseg_us, const mc_segment_t *seg) {
    return trajectory_push_common(axis_id, type, t_start_us, tseg_us, seg, 0);
}

int32_t mc_eval(int axis_id, int64_t t_us) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return -1;

    mc_axis_t *ax = &g_axes[axis_id];
    if (ax->state == MC_AXIS_PLAYING) {
        /* Before the active segment's timeline starts the axis is still on
         * the previous one (the node pushes a window up to the chunk
         * lookahead ahead of its T); a running correction rides it too. */
        if (t_us < ax->start_us && ax->prev_valid) {
            int64_t pt = t_us - ax->prev_start_us;
            if (pt < 0) pt = 0;
            if (pt > ax->prev_tseg_us) pt = ax->prev_tseg_us;
            int32_t p = (int32_t)seg_eval_um(&ax->prev_seg, pt);
            if (ax->corr_active && t_us >= ax->corr_start_us)
                p += mc_transition_eval_um(&ax->corr,
                                           (int32_t)(t_us - ax->corr_start_us));
            return p;
        }
        int64_t tau = t_us - ax->start_us;
        if (tau < 0)
            tau = 0;
        if (tau > ax->tseg_us)
            tau = ax->tseg_us;
        if (ax->tr_active)
            return mc_transition_eval_um(&ax->tr, (int32_t)tau);
        /* The tracking loop: the axis is the animation plus a running
         * correction; past the correction's landing it adds zero
         * (mc_transition_eval_um clamps to the profile's end). */
        int32_t p = (int32_t)seg_eval_um(&ax->seg, tau);
        if (ax->corr_active && t_us >= ax->corr_start_us)
            p += mc_transition_eval_um(&ax->corr,
                                       (int32_t)(t_us - ax->corr_start_us));
        return p;
    }
    if (ax->state == MC_AXIS_HOLD)
        return ax->held_um;
    return -1;
}

int mc_axis_state(int axis_id) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return -1;
    return g_axes[axis_id].state;
}

int mc_axis_fault_flags(int axis_id) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return 0;
    return g_axes[axis_id].fault;
}

int32_t mc_axis_held_um(int axis_id) {
    if (axis_id < 0 || axis_id >= MC_AXIS_COUNT)
        return -1;
    return g_axes[axis_id].held_um;
}

/* ------------------------------------------------------------------ */
/*  Steps and chunks (S1–S8; whitepaper §4.7, §5.3, §5.4)              */
/* ------------------------------------------------------------------ */

int32_t mc_steps_per_mm_q16(void) {
    return MC_STEPS_PER_MM_Q16;
}

static int64_t round_div(int64_t num, int64_t den) {
    if (num >= 0)
        return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}

int32_t mc_steps_per_mm_q16_from_drum(uint16_t circumference_0p1mm,
                                      uint16_t microsteps) {
    if (circumference_0p1mm == 0)
        return MC_STEPS_PER_MM_Q16;
    if (circumference_0p1mm < 200 || circumference_0p1mm > 4000)
        return 0;
    const uint16_t micro = microsteps ? microsteps : MC_DEFAULT_MICROSTEPS;
    /* 200 full steps/rev × microsteps; steps/mm =
     * (200·micro) / (circ_0p1mm / 10) = 2000·micro / circ_0p1mm.
     * The divisor is C, the load travel of one payout revolution.
     * N×C/2 is the one-way length because N includes the return. */
    const int64_t q16 =
        ((int64_t)2000 * micro * 65536 + circumference_0p1mm / 2) /
        circumference_0p1mm;
    if (q16 < MC_STEPS_PER_MM_Q16_MIN || q16 > MC_STEPS_PER_MM_Q16_MAX)
        return 0;
    return (int32_t)q16;
}

int32_t mc_steps_per_mm_q16_from_circumference_0p1mm(
    uint16_t circumference_0p1mm) {
    return mc_steps_per_mm_q16_from_drum(circumference_0p1mm,
                                         MC_DEFAULT_MICROSTEPS);
}

static void derive_from_q16(int32_t q16, uint16_t microsteps,
                            uint32_t max_steps_s, int32_t v_max_um_s,
                            int32_t a_max_um_s2, mc_axis_motion_t *out) {
    const uint32_t steps = max_steps_s ? max_steps_s
                                       : (uint32_t)MC_DEFAULT_MAX_STEPS_S;
    const int32_t v_max = v_max_um_s > 0 ? v_max_um_s
                                         : MC_DEFAULT_V_MAX_UM_S;
    const int32_t a_max = a_max_um_s2 > 0 ? a_max_um_s2
                                          : MC_DEFAULT_A_MAX_UM_S2;
    /* µm/s = steps/s × 65536/q16 × 1000; q16 can be as low as 100000,
     * steps ≤ 200000 -> product fits int64. */
    int64_t physical_um = (int64_t)steps * 65536LL * 1000LL / q16;
    if (physical_um > 1310720) physical_um = 1310720;
    int64_t effective_um = physical_um < v_max ? physical_um : v_max;
    out->steps_per_mm_q16 = q16;
    out->physical_speed_um_s = (int32_t)physical_um;
    out->max_speed_um_s = (int32_t)effective_um;
    out->max_accel_um_s2 = a_max;
    out->max_speed_steps_s = (int32_t)round_div(
        effective_um * (int64_t)q16, 1000LL * 65536LL);
    out->max_accel_steps_s2 = (int32_t)round_div(
        (int64_t)a_max * (int64_t)q16, 1000LL * 65536LL);
    out->max_stroke_steps = (int32_t)round_div(
        (int64_t)MC_AUTHORING_STROKE_UM * (int64_t)q16,
        1000LL * 65536LL);
    (void)microsteps;
}

int mc_derive_axis_motion(uint16_t circumference_0p1mm, uint16_t microsteps,
                          uint32_t max_steps_s, int32_t v_max_um_s,
                          int32_t a_max_um_s2, mc_axis_motion_t *out) {
    if (out == 0)
        return -1;
    const uint16_t micro = microsteps ? microsteps : MC_DEFAULT_MICROSTEPS;
    int32_t q16;
    if (circumference_0p1mm == 0) {
        q16 = MC_STEPS_PER_MM_Q16;
    } else {
        q16 = mc_steps_per_mm_q16_from_drum(circumference_0p1mm, micro);
        if (q16 == 0)
            return -1;
    }
    derive_from_q16(q16, micro, max_steps_s, v_max_um_s, a_max_um_s2, out);
    return 0;
}

int mc_derive_motion_from_q16(int32_t q16, uint32_t max_steps_s,
                              int32_t v_max_um_s, int32_t a_max_um_s2,
                              mc_axis_motion_t *out) {
    if (out == 0 || q16 <= 0 || q16 > MC_STEPS_PER_MM_Q16_MAX)
        return -1;
    derive_from_q16(q16, MC_DEFAULT_MICROSTEPS, max_steps_s, v_max_um_s,
                    a_max_um_s2, out);
    return 0;
}

int mc_set_axis_motion(int axis, uint16_t circumference_0p1mm,
                       uint16_t microsteps, uint32_t max_steps_s,
                       int32_t v_max_um_s, int32_t a_max_um_s2) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    mc_axis_motion_t m;
    if (mc_derive_axis_motion(circumference_0p1mm, microsteps, max_steps_s,
                              v_max_um_s, a_max_um_s2, &m) != 0)
        return -1;
    g_steps_per_mm_q16[axis] = m.steps_per_mm_q16;
    g_axis_microsteps[axis] = microsteps ? microsteps : MC_DEFAULT_MICROSTEPS;
    g_axis_max_steps_s[axis] = max_steps_s ? max_steps_s
                                           : (uint32_t)MC_DEFAULT_MAX_STEPS_S;
    g_axis_v_max_um_s[axis] = v_max_um_s > 0 ? v_max_um_s
                                             : MC_DEFAULT_V_MAX_UM_S;
    g_axis_a_max_um_s2[axis] = a_max_um_s2 > 0 ? a_max_um_s2
                                               : MC_DEFAULT_A_MAX_UM_S2;
    return 0;
}

int mc_set_axis_motion_limits(int axis, uint32_t max_steps_s,
                              int32_t v_max_um_s, int32_t a_max_um_s2) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    if (v_max_um_s <= 0 || a_max_um_s2 <= 0 || max_steps_s == 0 ||
        max_steps_s > 0xFFFF)
        return -1;
    g_axis_max_steps_s[axis] = max_steps_s;
    g_axis_v_max_um_s[axis] = v_max_um_s;
    g_axis_a_max_um_s2[axis] = a_max_um_s2;
    return 0;
}

int mc_axis_motion(int axis, mc_axis_motion_t *out) {
    if (axis < 0 || axis >= MC_AXIS_COUNT || out == 0)
        return -1;
    derive_from_q16(g_steps_per_mm_q16[axis], g_axis_microsteps[axis],
                    g_axis_max_steps_s[axis], g_axis_v_max_um_s[axis],
                    g_axis_a_max_um_s2[axis], out);
    return 0;
}

uint16_t mc_axis_microsteps(int axis) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    return g_axis_microsteps[axis];
}

uint16_t mc_home_min_turns(int32_t steps_per_mm_q16, uint16_t microsteps) {
    if (steps_per_mm_q16 <= 0 || microsteps == 0)
        return MC_HOME_MIN_TURNS;
    /* Worst case unwind + wind over the 6 m travel:
     * turns = 6000 mm × steps/mm / (200 × microsteps). */
    const int64_t num = 6000LL * (int64_t)steps_per_mm_q16;
    const int64_t den = 65536LL * 200LL * (int64_t)microsteps;
    const int64_t turns = (num + den - 1) / den;
    return turns > 0xFFFF ? 0xFFFF : (uint16_t)turns;
}

int64_t mc_um_to_steps_q16(int64_t um, int32_t steps_per_mm_q16) {
    if (steps_per_mm_q16 <= 0)
        return 0;
    /* steps = round(um µm / 1000 · q16 / 65536).  The /1000 turns µm into mm;
     * the /65536 undoes the Q16 steps-per-mm scaling.  This is the single
     * distance→steps implementation: move-to, jog, the default-calibration and
     * the per-axis paths all route through it, so they cannot drift apart
     * (the jog path once inlined it and dropped the /1000 — a 1000× error). */
    return round_div(um * steps_per_mm_q16, 1000LL * 65536LL);
}

int32_t mc_um_to_steps(int32_t um) {
    return (int32_t)mc_um_to_steps_q16(um, MC_STEPS_PER_MM_Q16);
}

int32_t mc_steps_to_um(int32_t steps) {
    /* um = round(steps × 1000 mm × 65536 / steps_per_mm_q16) */
    return (int32_t)round_div((int64_t)steps * 1000LL * 65536LL,
                              (int64_t)MC_STEPS_PER_MM_Q16);
}

int mc_set_axis_steps_per_mm_q16(int axis, int32_t q16) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    if (q16 < MC_STEPS_PER_MM_Q16_MIN || q16 > MC_STEPS_PER_MM_Q16_MAX)
        return -1;
    g_steps_per_mm_q16[axis] = q16;
    return 0;
}

int32_t mc_axis_steps_per_mm_q16(int axis) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    return g_steps_per_mm_q16[axis];
}

int mc_set_axis_span_um(int axis, int32_t um) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    if (um < 0)
        return -1;
    g_axis_span_um[axis] = um;
    return 0;
}

int32_t mc_axis_span_um(int axis) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    return g_axis_span_um[axis];
}

int mc_set_axis_floor_um(int axis, int32_t um) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return -1;
    if (um < 0)
        return -1;
    g_axis_floor_um[axis] = um;
    return 0;
}

int32_t mc_axis_floor_um(int axis) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    return g_axis_floor_um[axis];
}

int32_t mc_steps_per_mm_or_default_q16(int32_t axis_q16) {
    return axis_q16 > 0 ? axis_q16 : mc_steps_per_mm_q16();
}

int32_t mc_stop_decel_steps_s2(int axis) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    mc_axis_motion_t m;
    if (mc_axis_motion(axis, &m) != 0)
        return 0;
    return m.max_accel_steps_s2;
}

int32_t mc_um_to_steps_axis(int axis, int32_t um) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    return mc_um_to_steps_q16(um, g_steps_per_mm_q16[axis]);
}

int32_t mc_steps_to_um_axis(int axis, int32_t steps) {
    if (axis < 0 || axis >= MC_AXIS_COUNT)
        return 0;
    return (int32_t)round_div((int64_t)steps * 1000LL * 65536LL,
                              (int64_t)g_steps_per_mm_q16[axis]);
}

/* Exact band-edge step count for a µm position at calibration q — the
 * floor/ceil counterpart of the q16 conversion, for the FR-MOT-017 band
 * hold in mc_step_chunk.  The production core carries no 64-bit or float
 * arithmetic, and um·q16 needs 46 bits, so both factors are split: um into
 * whole mm plus the remaining µm, q into whole steps/mm plus its Q16
 * fraction.  Every intermediate product then stays within int32 over the
 * full type range (um ≤ 2.5e6 µm, q ≤ 2e7). */
static int32_t mc_edge_steps_q16(int32_t um, int32_t q, int ceil_result) {
    const int32_t s_mm = um / 1000;
    const int32_t s_um = um % 1000;
    const int32_t q_mm = q / 65536;
    const int32_t q_um = q % 65536;
    const int32_t p = s_mm * q_um;
    const int32_t g = s_um * q_mm;
    /* um·q = 65 536 000·(s_mm·q_mm + p/65536 + g/1000) + rem */
    const int32_t rem = 1000 * (p % 65536) + 65536 * (g % 1000)
                      + s_um * q_um;
    return s_mm * q_mm + p / 65536 + g / 1000
         + (rem + (ceil_result ? 65536000 - 1 : 0)) / 65536000;
}

/* Managed paths keep the composite commanded motion inside the axis's
 * derived speed/acceleration limits.  While the analytic trajectory is
 * feasible the target passes through unchanged (so the smooth quintic
 * correction is not touched); only an out-of-limit request is clamped. */
static int32_t limit_managed_target(int axis, int64_t t_us, int32_t chunk_us,
                                    int32_t um) {
    mc_axis_t *ax = &g_axes[axis];
    mc_axis_motion_t m;
    if (mc_axis_motion(axis, &m) != 0)
        return um;
    const int64_t vmax = m.max_speed_um_s;
    const int64_t amax = m.max_accel_um_s2;
    const int64_t floor_a = MC_ACCEL_FLOOR_UM;
    const int64_t dt = chunk_us;

    if (!ax->lim_valid) {
        const int64_t tp = t_us - chunk_us;
        int32_t v0 = 0;
        ax->lim_pos_um = mc_eval(axis, tp);
        mc_axis_speed_um_s(axis, tp, &v0);
        ax->lim_v_um_s = v0;
        ax->lim_valid = 1;
    }
    int32_t v_des = 0, a_des = 0;
    mc_axis_speed_um_s(axis, t_us, &v_des);
    mc_axis_accel_um_s2(axis, t_us, &a_des);

    const int64_t v_lo_raw = (int64_t)ax->lim_v_um_s + floor_a * dt / 1000000;
    const int64_t v_hi_raw = (int64_t)ax->lim_v_um_s + amax * dt / 1000000;
    int64_t v_lo = v_lo_raw, v_hi = v_hi_raw;
    if (v_lo < -vmax) v_lo = -vmax;
    if (v_hi > vmax) v_hi = vmax;
    if (v_lo > vmax) v_lo = vmax;
    if (v_hi < -vmax) v_hi = -vmax;
    if (v_lo > v_hi) { v_lo = v_hi; }

    const int64_t delta = (int64_t)um - ax->lim_pos_um;
    const int64_t min_pos =
        div_round(((int64_t)ax->lim_v_um_s + v_lo) * dt, 2000000);
    const int64_t max_pos =
        div_round(((int64_t)ax->lim_v_um_s + v_hi) * dt, 2000000);
    const bool analytic_ok =
        v_des >= -vmax && v_des <= vmax &&
        a_des >= floor_a && a_des <= amax;
    /* One wire position code (≈31 µm) is the frame's own quantisation;
     * accepting that small join step keeps the axis transparent to the
     * authored animation while still clamping real over-speed motion. */
    if (analytic_ok && delta >= min_pos - 32 && delta <= max_pos + 32) {
        ax->lim_pos_um = um;
        ax->lim_v_um_s = v_des;
        return um;
    }

    int64_t v_new = div_round(delta * 1000000, dt);
    if (v_new < v_lo) v_new = v_lo;
    if (v_new > v_hi) v_new = v_hi;
    int64_t next = ax->lim_pos_um +
        div_round(((int64_t)ax->lim_v_um_s + v_new) * dt, 2000000);
    if (next < g_axis_floor_um[axis]) next = g_axis_floor_um[axis];
    if (g_axis_span_um[axis] > 0 && next > g_axis_span_um[axis])
        next = g_axis_span_um[axis];
    ax->lim_pos_um = (int32_t)next;
    ax->lim_v_um_s = (int32_t)v_new;
    return (int32_t)next;
}

int mc_step_chunk(int16_t steps[4], uint16_t *ticks, int64_t t_us,
                  int32_t chunk_us) {
    if (steps == 0 || ticks == 0 || chunk_us <= 0)
        return -1;

    int64_t tick64 = (int64_t)chunk_us * MC_TICKS_PER_S / 1000000;
    if (tick64 < MC_MIN_CMD_TICKS || tick64 > 65535)
        return -1;

    int16_t out[MC_AXIS_COUNT];
    int32_t next[MC_AXIS_COUNT];

    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        mc_axis_t *ax = &g_axes[i];
        if (ax->state != MC_AXIS_PLAYING) {
            out[i] = 0;
            next[i] = ax->step_pos;
            continue;
        }

        int32_t um = mc_eval(i, t_us);
        /* FR-MOT-017: the band holds.  A streamed request past the stored
         * range is not a fault: the commanded target is held at the band
         * edge, the stream keeps running and the motor reduces the
         * difference like every other tracking error. */
        if (um < g_axis_floor_um[i])
            um = g_axis_floor_um[i];
        if (g_axis_span_um[i] > 0 && um > g_axis_span_um[i])
            um = g_axis_span_um[i];
        if (ax->managed)
            um = limit_managed_target(i, t_us, chunk_us, um);

        int32_t target = mc_um_to_steps_axis(i, um);
        /* The hold is exact in step space: rounding the edge in µm could
         * command up to half a step past it.  Position increases downward,
         * so the floor edge (closer to the top) ceils and the span edge
         * floors.  The span clamp is applied last: in a sub-step-wide band
         * the bottom endstop edge wins. */
        const int32_t q = g_steps_per_mm_q16[i];
        if (g_axis_floor_um[i] > 0 && q > 0) {
            const int32_t m = mc_edge_steps_q16(g_axis_floor_um[i], q, 1);
            if (target < m) target = m;
        }
        if (g_axis_span_um[i] > 0 && q > 0) {
            const int32_t m = mc_edge_steps_q16(g_axis_span_um[i], q, 0);
            if (target > m) target = m;
        }
        int32_t delta = target - ax->step_pos;
        if (delta > MC_MAX_STEPS_PER_CHUNK || delta < -MC_MAX_STEPS_PER_CHUNK) {
            ax->state = MC_AXIS_HOLD;
            ax->fault |= MC_FAULT_CHUNK;
            ax->held_um = um;
            return -1;
        }
        out[i] = (int16_t)delta;
        next[i] = target;
    }

    for (int i = 0; i < MC_AXIS_COUNT; ++i) {
        g_axes[i].step_pos = next[i];
        steps[i] = out[i];
    }
    *ticks = (uint16_t)tick64;
    return 0;
}
