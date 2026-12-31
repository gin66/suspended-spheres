#include "panel_core.h"

#include <stdio.h>
#include <string.h>

uint32_t pc_crc32(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
    return ~crc;
}

void pc_config_v2_defaults(pc_config_v2_t *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->magic = PC_CONFIG_MAGIC;
    cfg->version = PC_CONFIG_VERSION;
    cfg->grid_cols = 10;
    cfg->grid_rows = 12;
    cfg->test_drop_mm = 100;
    cfg->test_speed_mm_s = 20;
    cfg->test_step_delay_ms = 300;
    cfg->test_serpentine = 1;
    cfg->brightness = 100;
    cfg->v_max_mm_s = 300;
    cfg->a_max_0p01m_s2 = 150;        /* 1.50 m/s² */
    cfg->max_steps_s = 51800;         /* 0.7 × measured NEMA-17 74 kstep/s */
    cfg->home_pre_down_mm = 50;
    cfg->home_crawl_mm = 10;
    cfg->home_crawl_speed_0p1mm_s = 11;  /* 1.1 mm/s */
    cfg->home_post_down_mm = 40;
    cfg->home_pos0_mm = 60;
    cfg->jog_margin_mm = 5;
    cfg->jog_distance_mm = 10;
    cfg->jog_speed_mm_s = 20;
    cfg->move_to_duration_ms = 2000;
    for (int i = 0; i < PC_MAX_BOARDS; ++i)
        cfg->boards[i].board_id = -1;
}

static uint32_t cfg_crc(const pc_config_v2_t *cfg) {
    return pc_crc32(cfg, offsetof(pc_config_v2_t, crc));
}

int pc_config_v2_pack(const pc_config_v2_t *cfg, uint8_t *out, size_t cap) {
    if (cfg == 0 || out == 0 || cap < sizeof(pc_config_v2_t))
        return -1;
    pc_config_v2_t tmp = *cfg;
    tmp.crc = cfg_crc(&tmp);
    memcpy(out, &tmp, sizeof(tmp));
    return 0;
}

int pc_config_v2_unpack(const uint8_t *blob, size_t len, pc_config_v2_t *out) {
    if (blob == 0 || out == 0 || len != sizeof(pc_config_v2_t))
        return -1;
    pc_config_v2_t tmp;
    memcpy(&tmp, blob, sizeof(tmp));
    if (tmp.magic != PC_CONFIG_MAGIC)
        return -1;
    if (tmp.version != PC_CONFIG_VERSION)
        return -1;                     /* version 1 is "version unknown" */
    if (tmp.grid_cols < 1 || tmp.grid_cols > PC_GRID_MAX_COLS)
        return -1;
    if (tmp.grid_rows < 1 || tmp.grid_rows > PC_GRID_MAX_ROWS)
        return -1;
    if (tmp.crc != cfg_crc(&tmp))
        return -1;
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        if (tmp.boards[i].board_id < -1 ||
            tmp.boards[i].board_id >= PC_MAX_BOARDS)
            return -1;
    }
    for (int i = 0; i < PC_MAX_AXES; ++i) {
        if (tmp.axis_dir_inverted[i] > 1)
            return -1;
    }
    if (!pc_v_max_valid(tmp.v_max_mm_s) ||
        !pc_a_max_valid(tmp.a_max_0p01m_s2) ||
        !pc_max_steps_valid(tmp.max_steps_s) ||
        !pc_home_distance_valid(tmp.home_pre_down_mm, true) ||
        !pc_home_distance_valid(tmp.home_crawl_mm, true) ||
        tmp.home_crawl_speed_0p1mm_s == 0 ||
        tmp.home_crawl_speed_0p1mm_s > 5000 ||
        !pc_home_distance_valid(tmp.home_post_down_mm, true) ||
        !pc_home_distance_valid(tmp.home_pos0_mm, false) ||
        tmp.jog_margin_mm > 100 ||
        !pc_jog_distance_valid(tmp.jog_distance_mm) ||
        !pc_v_max_valid(tmp.jog_speed_mm_s) ||
        !pc_move_duration_valid(tmp.move_to_duration_ms))
        return -1;
    *out = tmp;
    return 0;
}

bool pc_drum_circumference_valid(uint16_t circumference_0p1mm) {
    return circumference_0p1mm == 0 ||
           (circumference_0p1mm >= 200 && circumference_0p1mm <= 4000);
}
bool pc_v_max_valid(uint16_t v_max_mm_s) {
    return v_max_mm_s >= 10 && v_max_mm_s <= 1300;
}
bool pc_a_max_valid(uint16_t a_max_0p01m_s2) {
    return a_max_0p01m_s2 >= 10 && a_max_0p01m_s2 <= 1000;
}
bool pc_max_steps_valid(uint16_t max_steps_s) {
    return max_steps_s >= 1000 && max_steps_s <= 65000;
}
bool pc_home_distance_valid(uint16_t mm, bool zero_ok) {
    return (zero_ok || mm > 0) && mm <= 500;
}
bool pc_jog_distance_valid(uint16_t mm) {
    return mm >= 1 && mm <= 2000;
}
bool pc_move_duration_valid(uint16_t ms) {
    return ms >= 100 && ms <= 60000;
}

bool pc_play_spans_complete(const uint8_t positions[4],
                            const uint16_t spans_x100[4]) {
    if (positions == 0 || spans_x100 == 0)
        return false;
    for (int a = 0; a < 4; ++a) {
        if (positions[a] == 0xFF) continue;  /* unassigned motor */
        if (spans_x100[a] == 0) return false;
    }
    return true;
}

int32_t pc_axis_range_0p1mm(uint16_t turns_x100, uint16_t circ_0p1mm,
                            uint16_t top_margin_0p1mm,
                            uint16_t bottom_margin_0p1mm) {
    if (turns_x100 == 0 || circ_0p1mm == 0) return 0;
    /* One-way full stroke from endstop to bottom. turns_x100 is the
     * round trip, and each payout revolution moves the load by C, so
     * the one-way length is turns/100 · C / 2. In 0.1 mm:
     * turns_x100 · C_0p1 / 200. The usable stroke is that minus both
     * margins. A span that does not cover the margins leaves no range. */
    const int32_t h = (int32_t)turns_x100 * (int32_t)circ_0p1mm / 200;
    const int32_t usable =
        h - ((int32_t)top_margin_0p1mm + (int32_t)bottom_margin_0p1mm);
    return usable > 0 ? usable : 0;
}

/* v4 direction code (0 = unset, 1 = +, 2 = -) -> polarity
 * (0 = normal, 1 = inverted).
 *
 * The old "+" made positive step counts move toward the top. Positive
 * counts are downward now, so that stored choice becomes an inverted DIR
 * pin and the motor still moves the same way. The old "-" already moved
 * positive counts downward, so the pin stays normal. Code 0 was "use the
 * compile-time table for this axis index". There is no such table: an
 * unset axis is normal, and the operator sets Revert on the panel. */
static uint8_t migrate_v4_direction(uint8_t code) {
    if (code == 1u) return 1u;
    return 0u;
}

int pc_config_v2_migrate_legacy(const uint8_t *blob, size_t len,
                                pc_config_v2_t *out) {
    if (blob == 0 || out == 0)
        return -1;
    uint32_t magic = 0;
    uint16_t version = 0;
    if (len != PC_CONFIG_V2_LEGACY_SIZE && len != PC_CONFIG_V3_LEGACY_SIZE &&
        len != PC_CONFIG_V4_LEGACY_SIZE && len != sizeof(pc_config_v2_t))
        return -1;
    uint32_t crc = 0;
    memcpy(&magic, blob, sizeof(magic));
    memcpy(&version, blob + sizeof(magic), sizeof(version));
    if (magic != PC_CONFIG_MAGIC || version > 5u)
        return -1;
    if ((version == 2u && len != PC_CONFIG_V2_LEGACY_SIZE) ||
        (version == 3u && len != PC_CONFIG_V3_LEGACY_SIZE) ||
        (version == 4u && len != PC_CONFIG_V4_LEGACY_SIZE) ||
        (version == 5u && len != PC_CONFIG_V5_LEGACY_SIZE))
        return -1;
    memcpy(&crc, blob + len - sizeof(crc), sizeof(crc));
    if (pc_crc32(blob, len - sizeof(crc)) != crc)
        return -1;

    pc_config_v2_defaults(out);
    /* Copy the common prefix; a legacy blob carries its fields up to its
     * old crc, so stop at that crc either way.  Missing new fields keep
     * the documented defaults from pc_config_v2_defaults(). */
    memcpy(out, blob, len - sizeof(crc));
    out->version = PC_CONFIG_VERSION;
    if (len == PC_CONFIG_V2_LEGACY_SIZE) {
        out->drum_circumference_0p1mm = 0;
        for (int i = 0; i < PC_MAX_POSITIONS; ++i)
            out->drum_override_0p1mm[i] = 0;
    }
    if (version == 4u) {
        uint8_t code[PC_MAX_AXES];
        memcpy(code, out->axis_dir_inverted, sizeof(code));
        for (int i = 0; i < PC_MAX_AXES; ++i)
            out->axis_dir_inverted[i] = migrate_v4_direction(code[i]);
    } else if (version <= 3u) {
        for (int i = 0; i < PC_MAX_AXES; ++i)
            out->axis_dir_inverted[i] = 0;
    }
    if (out->grid_cols < 1 || out->grid_cols > PC_GRID_MAX_COLS)
        return -1;
    if (out->grid_rows < 1 || out->grid_rows > PC_GRID_MAX_ROWS)
        return -1;
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        if (out->boards[i].board_id < -1 ||
            out->boards[i].board_id >= PC_MAX_BOARDS)
            return -1;
    }
    out->crc = cfg_crc(out);
    return 0;
}

uint8_t pc_config_v2_axis_inverted(const pc_config_v2_t *cfg, uint8_t axis) {
    if (cfg == 0 || axis >= PC_MAX_AXES)
        return 0;
    const uint8_t d = cfg->axis_dir_inverted[axis];
    return (d <= 1) ? d : 0;
}

int pc_config_v2_find_position(const pc_config_v2_t *cfg,
                               const uint8_t uuid[PC_UUID_LEN], uint8_t axis) {
    if (cfg == 0 || uuid == 0 || axis >= 4)
        return -1;
    int cap = (int)cfg->grid_cols * (int)cfg->grid_rows;
    if (cap > PC_MAX_POSITIONS)
        cap = PC_MAX_POSITIONS;
    for (int i = 0; i < cap; ++i) {
        const pc_position_t *p = &cfg->positions[i];
        if (p->assigned && p->axis == axis &&
            memcmp(p->uuid, uuid, PC_UUID_LEN) == 0)
            return i;
    }
    return -1;
}

int pc_config_v2_get_board_id(const pc_config_v2_t *cfg,
                              const uint8_t uuid[PC_UUID_LEN]) {
    if (cfg == 0 || uuid == 0)
        return -1;
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        const pc_board_t *b = &cfg->boards[i];
        if (b->board_id >= 0 &&
            memcmp(b->uuid, uuid, PC_UUID_LEN) == 0)
            return b->board_id;
    }
    return -1;
}

int pc_config_v2_next_free_board_id(const pc_config_v2_t *cfg,
                                    const bool taken[PC_MAX_BOARDS]) {
    if (cfg == 0)
        return -1;
    for (int id = 0; id < PC_MAX_BOARDS; ++id) {
        if (taken != 0 && taken[id])
            continue;
        bool used = false;
        for (int i = 0; i < PC_MAX_BOARDS; ++i) {
            if (cfg->boards[i].board_id == id) {
                used = true;
                break;
            }
        }
        if (!used)
            return id;
    }
    return -1;
}

bool pc_config_v2_set_board(pc_config_v2_t *cfg,
                            const uint8_t uuid[PC_UUID_LEN], int board_id,
                            uint32_t build, uint8_t flags,
                            const char *result) {
    if (cfg == 0 || uuid == 0 || board_id < -1 || board_id >= PC_MAX_BOARDS)
        return false;
    pc_board_t *slot = 0;
    for (int i = 0; i < PC_MAX_BOARDS; ++i)
        if (memcmp(cfg->boards[i].uuid, uuid, PC_UUID_LEN) == 0) {
            slot = &cfg->boards[i];
            break;
        }
    if (slot == 0) {
        for (int i = 0; i < PC_MAX_BOARDS; ++i)
            if (cfg->boards[i].board_id < 0 &&
                cfg->boards[i].uuid[0] == 0 &&
                cfg->boards[i].uuid[1] == 0) {
                slot = &cfg->boards[i];
                break;
            }
    }
    if (slot == 0)
        return false;
    memcpy(slot->uuid, uuid, PC_UUID_LEN);
    slot->board_id = (int8_t)board_id;
    slot->last_build = build;
    slot->version_flags = flags;
    if (result) {
        size_t n = strlen(result);
        if (n >= sizeof(slot->last_result))
            n = sizeof(slot->last_result) - 1;
        memcpy(slot->last_result, result, n);
        slot->last_result[n] = '\0';
    } else {
        slot->last_result[0] = '\0';
    }
    return true;
}

/* ------------------------------------------------------------------ */
/*  QUERY ALL retry                                                    */
/* ------------------------------------------------------------------ */

void pc_vquery_start(pc_vquery_t *q, const int *board_ids, int count,
                     uint32_t now_ms) {
    memset(q, 0, sizeof(*q));
    if (count > PC_MAX_BOARDS)
        count = PC_MAX_BOARDS;
    for (int i = 0; i < count; ++i)
        if (board_ids[i] >= 0)
            q->missing[q->missing_count++] = board_ids[i];
    q->attempt = 1;
    q->deadline_ms = now_ms + PC_QUERY_WAIT_MS;
    q->done = q->missing_count == 0;
}

void pc_vquery_response(pc_vquery_t *q, int board_id) {
    if (q == 0)
        return;
    for (int i = 0; i < q->missing_count; ++i) {
        if (q->missing[i] == board_id) {
            for (int j = i; j + 1 < q->missing_count; ++j)
                q->missing[j] = q->missing[j + 1];
            --q->missing_count;
            if (q->missing_count == 0)
                q->done = true;
            return;
        }
    }
}

int pc_vquery_poll(pc_vquery_t *q, uint32_t now_ms) {
    if (q == 0 || q->done)
        return -1;
    if ((int32_t)(now_ms - q->deadline_ms) < 0)
        return 0;
    if (q->missing_count == 0) {
        q->done = true;
        return -1;
    }
    if (q->attempt >= PC_QUERY_ATTEMPTS) {
        q->done = true;
        return -1;
    }
    ++q->attempt;
    q->deadline_ms += PC_QUERY_WAIT_MS;
    return 1;
}

int pc_vquery_missing_count(const pc_vquery_t *q) {
    return q ? q->missing_count : 0;
}

bool pc_vquery_is_missing(const pc_vquery_t *q, int board_id) {
    if (q == 0)
        return false;
    for (int i = 0; i < q->missing_count; ++i)
        if (q->missing[i] == board_id)
            return true;
    return false;
}

/* ------------------------------------------------------------------ */
/*  SD listing and panel OTA policy                                    */
/* ------------------------------------------------------------------ */

int pc_image_list_add(pc_image_list_t *list, const rc_manifest_t *m,
                      const char *file_sha256) {
    if (list == 0 || m == 0 || file_sha256 == 0)
        return -1;
    if (list->count >= PC_MAX_IMAGES)
        return -1;
    if (strcmp(m->sha256, file_sha256) != 0)
        return -1;                     /* broken file in the listing */
    list->entries[list->count++] = *m;
    return 0;
}

const rc_manifest_t *pc_image_select_panel(const pc_image_list_t *list) {
    if (list == 0)
        return 0;
    const rc_manifest_t *ptrs[PC_MAX_IMAGES];
    for (int i = 0; i < list->count; ++i)
        ptrs[i] = &list->entries[i];
    const rc_manifest_t *out = 0;
    if (rc_select_highest(ptrs, list->count, 1, &out) != 1)
        return 0;
    return out;
}

const rc_manifest_t *pc_image_select_fly(const pc_image_list_t *list) {
    if (list == 0)
        return 0;
    const rc_manifest_t *ptrs[PC_MAX_IMAGES];
    for (int i = 0; i < list->count; ++i)
        ptrs[i] = &list->entries[i];
    const rc_manifest_t *out = 0;
    if (rc_select_highest(ptrs, list->count, 0, &out) != 1)
        return 0;
    return out;
}

const rc_manifest_t *pc_image_find_factory(const pc_image_list_t *list) {
    if (list == 0)
        return 0;
    for (int i = 0; i < list->count; ++i) {
        const rc_manifest_t *m = &list->entries[i];
        if (strcmp(m->target, RC_TARGET_PANEL) == 0 &&
            strcmp(m->kind, "factory") == 0)
            return m;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/*  Bench touch simulation                                             */
/* ------------------------------------------------------------------ */

static bool pc_parse_uint(const char **p, uint32_t *out, int *digits) {
    const char *s = *p;
    while (*s == ' ' || *s == '\t') ++s;
    if (*s < '0' || *s > '9') return false;
    uint32_t v = 0;
    int n = 0;
    while (*s >= '0' && *s <= '9') {
        if (n >= 9) return false;
        v = v * 10u + (uint32_t)(*s - '0');
        ++s;
        ++n;
    }
    if (digits) *digits = n;
    *out = v;
    *p = s;
    return true;
}

static bool pc_at_end(const char *p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    return *p == '\0';
}

bool pc_touch_parse(const char *args, pc_touch_cmd_t *out) {
    if (out == 0) return false;
    out->kind = PC_TOUCH_CMD_NONE;
    out->x = 0;
    out->y = 0;
    out->duration_ms = 0;
    if (args == 0) return false;
    const char *p = args;
    while (*p == ' ' || *p == '\t') ++p;
    if (strncmp(p, "release", 7) == 0 && pc_at_end(p + 7)) {
        out->kind = PC_TOUCH_CMD_RELEASE;
        return true;
    }
    if (strncmp(p, "cancel", 6) == 0 && pc_at_end(p + 6)) {
        out->kind = PC_TOUCH_CMD_CANCEL;
        return true;
    }
    uint32_t x = 0, y = 0, ms = 0;
    if (!pc_parse_uint(&p, &x, 0)) return false;
    if (!pc_parse_uint(&p, &y, 0)) return false;
    if (!pc_parse_uint(&p, &ms, 0)) return false;
    if (!pc_at_end(p)) return false;
    if (x > PC_TOUCH_MAX_X || y > PC_TOUCH_MAX_Y) return false;
    if (ms == 0 || ms > PC_TOUCH_MAX_MS) return false;
    out->kind = PC_TOUCH_CMD_PRESS;
    out->x = (int)x;
    out->y = (int)y;
    out->duration_ms = ms;
    return true;
}

void pc_touch_sim_init(pc_touch_sim_t *sim) {
    if (sim == 0) return;
    memset(sim, 0, sizeof(*sim));
}

bool pc_touch_sim_apply(pc_touch_sim_t *sim, const pc_touch_cmd_t *cmd,
                        uint32_t now_ms) {
    if (sim == 0 || cmd == 0) return false;
    switch (cmd->kind) {
    case PC_TOUCH_CMD_PRESS:
        sim->active = true;
        sim->release_pending = false;
        sim->x = cmd->x;
        sim->y = cmd->y;
        sim->start_ms = now_ms;
        sim->duration_ms = cmd->duration_ms;
        return true;
    case PC_TOUCH_CMD_RELEASE:
    case PC_TOUCH_CMD_CANCEL:
        if (!sim->active) return false;
        sim->active = false;
        sim->release_pending = true;
        return true;
    default:
        return false;
    }
}

bool pc_touch_sim_read(pc_touch_sim_t *sim, uint32_t now_ms, int *x, int *y) {
    if (sim == 0) return false;
    if (!sim->active) return false;
    if ((uint32_t)(now_ms - sim->start_ms) >= sim->duration_ms) {
        sim->active = false;
        sim->release_pending = true;
        return false;
    }
    if (x != 0) *x = sim->x;
    if (y != 0) *y = sim->y;
    return true;
}

bool pc_touch_sim_take_release(pc_touch_sim_t *sim) {
    if (sim == 0 || !sim->release_pending) return false;
    sim->release_pending = false;
    return true;
}

/* ------------------------------------------------------------------ */
/*  Numeric entry fields                                               */
/* ------------------------------------------------------------------ */

int pc_num_field_decimals(pc_num_field_t field) {
    switch (field) {
    case PC_NUM_DRUM: return 1;
    case PC_NUM_A_MAX: return 2;
    case PC_NUM_HOME_CRAWL_SPEED: return 1;
    default: return 0;
    }
}

bool pc_num_field_range(pc_num_field_t field, int *lo, int *hi) {
    int l = 0, h = 0;
    switch (field) {
    case PC_NUM_DRUM: l = 200; h = 4000; break;
    case PC_NUM_V_MAX: l = 10; h = 1300; break;
    case PC_NUM_A_MAX: l = 10; h = 1000; break;
    case PC_NUM_MAX_STEPS: l = 1000; h = 65000; break;
    case PC_NUM_HOME_PRE: l = 0; h = 500; break;
    case PC_NUM_HOME_CRAWL: l = 0; h = 500; break;
    case PC_NUM_HOME_CRAWL_SPEED: l = 1; h = 500; break;
    case PC_NUM_HOME_POST: l = 0; h = 500; break;
    case PC_NUM_HOME_POS0: l = 5; h = 500; break;
    case PC_NUM_JOG_MARGIN: l = 0; h = 100; break;
    case PC_NUM_JOG_DIST: l = 1; h = 2000; break;
    case PC_NUM_JOG_SPEED: l = 10; h = 1300; break;
    case PC_NUM_MOVE_MS: l = 100; h = 60000; break;
    case PC_NUM_TEST_DROP: l = 1; h = 2000; break;
    case PC_NUM_TEST_SPEED: l = 1; h = 1000; break;
    case PC_NUM_TEST_GAP: l = 1; h = 60000; break;
    case PC_NUM_GRID_COLS: l = 1; h = 12; break;
    case PC_NUM_GRID_ROWS: l = 1; h = 12; break;
    case PC_NUM_POSE_MS: l = 100; h = 60000; break;
    default: return false;
    }
    if (lo != 0) *lo = l;
    if (hi != 0) *hi = h;
    return true;
}

bool pc_num_field_valid(pc_num_field_t field, int scaled) {
    int lo = 0, hi = 0;
    if (!pc_num_field_range(field, &lo, &hi)) return false;
    return scaled >= lo && scaled <= hi;
}

bool pc_num_parse(pc_num_field_t field, const char *text, int *out_scaled) {
    if (text == 0 || out_scaled == 0) return false;
    const char *p = text;
    while (*p == ' ' || *p == '\t') ++p;
    if (*p < '0' || *p > '9') return false;
    const int dec = pc_num_field_decimals(field);
    int64_t whole = 0;
    int digits = 0;
    while (*p >= '0' && *p <= '9') {
        if (digits >= 9) return false;
        whole = whole * 10 + (*p - '0');
        ++p;
        ++digits;
    }
    int64_t frac = 0;
    int frac_digits = 0;
    if (*p == '.') {
        if (dec == 0) return false;
        ++p;
        if (*p < '0' || *p > '9') return false;
        while (*p >= '0' && *p <= '9') {
            if (frac_digits >= dec) return false;
            frac = frac * 10 + (*p - '0');
            ++frac_digits;
            ++p;
        }
    }
    while (frac_digits < dec) {
        frac *= 10;
        ++frac_digits;
    }
    if (!pc_at_end(p)) return false;
    int64_t scale = 1;
    for (int i = 0; i < dec; ++i) scale *= 10;
    int64_t value = whole * scale + frac;
    if (value > 100000000LL) return false;
    if (!pc_num_field_valid(field, (int)value)) return false;
    *out_scaled = (int)value;
    return true;
}

bool pc_num_commit(int current_value, pc_num_field_t field,
                   const char *text, int *out_scaled) {
    int v = 0;
    if (!pc_num_parse(field, text, &v)) {
        if (out_scaled != 0) *out_scaled = current_value;
        return false;
    }
    if (out_scaled != 0) *out_scaled = v;
    return true;
}

void pc_num_format(pc_num_field_t field, int scaled, char *out, size_t cap) {
    if (out == 0 || cap == 0) return;
    const int dec = pc_num_field_decimals(field);
    if (dec == 0) {
        snprintf(out, cap, "%d", scaled);
        return;
    }
    int sign = scaled < 0 ? -1 : 1;
    int v = scaled < 0 ? -scaled : scaled;
    int scale = 1;
    for (int i = 0; i < dec; ++i) scale *= 10;
    snprintf(out, cap, "%s%d.%0*d", sign < 0 ? "-" : "", v / scale, dec,
             v % scale);
}

/* ------------------------------------------------------------------ */
/*  Effective max range L_min (todo 42)                                */
/* ------------------------------------------------------------------ */

int32_t pc_effective_l_min_0p1mm(uint16_t cap_mm,
                                 const int32_t *usable_0p1mm, int count,
                                 bool *cap_clamped) {
    if (cap_clamped != 0) *cap_clamped = false;
    if (usable_0p1mm == 0 || count <= 0) return 0;
    int32_t min_usable = -1;
    for (int i = 0; i < count; ++i) {
        const int32_t u = usable_0p1mm[i];
        if (u <= 0) return 0;   /* a measured axis with no usable stroke */
        if (min_usable < 0 || u < min_usable) min_usable = u;
    }
    const int32_t cap_0p1 = (int32_t)cap_mm * 10;
    if (cap_0p1 > 0 && cap_0p1 < min_usable) return cap_0p1;
    if (cap_0p1 > 0 && cap_0p1 > min_usable) {
        if (cap_clamped != 0) *cap_clamped = true;
    }
    return min_usable;
}

/* ------------------------------------------------------------------ */
/*  Paired known-board missing detection (todo 28)                     */
/* ------------------------------------------------------------------ */

void pc_paired_watch_init(pc_paired_watch_t *w) {
    if (w == 0) return;
    memset(w, 0, sizeof(*w));
}

bool pc_paired_watch_update(pc_paired_watch_t *w, bool paired, bool online,
                            uint32_t now_ms) {
    if (w == 0) return false;
    if (!paired) {
        w->timing = false;
        w->missing = false;
        w->absent_since_ms = 0;
        return false;
    }
    if (online) {
        w->timing = false;
        w->missing = false;
        w->absent_since_ms = 0;
        return false;
    }
    if (!w->timing) {
        w->timing = true;
        w->absent_since_ms = now_ms;
        w->missing = false;
        return false;
    }
    if ((uint32_t)(now_ms - w->absent_since_ms) >=
        PC_PAIRED_MISSING_WINDOW_MS) {
        w->missing = true;
    }
    return w->missing;
}

bool pc_config_v2_remove_board(pc_config_v2_t *cfg, int board_id) {
    if (cfg == 0 || board_id < 0 || board_id >= PC_MAX_BOARDS) return false;
    for (int i = 0; i < PC_MAX_BOARDS; ++i) {
        pc_board_t *b = &cfg->boards[i];
        if (b->board_id != board_id) continue;
        const uint8_t uuid[PC_UUID_LEN] = {
            b->uuid[0], b->uuid[1], b->uuid[2],
            b->uuid[3], b->uuid[4], b->uuid[5]};
        memset(b, 0, sizeof(*b));
        b->board_id = -1;
        for (int p = 0; p < PC_MAX_POSITIONS; ++p) {
            if (cfg->positions[p].assigned &&
                memcmp(cfg->positions[p].uuid, uuid, PC_UUID_LEN) == 0) {
                cfg->positions[p].assigned = false;
            }
        }
        return true;
    }
    return false;
}

/* ------------------------------------------------------------------ */
/*  AXIS HOME tile state (todo 39)                                     */
/* ------------------------------------------------------------------ */

uint8_t pc_axis_failed_from_homed(uint8_t axis_failed, uint8_t homed_mask) {
    return (uint8_t)(axis_failed & (uint8_t)~homed_mask);
}

uint8_t pc_axis_failed_from_span(uint8_t axis_failed, uint8_t axis,
                                 uint8_t status) {
    if (axis >= 4) return axis_failed;
    const uint8_t bit = (uint8_t)(1u << axis);
    if (status != 0)
        return (uint8_t)(axis_failed | bit);
    return (uint8_t)(axis_failed & (uint8_t)~bit);
}

pc_home_tile_state_t pc_home_tile_state(uint8_t axis_failed,
                                        uint8_t homed_mask,
                                        uint8_t axis_assigned,
                                        int axis_active, int axis) {
    if (axis < 0 || axis >= 4) return PC_HOME_TILE_OFF;
    const uint8_t bit = (uint8_t)(1u << axis);
    if ((axis_failed & bit) != 0) return PC_HOME_TILE_FAILED;
    if (axis_active == axis) return PC_HOME_TILE_HOMING;
    if ((homed_mask & bit) != 0) return PC_HOME_TILE_HOMED;
    if ((axis_assigned & bit) != 0) return PC_HOME_TILE_ASSIGNED;
    return PC_HOME_TILE_OFF;
}

/* ------------------------------------------------------------------ */
/*  All-motors jog policy                                              */
/* ------------------------------------------------------------------ */

uint8_t pc_all_jog_mask(const pc_all_jog_facts_t *facts) {
    if (facts == 0) return 0;
    if (facts->used_mask == 0) return 0;
    if ((facts->used_mask & (uint8_t)~0x0Fu) != 0) return 0;
    /* MC_STATUS_HOMING = 1, MC_STATUS_FAULT = 5, MC_STATUS_WAIT_DRIVER = 6. */
    if (facts->state == 1 || facts->state == 5 || facts->state == 6)
        return 0;
    /* FR-MOT-017: a multi-motor command is refused when any motor it would
     * move has no stored range.  All used axes must also be homed. */
    if ((facts->used_mask & (uint8_t)~facts->span_ok_mask) != 0) return 0;
    if ((facts->used_mask & (uint8_t)~facts->homed_mask) != 0) return 0;
    return facts->used_mask;
}

pc_ota_result_t pc_ota_check(const pc_ota_request_t *req,
                             const rc_manifest_t *m, uint32_t body_size) {
    if (req == 0 || m == 0)
        return PC_OTA_BAD_MANIFEST;
    if (req->show_running || req->queue_active)
        return PC_OTA_BUSY;
    if (!rc_manifest_ota_ok(m))
        return PC_OTA_BAD_MANIFEST;
    if (req->max_size != 0 && body_size > req->max_size)
        return PC_OTA_TOO_LARGE;
    if (req->running_partition_sha256 != 0 &&
        strcmp(req->running_partition_sha256, m->partition_table_sha256) != 0)
        return PC_OTA_BAD_PARTITION;
    return PC_OTA_OK;
}

pc_ota_result_t pc_ota_run(const pc_ota_request_t *req,
                           const rc_manifest_t *m,
                           const uint8_t *data, size_t len, bool self_test_ok,
                           const pc_ota_callbacks_t *cb) {
    pc_ota_result_t r = pc_ota_check(req, m, (uint32_t)len);
    if (r != PC_OTA_OK)
        return r;
    if (cb == 0 || cb->write == 0)
        return PC_OTA_WRITE_FAILED;
    if (cb->write(cb->ctx, data, len) != 0)
        return PC_OTA_WRITE_FAILED;
    char sha[65];
    rc_sha256_hex(data, len, sha);
    if (strcmp(sha, m->sha256) != 0)
        return PC_OTA_HASH_MISMATCH;
    if (!self_test_ok)
        return PC_OTA_OK;              /* slot stays unmarked */
    if (cb->mark_valid != 0 && cb->mark_valid(cb->ctx) != 0)
        return PC_OTA_WRITE_FAILED;
    return PC_OTA_OK;
}
