#include "panel_core.h"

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
