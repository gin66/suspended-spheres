/* show_hbp.cpp — HBP3 view over a loaded file and the per-window wire plan.
 *
 * Runtime policy (doc/hbp3_design.md): magic and header-length checks only;
 * the header JSON is parsed once at open; the block table is sanity-walked
 * (order, sizes, offsets, coverage) but never CRC-checked — integrity is a
 * bake-time concern.  The body is the wire format: show_plan_window copies
 * it into CAN frames without transformation. */

#include "show_core/show_core.h"

#include <stdlib.h>
#include <string.h>

namespace {

uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint16_t le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void set_error(char *error, size_t cap, const char *text) {
    if (error != NULL && cap > 0) {
        size_t n = strlen(text);
        if (n >= cap) n = cap - 1;
        memcpy(error, text, n);
        error[n] = '\0';
    }
}

/* JSON is only used for the flat HBP3 header.  These helpers do not build a
 * DOM: the writer emits one object with scalar members and a two-element
 * grid array, so a key scan is enough and keeps the node free of a JSON
 * allocation. `key` is always a short literal, so pattern has ample room. */
const char *find_key(const char *json, const char *key) {
    char pattern[64];
    const size_t n = strlen(key);
    pattern[0] = '"';
    memcpy(pattern + 1, key, n);
    pattern[n + 1] = '"';
    pattern[n + 2] = '\0';
    const char *p = strstr(json, pattern);
    if (p == NULL) return NULL;
    p += n + 2;
    while (*p == ' ') ++p;
    if (*p != ':') return NULL;
    ++p;
    while (*p == ' ') ++p;
    return p;
}

bool parse_i64(const char *p, int64_t *out) {
    if (p == NULL) return false;
    char *end = NULL;
    long long v = strtoll(p, &end, 10);
    if (end == p) return false;
    *out = (int64_t)v;
    return true;
}

bool get_i64(const char *json, const char *key, int64_t *out) {
    return parse_i64(find_key(json, key), out);
}

bool get_string(const char *json, const char *key, char *out, size_t cap) {
    const char *p = find_key(json, key);
    if (p == NULL || *p != '"') return false;
    ++p;
    const char *end = strchr(p, '"');
    if (end == NULL) return false;
    size_t n = (size_t)(end - p);
    if (n >= cap) n = cap - 1;
    memcpy(out, p, n);
    out[n] = '\0';
    return true;
}

bool get_grid(const char *json, int *cols, int *rows) {
    const char *p = find_key(json, "grid");
    if (p == NULL || *p != '[') return false;
    ++p;
    char *end = NULL;
    long c = strtol(p, &end, 10);
    if (end == p) return false;
    p = end;
    while (*p == ' ') ++p;
    if (*p != ',') return false;
    ++p;
    long r = strtol(p, &end, 10);
    if (end == p) return false;
    if (c <= 0 || r <= 0 || c * r > SHOW_MAX_POSITIONS) return false;
    *cols = (int)c;
    *rows = (int)r;
    return true;
}

struct crc_table_t {
    uint32_t v[256];
    crc_table_t() {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k)
                c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            v[i] = c;
        }
    }
};

/* Function-local static: C++11 guarantees a single init without a race, so the
 * table cannot race if two callers ever parse on different cores. */
const crc_table_t &crc_table(void) {
    static const crc_table_t table;
    return table;
}

}  // namespace

uint32_t show_crc32(const uint8_t *data, size_t len) {
    const crc_table_t &t = crc_table();
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i)
        c = t.v[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

int show_hbp_open(const uint8_t *data, size_t size, show_hbp_t *out,
                  char *error, size_t error_cap) {
    if (out == NULL || data == NULL) {
        set_error(error, error_cap, "null hbp");
        return -1;
    }
    memset(out, 0, sizeof(*out));
    /* Runtime check 1: magic. */
    if (size < 16 || memcmp(data, "HBP", 3) != 0 || data[3] != 0x03) {
        set_error(error, error_cap, "not an HBP3 file");
        return -1;
    }
    if (le16(data + 4) != 3) {
        set_error(error, error_cap, "unsupported HBP version");
        return -1;
    }
    /* Runtime check 2: the header length field fits inside the buffer. */
    const size_t hlen = le16(data + 6);
    if (hlen == 0 || hlen > 2048 || 8 + hlen + 4 > size) {
        set_error(error, error_cap, "truncated HBP3 header");
        return -1;
    }

    char header[2049];
    memcpy(header, data + 8, hlen);
    header[hlen] = '\0';

    int64_t version = 0, dt = 0, n = 0, window_ms = 0, window_count = 0;
    int64_t frame_count = 0, duration = 0, block_windows = 0, playback = 0;
    if (!get_i64(header, "version", &version) || version != 3 ||
        !get_i64(header, "dt_ms", &dt) || dt <= 0 ||
        !get_i64(header, "n", &n) || n <= 0 ||
        !get_i64(header, "window_ms", &window_ms) || window_ms <= 0 ||
        !get_i64(header, "window_count", &window_count) || window_count <= 0 ||
        !get_i64(header, "frame_count", &frame_count) ||
        !get_i64(header, "duration_ms", &duration) ||
        !get_i64(header, "block_windows", &block_windows) ||
        block_windows <= 0) {
        set_error(error, error_cap, "bad HBP3 header fields");
        return -1;
    }
    (void)get_i64(header, "playback_ms", &playback);

    /* The wire fields are uint8 / uint16, so refuse a file that would be
     * silently truncated before it reaches a node. */
    if (n > 255) {
        set_error(error, error_cap, "HBP3 n does not fit uint8");
        return -1;
    }
    if (dt > 65) {
        set_error(error, error_cap, "HBP3 dt_ms does not fit uint16");
        return -1;
    }
    if (window_count > 0x7FFFFFFF || frame_count > 0x7FFFFFFF) {
        set_error(error, error_cap, "HBP3 counts overflow int");
        return -1;
    }

    char codec[16];
    if (!get_string(header, "codec", codec, sizeof(codec)) ||
        strcmp(codec, "none") != 0) {
        set_error(error, error_cap, "unsupported HBP3 codec");
        return -1;
    }

    int cols = 0, rows = 0;
    if (!get_grid(header, &cols, &rows)) {
        set_error(error, error_cap, "bad HBP3 grid");
        return -1;
    }
    const int balls = cols * rows;
    if (window_ms != n * dt) {
        set_error(error, error_cap, "window_ms does not match n·dt_ms");
        return -1;
    }
    if (frame_count != window_count * balls) {
        set_error(error, error_cap, "HBP3 frame count mismatch");
        return -1;
    }

    /* A window carries one sync plus one frame per position.  If it is so
     * short that this burst cannot fit inside the bus budget, the master can
     * never sustain the take; reject it here instead of faulting mid-show. */
    {
        const int64_t frames_per_window = 1 + balls;
        const int64_t bits = mc_bus_frame_cost_bits();
        const int64_t budget = mc_bus_budget_percent();
        /* ceil(frames · bits / (10 · budget)) ms at 1 Mbit/s */
        const int64_t min_window_ms =
            (frames_per_window * bits + 10 * budget - 1) / (10 * budget);
        if (window_ms < min_window_ms) {
            set_error(error, error_cap, "HBP3 window too short for CAN budget");
            return -1;
        }
    }

    const size_t count_pos = 8 + hlen;
    const uint32_t block_count = le32(data + count_pos);
    const size_t table_pos = count_pos + 4;
    /* 64-bit: both the table length and the body extent are attacker
     * controlled, and size_t is only 32-bit on the ESP32. */
    const uint64_t table_end =
        (uint64_t)table_pos + (uint64_t)block_count * 24u;
    if (block_count == 0 || table_end > (uint64_t)size) {
        set_error(error, error_cap, "truncated HBP3 block table");
        return -1;
    }

    const size_t body_start = (size_t)table_end;
    uint64_t expect_offset = table_end;
    int64_t expect_window = 0;
    for (uint32_t b = 0; b < block_count; ++b) {
        const uint8_t *e = data + table_pos + (size_t)b * 24;
        /* Design-doc entry: block_number, windows, byte_count, crc32,
         * data_offset, reserved.  The CRC is bake-time only; the sanity
         * walk checks order, size and offset coverage. */
        const uint32_t w0 = le32(e + 0);
        const uint32_t wc = le32(e + 4);
        const uint32_t byte_count = le32(e + 8);
        const uint32_t offset = le32(e + 16);
        const uint64_t block_raw = (uint64_t)wc * (uint64_t)balls * 8u;
        if (wc == 0 || block_raw > 0xFFFFFFFFu ||
            byte_count != (uint32_t)block_raw) {
            set_error(error, error_cap, "bad HBP3 block size");
            return -1;
        }
        if ((int64_t)w0 != expect_window) {
            set_error(error, error_cap, "HBP3 block out of order");
            return -1;
        }
        if ((uint64_t)offset != expect_offset ||
            (uint64_t)offset + byte_count > (uint64_t)size) {
            set_error(error, error_cap, "HBP3 block offset out of range");
            return -1;
        }
        expect_window += wc;
        expect_offset += byte_count;
    }
    /* frame_count == window_count·balls and every block enforces
     * byte_count == wc·balls·8, so the covered byte count follows when the
     * window count matches; only the window count can disagree here. */
    if (expect_window != window_count) {
        set_error(error, error_cap, "HBP3 block table does not cover the body");
        return -1;
    }

    out->data = data;
    out->size = size;
    out->frames = data + body_start;
    out->frame_bytes = (size_t)frame_count * 8;
    out->cols = cols;
    out->rows = rows;
    out->balls = balls;
    out->dt_ms = (int)dt;
    out->n = (int)n;
    out->window_ms = (int)window_ms;
    out->window_count = (int)window_count;
    out->frame_count = (int)frame_count;
    out->block_count = (int)block_count;
    out->duration_ms = (uint32_t)duration;
    out->playback_ms = (uint32_t)playback;
    return 0;
}

int show_hbp_window_ms(const show_hbp_t *hbp) {
    return hbp != NULL ? hbp->window_ms : 0;
}

int show_hbp_frame_count(const show_hbp_t *hbp) {
    return hbp != NULL ? hbp->frame_count : 0;
}

int show_hbp_segment(const show_hbp_t *hbp, int window, int ball,
                     mc_segment_t *seg) {
    if (hbp == NULL || seg == NULL || window < 0 || ball < 0 ||
        window >= hbp->window_count || ball >= hbp->balls)
        return -1;
    const size_t idx = (size_t)window * (size_t)hbp->balls + (size_t)ball;
    if ((idx + 1) * 8 > hbp->frame_bytes) return -1;
    const uint8_t *p = hbp->frames + idx * 8;
    seg->p0 = le16(p + 0);
    seg->v0 = (int16_t)le16(p + 2);
    seg->a0 = (int16_t)le16(p + 4);
    seg->j = (int16_t)le16(p + 6);
    return 0;
}

int show_hbp_position_range(const show_hbp_t *hbp, int32_t *min_um,
                            int32_t *max_um) {
    if (hbp == NULL || min_um == NULL || max_um == NULL)
        return -1;
    if (hbp->balls <= 0 || hbp->window_count <= 0)
        return -1;
    const int64_t t_us = (int64_t)hbp->window_ms * 1000;
    int32_t lo = INT32_MAX;
    int32_t hi = INT32_MIN;
    for (int w = 0; w < hbp->window_count; ++w) {
        for (int b = 0; b < hbp->balls; ++b) {
            mc_segment_t seg;
            if (show_hbp_segment(hbp, w, b, &seg) != 0)
                return -1;
            const int64_t ts[3] = {0, t_us / 2, t_us};
            for (int k = 0; k < 3; ++k) {
                const int32_t p = mc_segment_eval_um(&seg, ts[k]);
                if (p < lo) lo = p;
                if (p > hi) hi = p;
            }
        }
    }
    *min_um = lo;
    *max_um = hi;
    return 0;
}

int show_hbp_fits_span(const show_hbp_t *hbp, int32_t margin_um,
                       int32_t span_um) {
    if (hbp == NULL || margin_um < 0 || span_um <= 0)
        return -1;
    int32_t lo = 0, hi = 0;
    if (show_hbp_position_range(hbp, &lo, &hi) != 0)
        return -1;
    return (lo >= margin_um && hi <= margin_um + span_um) ? 1 : 0;
}

int show_hbp_loopable(const show_hbp_t *hbp, int32_t position_tol_um,
                      int32_t speed_tol_um_s) {
    if (hbp == NULL || hbp->window_count < 1 || hbp->balls < 1) return 0;
    if (position_tol_um < 0) position_tol_um = 0;
    if (speed_tol_um_s < 0) speed_tol_um_s = 0;
    const int64_t tseg = (int64_t)hbp->window_ms * 1000;
    for (int ball = 0; ball < hbp->balls; ++ball) {
        mc_segment_t first, last;
        if (show_hbp_segment(hbp, 0, ball, &first) != 0) return 0;
        if (show_hbp_segment(hbp, hbp->window_count - 1, ball, &last) != 0)
            return 0;
        const int32_t start_um = mc_code_to_um(first.p0);
        const int32_t end_um = mc_segment_eval_um(&last, tseg);
        const int32_t end_v = mc_segment_speed_um_s(&last, tseg);
        const int32_t start_v = mc_speed_decode(first.v0);
        const int32_t dp = end_um - start_um;
        const int32_t dv = end_v - start_v;
        if (dp > position_tol_um || dp < -position_tol_um) return 0;
        if (dv > speed_tol_um_s || dv < -speed_tol_um_s) return 0;
    }
    return 1;
}

int show_plan_window(const show_hbp_t *hbp, int window, int64_t t_start_us,
                     uint8_t seq, show_frame_t *out, int cap) {
    if (hbp == NULL || out == NULL || window < 0 ||
        window >= hbp->window_count || cap < 1 + hbp->balls)
        return -1;

    mc_sync_t sync;
    sync.t_us_low = (uint32_t)t_start_us;
    sync.dt_us = (uint16_t)(hbp->dt_ms * 1000);
    sync.n = (uint8_t)hbp->n;
    sync.seq = seq;

    memset(&out[0], 0, sizeof(out[0]));
    out[0].id = (uint16_t)mc_id_make(0, 2);
    /* The sync fields are all in range and mc_pack_sync cannot fail here. */
    mc_pack_sync(&sync, out[0].data);

    for (int ball = 0; ball < hbp->balls; ++ball) {
        /* balls <= SHOW_MAX_POSITIONS, so the position field and window tag
         * always pack to a valid motion id. */
        const int field = mc_position_field(ball);
        const int id = mc_id_motion(field, window & MC_WINDOW_MAX);
        mc_segment_t seg;
        if (show_hbp_segment(hbp, window, ball, &seg) != 0) return -1;
        memset(&out[1 + ball], 0, sizeof(out[1 + ball]));
        out[1 + ball].id = (uint16_t)id;
        mc_pack_frame(0, &seg, out[1 + ball].data);
    }
    return 1 + hbp->balls;
}
