#ifndef PATTERN_CORE_HBP_H
#define PATTERN_CORE_HBP_H

#include "motion_core.h"
#include "pattern_core/types.h"

#include <stddef.h>
#include <stdint.h>
#include <string>
#include <vector>

namespace pc {

/* HBP magic constant.  "HBP" followed by version byte 0x03 for v3.
 * The same four bytes appear in the file: 0x48, 0x42, 0x50, 0x03. */
constexpr uint32_t HBP_MAGIC = 0x48425003u;

/* Minimal playback metadata for streaming consumers (panel / webapp).
 * body points into the file buffer owned by read_hbp_stream and is valid
 * until the next read_hbp_stream call. */
struct HbpPlayback {
    int window_ms   = 0;
    int balls       = 0;        /* cols x rows */
    int window_count = 0;
    const uint8_t *body     = nullptr;  /* body pointer into loaded data */
    size_t body_size        = 0;      /* window_count x balls x 8 */
};

/* One self-describing playback file for the installation master.  The body
 * is a sequence of 8-byte cubic wire frames in window-major order:
 *   window * ball_count + ball
 * Each window is n * dt_ms long.  No raw 32-bit trajectory is stored. */
struct Playback {
    AnimFile file;
    int window_ms = 0;
    int window_count = 0;
    std::vector<mc_segment_t> frames;   /* window-major */
    std::string codec = "none";
};

/* Build the wire-frame stream from a baked trajectory.  The first window
 * uses the trajectory position and velocity; later windows start from the
 * previous frame's quantized endpoint so the node's join check is exact. */
bool make_wire_frames(const AnimFile &file, const Trajectory &traj,
                      std::vector<mc_segment_t> *frames, int *window_ms,
                      std::string *error);

/* Write/read HBP3 files (doc/hbp3_design.md).  write_hbp emits the v3
 * layout: magic, version field 3, header JSON, block count, 24-byte block
 * table (block_number, windows, byte_count, crc32, data_offset, reserved)
 * and the sequential wire-frame body.  read_hbp is the bake-time validator:
 * full header, block CRC and body SHA-256 checks.  Both refuse a take whose
 * report is not clean.
 *
 * For streaming consumers (panel / webapp), use read_hbp_stream which only
 * performs the two runtime checks (magic + header size), parses the header
 * once for metadata, then returns a direct pointer into the body. */
bool write_hbp(const std::string &path, const AnimFile &file,
               const Trajectory &traj, std::string *error);
/* Same encoder as write_hbp, returning the complete HBP3 bytes in memory
 * (the panel uses this for a baked pose without touching the SD card). */
bool encode_hbp(const AnimFile &file, const Trajectory &traj,
                std::vector<uint8_t> *out, std::string *error);
int  read_hbp_stream(const std::string &path, HbpPlayback *out,
                     std::string *error);
bool read_hbp(const std::string &path, Playback *playback, std::string *error);

std::string sha256_hex(const uint8_t *data, size_t size);

}  // namespace pc

#endif /* PATTERN_CORE_HBP_H */
