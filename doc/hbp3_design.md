# HBP3 — Block-Oriented Streaming Playback Format

## Overview

HBP replaces the current "parse everything, then transform every frame at runtime" approach with a zero-parsing streaming format. Each block on disk IS the exact byte sequence that goes over CAN: no JSON parsing, no per-window transforms, no CRC checks at play time. The file layout is fixed; the panel reads sequentially from SD and streams to CAN.

## Runtime Checks (Panel Only)

When opening a `.hbp` file for playback, the panel performs exactly two checks:

1. **Magic number**: First 4 bytes == `0x48 0x42 0x50 0x03` ("HBP" + version byte 3)
2. **Size fit**: The `header_size` field (bytes [6:8]) must be ≤ file size as reported by `fstat()` on the SD card

That's it. No JSON parsing at runtime. No CRC validation. No SHA256. No block table walk. Everything else is validated at bake time.

## File Layout

```
Offset  Size    Field             Description
------+-------+------------------+----------------------------------------
0      4 B     Magic             0x48, 0x42, 0x50, 0x03 ("HBP" + version)
4      2 B     Version           = 3 (little-endian uint16)
6      2 B     Header Length     Size of header JSON in bytes (uint16 LE)
8      Var     Header JSON       Same structure as HBP2 but version: 3
N      4 B     Block Count       Number of blocks (uint32 LE)
N+4    N×24    Block Table       Per-block metadata entries (see below)
End     Var     Body            Sequential wire frames, no gaps
```

### Header JSON (same as v2, version = 3)

```json
{
  "version": 3,
  "grid": [10, 12],
  "dt_ms": 10,
  "n": 3,
  "window_ms": 100,
  "window_count": 145,
  "frame_count": 4350,
  "duration_ms": 29000,
  "block_windows": 64,
  "codec": "none",
  "calibration": { "steps_per_mm_q16": 1668861 },
  "sha256": "<sha256hex>"
}
```

The header JSON is validated at bake time by pattern_core and host tests. The running panel caches `window_ms` and `balls` from it but never calls `strstr()` or `strtoul()` during playback.

### Block Table (per-block, 24 bytes)

```
[0:4]   block_number      uint32 LE  Which window batch (0, 64, 128...)
[4:8]   windows           uint32 LE  Window count in this block
[8:12]  byte_count        uint32 LE  Raw body bytes (windows × balls × 8)
[12:16] crc32             uint32 LE  CRC32 over body bytes for this block
[16:20] data_offset       uint32 LE  Offset in file where body starts
[20:24] reserved          4 B        Zero (alignment)
```

Block count × 24 = total table size. Entries are sorted by `block_number`, sequential.

### Body

Body is the raw wire frames, window-major, balls-minor, no gaps. Each frame is exactly 8 bytes: `[p0_u16][v0_s16][a0_s16][j_s16]` — little-endian.

Layout in file (for a 10×12 grid = 120 balls):

```
win0_ball0..win0_ball119, win1_ball0..win1_ball119, ..., win144_ball0..win144_ball119
```

Total body size = `window_count × balls × 8` bytes. This is identical to HBP2 body but now it's the ONLY data touched at runtime. No transformation function. The panel reads directly from the SD file buffer and sends over CAN.

## Stream Playback Pipeline (Panel Master)

```
SD .hbp ──read──▶ PSRAM buffer ──send──▶ CAN bus
                    ▲ refill
               when remaining < 1 block
```

### Runtime flow on the panel:

1. **Open**: `fopen()` the `.hbp` file. Read first 4 bytes → check magic. Read bytes [6:8] → check header_size ≤ fstat(). If either fails, abort playback. Cache `window_ms` and `balls` from header JSON (only parse once at open time).

2. **Preload**: Read first 64 windows (one block, ~500-600 KB) into a PSRAM buffer. This gives ~0.5s of lookahead for a 120-ball grid at 10ms windows.

3. **Stream loop**:
   - Each window: emit sync frame (type-2 CAN, 8 bytes, 20ms before T), then emit N ball frames (each 8 bytes, window-major order). Send over CAN as-is — zero transform.
   - When PSRAM buffer remaining drops below one block size, issue next SD read to refill. This is a sequential `fread()` — no seeks.
   - Pipeline fills the node's rolling buffer ahead; nodes receive frames with ~0.5s headroom.

4. **Loop at EOF**: When all windows have been emitted and `loopable == true`, seek back to file start (`fseek(f, 0, SEEK_SET)`), preload first block, continue streaming from window 0.

5. **Stop naturally**: Pipeline drains — any remaining buffered windows are sent to CAN. Nodes play through their last frame, then idle. No explicit "stop" command needed; the pipeline going dry IS the stop.

6. **Immediate stop** (optional): If a STOP command arrives mid-stream, set a flag and break out of the loop after sending any already-buffered frames for the current window. Nodes that have not yet received it will see nothing; next start sends sync first.

## Panel Code Changes (esp32gui / show_player.cpp)

Replace all existing HBP2 code with:

```cpp
// show_player.h — new streaming player API
#ifndef SHOW_PLAYER_H
#define SHOW_PLAYER_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define HBP_MAGIC        0x48425003  // "HBP" + byte 3
#define HBP_BODY_BUF     (1024 * 1024)  // 1 MB PSRAM body buffer
#define HBP_BLOCK_SIZE   (64 * 120 * 8)  // ~600 KB default

typedef struct {
    FILE         *f;        // SD file handle
    uint8_t       buf[HBP_BODY_BUF];  // PSRAM body buffer
    size_t        buf_len;  // bytes loaded into buf
    size_t        buf_pos;  // next read position in buf
    int           window_ms;  // cached from header
    int           balls;     // grid[0] × grid[1]  
    int           window_count;
    int           current_window;
    bool          loopable;
    bool          playing;  // true between open and drain-complete
} hbp_player_t;

// Open file: check magic + size, preload first block into PSRAM.
int  hbp_player_open(hbp_player_t *p, const char *path);

// Stream next window's frames from buffer (already in wire format).
// Returns frame count for this window (1 sync + N ball), or -1 on EOF/error.
int  hbp_player_stream_next(hbp_player_t *p, 
                            uint8_t sync_frame[8],
                            uint8_t ball_frames[][8], int max_balls);

// Check if at end of file. Call after stream to decide whether loop or stop.
int  hbp_player_at_end(const hbp_player_t *p);

// Seek back to start (for looping). Refills buffer from beginning.
void hbp_player_seek_start(hbp_player_t *p);

// Drain remaining buffered frames, then close and release resources.
void hbp_player_close(hbp_player_t *p);

#endif
```

### Stream loop pseudocode:

```cpp
bool show_playing = false;

int show_player_start(const char *path, bool loop) {
    hbp_player_t p;
    if (hbp_player_open(&p, path) != 0) return -1;  // magic/size check
    
    p.loopable = loop;
    show_playing = true;
    
    while (show_playing) {
        uint8_t sync_frame[8];
        uint8_t ball_frames[120][8];  // max balls
        
        int frames = hbp_player_stream_next(&p, sync_frame, ball_frames, p.balls);
        if (frames <= 0) break;  // EOF or error
        
        // Send sync frame over CAN (type-2, 20ms before T)
        can_send(sync_frame, 8, CAN_TYPE_SYNC, 0);
        
        // Send ball frames over CAN (type-0, one per position)
        for (int i = 0; i < p.balls; i++) {
            can_send(ball_frames[i], 8, CAN_TYPE_MOTION, i);
        }
        
        // Delay until next window's time (e.g., 10ms windows)
        delay_ms(p.window_ms);
    }
    
    hbp_player_close(&p);
    show_playing = false;
    return 0;
}

void show_player_stop(void) {
    show_playing = false;
}

bool show_player_is_playing(void) {
    return show_playing;
}
```

## Pattern Core Changes (lib/pattern_core / hbp.cpp)

### write_hbp() — new format writer

Replace `write_hbp()` (v2) with a v3 writer:

```cpp
// pc::write_hbp(path, file, traj, error) writes the HBP format:
// - 4 B magic + 2 B version(3) + 2 B header length
// - Header JSON (same fields as v2 but "version": 3)  
// - Block table (one entry per 64-window batch, sorted by block_number)
// - Body: sequential wire frames, window-major order
// Returns true on success, false on error (writes reason to *error).
bool write_hbp(const std::string &path, const AnimFile &file,
               const Trajectory &traj, std::string *error);

// pc::read_hbp(path, out) reads a previously written HBP file:
// - Validates magic at bake time
// - Parses header JSON to extract metadata  
// - Returns body pointer + metadata for host-side verification
struct HbpPlayback {
    int window_ms;
    int balls;            // cols × rows
    int window_count;
    const uint8_t *body;  // pointer into loaded file data
    size_t body_size;     // window_count × balls × 8
};

bool read_hbp(const std::string &path, HbpPlayback *out, std::string *error);
```

### Bake-time steps (pattern_core):

1. Compute wire frames from trajectory (same as v2: `make_wire_frames()`)
2. Write header JSON with `"version": 3` and all fields identical to v2 output  
3. Compute block table: split body into blocks of `block_windows` (64) windows each
   - Each entry: block_number, windows_in_block, byte_count, crc32_of_body_bytes, data_offset
4. Write body bytes sequentially: window 0 ball 0..N-1, window 1 ball 0..N-1...
5. Compute SHA256 over body bytes and embed in header JSON for verification

### Block table details:

```cpp
// For a file with WINDOW_COUNT total windows and BLOCK_WINDOWS = 64:
const int BLOCK_WINDOWS = 64;
int block_count = (WINDOW_COUNT + BLOCK_WINDOWS - 1) / BLOCK_WINDOWS;

// Per entry in block table (24 bytes each):
struct HbpBlockEntry {
    uint32_t block_number;   // 0, 1, 2...
    uint32_t windows_in_block;  // first block may be < BLOCK_WINDOWS
    uint32_t byte_count;       // windows × balls × 8
    uint32_t crc32;            // CRC32 over body bytes in this block
    uint32_t data_offset;      // offset from start of file to body bytes  
};
```

### SHA256 placement:

SHA256 is embedded in the header JSON as `"sha256": "<hex_string>"`. It covers the entire body bytes (after block table, until end of file). This allows the panel to verify body integrity with a single compute if desired, but does not require it — the two runtime checks (magic + size) are sufficient for correct operation.

## lib/show_core Changes

Remove all HBP2-specific code from show_core:
- Remove `show_hbp_parse()`, `show_hbp_segment()`, `show_plan_window()`, etc.
- Add new streaming body accessors:

```cpp
// Verify magic number at runtime (panel open)
int hbp_validate_magic(const uint8_t *data, size_t size);  // returns 0 if OK

// Get cached metadata from header (set by pattern_core at bake time)  
int hbp_balls(void);                // grid[0] × grid[1], set once at open
int hbp_window_ms(void);            // window duration in ms, set once at open

// Get body pointer and size for streaming reads
const uint8_t *hbp_body_ptr(void);  // points to body bytes in PSRAM
size_t hbp_body_size(void);         // total body byte count
```

## Fly-Micro4 / rp2040 Node Changes (lib/show_core)

Fly node code stays essentially unchanged — it receives the same CAN frames that arrive from the panel. The difference is purely on the master side:

- Node's `show_node_sync()` and `show_node_motion()` interfaces remain identical
- Node's rolling window tag buffer for MISS reporting remains identical  
- No changes to `show_node_tick()` or step chunk generation

The only Fly change needed is any body-parsing logic if it was doing per-window transforms (which it shouldn't be — that's a master-side operation). If the node ever parsed HBP bytes directly, update it to accept the new v3 format with magic check at open time.

## Webapp Pattern Viewer Changes

Update the browser-side pattern viewer to handle HBP format:

### Runtime checks in JS:
1. Read first 4 bytes from File object via `File.slice(0, 4)` and `FileReader`
2. Check magic == `"HBP3"` (bytes 0x48, 0x42, 0x50, 0x03)
3. Read bytes [6:8] as `header_size` via DataView — verify it's ≤ file.size()

### Loading pipeline:
```js
async function loadHbpFile(file) {
    // Check magic and size (same two checks as panel)
    const headerBytes = await readSlice(file, 0, 8);
    if (headerBytes[0] !== 0x48 || ...) throw "invalid hbp";
    const headerLen = headerBytes[6] | (headerBytes[7] << 8);
    if (headerLen > file.size) throw "size mismatch";
    
    // Parse header JSON for metadata
    const jsonText = await readSlice(file, 8, headerLen);
    const hdr = JSON.parse(jsonText);
    const windowMs = hdr.window_ms;
    const balls = hdr.grid[0] * hdr.grid[1];
    const blockWindows = hdr.block_windows || 64;
    
    // Calculate body offset: 8 (magic+hdr) + headerLen + blockCount*24
    const blockCountPos = 8 + headerLen;
    const blockCount = await readU32(file, blockCountPos);
    const tableEnd = blockCountPos + 4 + blockCount * 24;
    
    // Return body info for streaming reads
    return { windowMs, balls, blockWindows, tableEnd };
}
```

### Display pipeline:
- No per-frame transforms needed — body bytes ARE the wire frames in correct layout  
- For display: read body, parse `[p0][v0][a0][j]` every 4th byte as a single frame, group by window for animation rendering
- Body is sequential: first `balls × 8` bytes = window 0 (ball 0..N-1), next `balls × 8` bytes = window 1...
- For large files (>1 MB), use `File.slice()` to read only the windows needed for current display frame — lazy load, no full-file buffering

### UI updates:
- Add HBP loader (reads from file picker or drag-and-drop)
- Show progress indicator during block loading  
- Display grid animation using loaded body frames, same as v2 but with sequential reads instead of JSON transforms
- Support loop playback by seeking back to file start when all windows displayed

## Host Tests Changes (tests/ and tools/)

Update the host test harness and pattern checker:

### Build new .hbp test fixtures:
```bash
# Bake a pattern into HBP format
cmake --build build
./build/pattern_check patterns/golden_sine.anim.json --output patterns/golden_sine.hbp

# This should create the HBP v3 file with proper magic, block table, and body
# The binary should exit 0 if all checks pass
```

### Test additions:
1. **Magic check test**: Read first 4 bytes of output `.hbp`, verify they equal `0x48 0x42 0x50 0x03`
2. **Size fit test**: Verify header_length field (bytes 6-7) ≤ file size reported by `fstat()`
3. **Body integrity test**: Read all body bytes, compare against expected frames from trajectory (golden sine)  
4. **Block table test**: For each block entry, verify crc32(body_bytes_for_block) matches stored crc32
5. **Streaming loopback test**: Stream windows 0..N-1, then seek to start and stream 0..N-1 again — compare first pass vs second pass for identical results (loopable take)
6. **Non-loopable end test**: Non-loopable takes should emit EOF after last window, not auto-loop

### Update existing tests:
- All `.hbp` fixtures previously generated as v2 now use new format (version 3)
- `pattern_check` tool outputs `.hbp` by default; add `--legacy` flag to output v2 if needed for compatibility testing
- Any test that reads HBP files should parse the new magic + block table layout

## webapp/build.sh or package.json Updates

Add build step to bake patterns into HBP format during the webapp development cycle:

```json
{
  "scripts": {
    "bake": "cmake --build build && ./build/pattern_check patterns/golden_sine.anim.json --output patterns/golden_sine.hbp",
    "watch": "npm run watch & while true; do cmake --build build && ./build/pattern_check patterns/sine_10s.anim.json --output patterns/sine_10s.hbp; sleep 1; done"
  }
}
```

This way `webapp/` viewers always have an up-to-date `.hbp` file for pattern testing. The `watch` command continuously regenerates the HBP when source changes are detected.

## Summary of Runtime Checks (Panel)

Two checks only:
1. **Magic**: Read first 4 bytes → must equal `0x48 0x42 0x50 0x03` ("HBP" + version byte 3)
2. **Size fit**: Read bytes [6:8] as `header_size` (uint16 LE) → must be ≤ file size from `fstat()`

That's all. Everything else is validated at bake time by pattern_core and host tests. After these two checks pass, the panel streams body sequentially to CAN with zero transforms.
