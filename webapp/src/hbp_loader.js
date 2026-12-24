/**
 * hbp_loader.js — HBP3 streaming reader for browser environments.
 *
 * Reads .hbp pattern files via the File API with lazy, window-based access.
 * Validates the magic number and header size (the same two checks the panel
 * uses at runtime), parses the JSON header for metadata, then lazily reads
 * body frames from the file on demand — never buffering the full body in
 * memory.
 *
 * File layout (design doc):
 *   0..3     Magic  "HBP" + 0x03
 *   4..5     Version uint16 LE (= 3)
 *   6..7     Header Length uint16 LE — bytes in the JSON header
 *   8..N+7   Header JSON text (same fields as HBP2 v1, with "version": 3)
 *   N+8..N+11 Block Count uint32 LE
 *   N+12..   Block Table (blockCount × 24 bytes)
 *   Body     Sequential wire frames, window-major, no gaps
 */

/* ── Constants ─────────────────────────────────────────────────── */

/** HBP3 magic bytes: 'H' 'B' 'P' version-byte-3. */
const HBP_MAGIC = new Uint8Array([0x48, 0x42, 0x50, 0x03]);

/* ── Low-level helpers ─────────────────────────────────────────── */

/**
 * Read a byte slice from a File object.
 * @param {File} file
 * @param {number} offset
 * @param {number} length
 * @returns {Promise<Uint8Array>}
 */
export async function readSlice(file, offset, length) {
  if (length <= 0 || offset >= file.size) return new Uint8Array(0);
  const end = Math.min(offset + length, file.size);
  const blob = file.slice(offset, end);
  const buffer = await blob.arrayBuffer();
  return new Uint8Array(buffer);
}

/** Unsigned little-endian uint16. */
export function readU16LE(buf, off) {
  return buf[off] | (buf[off + 1] << 8);
}

/** Signed little-endian int16. */
export function readI16LE(buf, off) {
  const u = buf[off] | (buf[off + 1] << 8);
  return (u & 0x8000) ? u - 0x10000 : u;
}

/** Unsigned little-endian uint32. */
export function readU32LE(buf, off) {
  return (
    buf[off] |
    (buf[off + 1] << 8) |
    (buf[off + 2] << 16) |
    (buf[off + 3] << 24)
  ) >>> 0;
}

/* ── Magic validation ─────────────────────────────────────────── */

/**
 * Check whether a File begins with HBP3 magic bytes.
 * This is the first runtime check the firmware performs (alongside the
 * header-size check) — two checks only, no JSON parsing at play time.
 * @param {File} file
 * @returns {Promise<boolean>} true if magic matches
 */
export async function validateMagic(file) {
  const hdr = await readSlice(file, 0, 4);
  return (
    hdr.length === 4 &&
    hdr[0] === HBP_MAGIC[0] &&
    hdr[1] === HBP_MAGIC[1] &&
    hdr[2] === HBP_MAGIC[2] &&
    hdr[3] === HBP_MAGIC[3]
  );
}

/* ── Header loading ───────────────────────────────────────────── */

/**
 * Load and validate HBP3 metadata from a File.
 *
 * Reads the first 8 bytes to verify magic + header length, parses the JSON
 * header for window_ms / balls / block_windows, and computes the body
 * offset (after block-count field + block table).
 *
 * @param {File} file
 * @returns {Promise<Object>} Streaming info object
 */
export async function loadHbpInfo(file) {
  // Read magic + version + headerLen (first 8 bytes).
  const hdrBytes = await readSlice(file, 0, 8);
  if (hdrBytes.length < 8) throw new Error('File too small for HBP3');

  // ── Magic check (first runtime check the panel does) ────────────
  for (let i = 0; i < 4; i++) {
    if (hdrBytes[i] !== HBP_MAGIC[i]) {
      throw new Error(
        `Bad HBP3 magic byte ${i}: got 0x${hdrBytes[i].toString(16).padStart(2, '0')} expected 0x${HBP_MAGIC[i].toString(16).padStart(2, '0')}`
      );
    }
  }

  // ── Version check ───────────────────────────────────────────────
  const version = readU16LE(hdrBytes, 4);
  if (version !== 3) throw new Error(`HBP version ${version} — expected v3`);

  // ── Header length / size-fit check (second runtime check) ───────
  const headerLen = readU16LE(hdrBytes, 6);
  if (headerLen > file.size) throw new Error('Header size exceeds file');

  // ── Parse JSON header ───────────────────────────────────────────
  const jsonBytes = await readSlice(file, 8, headerLen);
  const hdr = JSON.parse(new TextDecoder().decode(jsonBytes));

  // ── Block count + body offset ───────────────────────────────────
  const blockCountPos = 8 + headerLen;
  const bcBuf = await readSlice(file, blockCountPos, 4);
  if (bcBuf.length < 4) throw new Error('Cannot read block count');
  const blockCount = readU32LE(bcBuf, 0);
  const bodyOffset = blockCountPos + 4 + blockCount * 24;

  // ── Extract key fields ──────────────────────────────────────────
  const gridCols = (hdr.grid && hdr.grid[0]) || 10;
  const gridRows = (hdr.grid && hdr.grid[1]) || 12;
  const balls = gridCols * gridRows;
  const windowMs = hdr.window_ms || 10;
  const dtMs = hdr.dt_ms || 10;
  const blockWindows = hdr.block_windows || 64;
  const durationMs = hdr.duration_ms || 0;

  const windowCount = hdr.window_count || 0;
  if (windowCount <= 0) throw new Error('Header has no window_count');

  return {
    version,
    header: hdr,
    blockCount,
    bodyOffset,
    gridCols,
    gridRows,
    balls,
    windowMs,
    dtMs,
    blockWindows,
    windowCount,
    durationMs,
    maxUm: 2000000, // 2 m installation range
  };
}

/* ── Body / wire-frame reads ───────────────────────────────────── */

/**
 * Byte offset inside the body for a given window index.
 * Body is sequential, window-major, no gaps:
 *   win0_ball0..ballN-1 | win1_ball0..ballN-1 | ...
 */
export function windowBodyOffset(bodyStart, windowIndex, balls) {
  return bodyStart + windowIndex * balls * 8;
}

/**
 * Parse a single ball wire frame from a buffer.
 * Each frame is 8 bytes: [p0_u16][v0_s16][a0_s16][j_s16] — LE.
 */
export function parseBallFrame(buf, off) {
  return {
    p0: readU16LE(buf, off),
    v: readI16LE(buf, off + 2),
    a: readI16LE(buf, off + 4),
    j: readI16LE(buf, off + 6),
  };
}

/**
 * Convert p0 wire code to micrometre position.
 * The u16 range [0..65535] maps linearly to [0, maxUm].
 */
/**
 * Convert a p0 wire code to micrometres.  motion_core decodes with
 * um = floor(code × 2 000 000 / 65 535) (test U2); use the same integer
 * ratio so the viewer matches the node exactly.
 */
export function wireCodeToUm(code, maxUm = 2000000) {
  const clamped = Math.max(0, Math.min(65535, code));
  return Math.floor((clamped * maxUm) / 65535);
}

/**
 * Lazily read position values for one window from the HBP file.
 *
 * @param {File}     file        - The .hbp File object
 * @param {Object}   info        - Streaming info from loadHbpInfo()
 * @param {number}   windowIndex - 0-based window index
 * @returns {Promise<Float32Array>} Per-ball micrometre positions
 */
export async function getWindowPositions(file, info, windowIndex) {
  if (windowIndex < 0 || windowIndex >= info.windowCount) {
    return new Float32Array(info.balls);
  }

  const off = windowBodyOffset(info.bodyOffset, windowIndex, info.balls);
  const frameBytes = info.balls * 8;
  const buf = await readSlice(file, off, frameBytes);

  const positions = new Float32Array(info.balls);
  for (let b = 0; b < info.balls; b++) {
    positions[b] = wireCodeToUm(readU16LE(buf, b * 8), info.maxUm);
  }
  return positions;
}

/**
 * Read and parse every ball wire frame of one window.
 *
 * @param {File}     file        - The .hbp File object
 * @param {Object}   info        - Streaming info from loadHbpInfo()
 * @param {number}   windowIndex - 0-based window index
 * @returns {Promise<Array<{p0:number,v:number,a:number,j:number}>>}
 */
export async function getWindowFrames(file, info, windowIndex) {
  if (windowIndex < 0 || windowIndex >= info.windowCount) return [];
  const off = windowBodyOffset(info.bodyOffset, windowIndex, info.balls);
  const buf = await readSlice(file, off, info.balls * 8);
  const frames = new Array(info.balls);
  for (let b = 0; b < info.balls; b++) {
    frames[b] = parseBallFrame(buf, b * 8);
  }
  return frames;
}

/**
 * Evaluate one wire segment tau microseconds after its window start.
 *
 * Integer Horner form identical to motion_core's seg_eval_um (whitepaper
 * §4.7): truncating division, BigInt so the j·τ products stay exact.
 *   p = floor(p0 · 2 000 000 / 65 535)   v = v0 · 40
 *   a = a0 · 1000                        j = j · 1 000 000
 *   x = ((j·τ/6)/1e6 + a/2); x = (x·τ)/1e6 + v; x = (x·τ)/1e6 + p
 */
export function segmentEvalUm(frame, tauUs) {
  const UM = 1000000n;
  const p = (BigInt(frame.p0) * 2000000n) / 65535n;
  const v = BigInt(frame.v) * 40n;
  const a = BigInt(frame.a) * 1000n;
  const j = BigInt(frame.j) * UM;
  const t = BigInt(Math.max(0, Math.round(tauUs)));
  let x = (j * t) / 6n / UM + a / 2n;
  x = (x * t) / UM + v;
  x = (x * t) / UM + p;
  return Number(x);
}
