#ifndef MOTION_CORE_H
#define MOTION_CORE_H

#include <stdint.h>

#if defined(ARDUINO_ARCH_RP2040)
#include <pico.h>
/* Functions called from the can2040 PIO IRQ must not fetch from the XIP
 * flash: core 0 traffic stalls flash fetches, and a 4-word PIO RX FIFO at
 * 1 Mbit/s overflows in ~40 us (symptom: can2040 RXSTALL / NOTIFY_ERROR,
 * dropped frames and panel ACK errors under show load). */
#define MC_RAM_FUNC(name) __not_in_flash_func(name)
#else
#define MC_RAM_FUNC(name) name
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/*  Compile-time limits (H2) — FasTimed values, whitepaper §5.3        */
/* ------------------------------------------------------------------ */

#define MC_TICKS_PER_S          16000000  /* 62.5 ns per tick     */
#define MC_MIN_CMD_TICKS        3200      /* 200 µs minimum chunk */
#define MC_MAX_STEPS_PER_CHUNK  128       /* |steps| limit        */

/* Compile-time assert verifies these right here. */
typedef char mc_static_assert_ticks[(MC_TICKS_PER_S == 16000000) ? 1 : -1];
typedef char mc_static_assert_cmd[(MC_MIN_CMD_TICKS == 3200) ? 1 : -1];
typedef char mc_static_assert_steps[(MC_MAX_STEPS_PER_CHUNK == 128) ? 1 : -1];

/* Expose constants for harness compile-time checks. */
int32_t  mc_get_ticks_per_s(void);
int32_t  mc_get_min_cmd_ticks(void);
int16_t  mc_get_max_steps_per_chunk(void);

/* ------------------------------------------------------------------ */
/*  Units and quantization (§2 of the TDD list)                        */
/* ------------------------------------------------------------------ */

/* Position code ↔ micrometre conversion:
 *   z = code × 2 000 000 / 65 535                     (exact integer form)
 *   code = round(z / 2 000 mm × 65 535)
 */
int32_t  mc_code_to_um(uint16_t code);
uint16_t mc_um_to_code(int32_t um);

/* Speed encoding: 0.04 mm/s LSB, signed 16-bit (±1310 mm/s).
 * Values past ±1 310 mm/s are rejected with -1, not wrapped. */
int16_t  mc_speed_encode(int32_t speed_um_s);
int32_t  mc_speed_decode(int16_t speed_code);

/* Wire range check: 0 … 2 000 000 µm (§4.2). */
int mc_um_in_range(int32_t um);

/* ------------------------------------------------------------------ */
/*  11-bit identifiers (§3 of the TDD list, addressing doc §2/§4)      */
/* ------------------------------------------------------------------ */

#define MC_ID_MAX       0x7FF  /* 11-bit standard identifier only */
#define MC_MOTION_BIT   0x400  /* bit 10: 1 = motion, 0 = control */
#define MC_WINDOW_MAX   7      /* 3-bit send-ahead window tag     */
#define MC_BOARD_COUNT  30     /* board IDs 0…29                 */
#define MC_BOARD_ALL    31     /* broadcast on status/command    */
#define MC_NODE_COUNT   30     /* legacy alias for MC_BOARD_COUNT */
#define MC_AXES_PER_NODE 4

/* Control frame types (bit 10 = 0).  One canonical set for the node, the
 * panel and the host tests.  SPAN_REPORT (1), PARAM (6), MISS (9),
 * VERSION_REQ/RSP (12/13) and HEALTH (14) are defined with their payloads
 * below; the rest have no payload struct in this core. */
#define MC_TYPE_MOTION       0
#define MC_TYPE_SYNC         2
#define MC_TYPE_STATUS       3
#define MC_TYPE_COMMAND      4
#define MC_TYPE_HOME         5
#define MC_TYPE_FAULT        7
#define MC_TYPE_DISC         8
#define MC_TYPE_ASSIGN      10
#define MC_TYPE_ASK         11

/* Motor fields skip 63 because (63 << 4) | 0 is Katapult's admin
 * identifier 0x3F0 (Fly_Micro4_addressing.md §2).  raw = board × 4 + axis
 * maps to 0…62 and 64…120.  Field 63 and fields 121…127 are never motors. */
#define MC_MOTOR_FIELD_SKIP 63
#define MC_MOTOR_FIELD_MAX  120

/* raw is board × 4 + axis, 0…119.  Returns the wire motor field, or -1. */
int mc_raw_to_motor_field(int raw);

/* A field in 0…120 other than 63 is a motor field. */
int mc_motor_field_valid(int field);

/* Position-addressed motion (Fly_Micro4_addressing.md §2.1).  The show master
 * does not know which board owns a grid position: motion frame type 0 carries
 * the field of the ball/position instead.  The Fly is told, per local axis,
 * which position it drives with a PARAM/POSMAP frame; it accepts the four
 * fields that result.  Position 0…119 maps through the same skip-63 wire
 * encoding, so the 11-bit allocation does not change. */
int mc_position_field(int position);       /* 0…119 → wire field, -1 invalid */

/* Motor index 0…3 whose configured position maps to `field`, or -1. */
int mc_posmap_motor(const uint8_t position[MC_AXES_PER_NODE], int field);

/* Each entry is a position 0…119, or MC_POS_UNASSIGNED; assigned entries
 * must be unique. */
int mc_posmap_valid(const uint8_t position[MC_AXES_PER_NODE]);

/* Identifier map.  Bit 10 splits the 11-bit space in half:
 *
 *   bit 10 = 1  motion   [9:3] motor field  [2:0] window (0…7)
 *   bit 10 = 0  control  [9:6] type  [5:1] board (0…29, 31 = all)  [0]=0
 *
 *     type 1   SPAN_REPORT  board 0…29
 *     type 2   sync         broadcast
 *     type 3–6 board/param  board 0…29 or 31
 *     type 7   reserved (keeps Katapult 0x1E8/0x1E9 invalid)
 *     type 8   DISC         broadcast
 *     type 9   MISS         board 0…29
 *     type 10  ASSIGN       board 0…29
 *     type 11  ASK          broadcast
 *     type 12  VERSION_REQ  board 0…29 or 31
 *     type 13  VERSION_RSP  board 0…29
 *     type 14  HEALTH       board 0…29
 *     type 15  reserved (keeps Katapult 0x3F0/0x3F1 invalid)
 *
 * mc_id_make(field, 0) builds a window-0 motion id; use mc_id_motion() to
 * set the 3-bit window. mc_id_make(board, type) builds a control id. */
int mc_id_motion(int field, int window);
int mc_id_make(int field, int type);

/* Validity and decode. An id above 0x7FF is invalid (I1).
 * mc_id_field() returns the motor field for motion and the board for
 * control. */
int mc_id_valid(int id);
int mc_id_field(int id);
int mc_id_type(int id);    /* 0 for motion, 2…14 for control */
int mc_id_window(int id);  /* 0…7 for motion, -1 for control */

/* Entity decode (I7): the field is a motor for type 0, a board for
 * types 3–7, 10 and 12–14. The other kinds return -1. */
int mc_id_motor(int id);
int mc_id_board(int id);
int mc_id_node(int id);    /* legacy alias for mc_id_board */

/* Legacy board×4+axis grouping (I8): board b maps to the four fields for
 * raw 4b … 4b+3. Type-0 motion is position-addressed now
 * (mc_position_field/mc_posmap_motor); these helpers keep the old grouping
 * for the CAN-ID budget and the release identity check. */
int mc_board_first_motor(int board);      /* -1 outside 0…29 */
int mc_board_owns_motor(int board, int motor);
int mc_node_first_motor(int node);        /* legacy aliases */
int mc_node_owns_motor(int node, int motor);

/* Legacy accept filter (I9): board-addressed frames for board b, field 127
 * on types 3–7, and field 0 on types 2, 8 and 11. The type-0 branch is the
 * old board×4+axis view; a node filters motion with
 * mc_posmap_motor() instead. */
int mc_board_accepts_id(int board, int id);
int mc_node_accepts_id(int node, int id); /* legacy alias */

/* ------------------------------------------------------------------ */
/*  Motion frame: one cubic segment per motor (whitepaper §4.2)        */
/* ------------------------------------------------------------------ */

/* Wire layout, exactly 8 bytes, little-endian:
 *   [ p0 : u16 ][ v0 : s16 ][ a0 : s16 ][ j : s16 ]
 *   p0  absolute position code (0 = 0 mm, 65535 = 2 000 mm)
 *   v0  speed, 0.04 mm/s units
 *   a0  acceleration, 1 mm/s² units
 *   j   constant jerk, 1 m/s³ units
 * Type 0 is the motion type. Type 1 is reserved and rejected. */
typedef struct {
    uint16_t p0;
    int16_t  v0;
    int16_t  a0;
    int16_t  j;
} mc_segment_t;

int mc_pack_frame(int type, const mc_segment_t *seg, uint8_t buf[8]);
int mc_unpack_frame(const uint8_t buf[8], int len, int expect_type,
                    mc_segment_t *seg);

/* Alternative per-node packing (whitepaper §4.3, TDD P9): four
 * full-range positions in one 8-byte frame, little-endian:
 *   [ p_axis0 : u16 ][ p_axis1 : u16 ][ p_axis2 ][ p_axis3 ]
 * Velocity is derived by the node from buffered frames.  Unpacking sets
 * per_node = 1, so the result cannot be mistaken for the type-0 cubic
 * per-motor baseline. */
typedef struct {
    uint16_t pos[MC_AXES_PER_NODE];
    int per_node;
} mc_node_positions_t;

int mc_pack_node_frame(const mc_node_positions_t *f, uint8_t buf[8]);
int mc_unpack_node_frame(const uint8_t buf[8], int len,
                         mc_node_positions_t *f);

/* Pure segment evaluation, shared by the stateful playback API and the
 * host node tests. τ is microseconds since the segment start. */
int32_t mc_segment_eval_um(const mc_segment_t *seg, int64_t tau_us);
int32_t mc_segment_speed_um_s(const mc_segment_t *seg, int64_t tau_us);
int32_t mc_segment_accel_um_s2(const mc_segment_t *seg, int64_t tau_us);

/* ------------------------------------------------------------------ */
/*  Sync, status and commissioning payloads (§4.5; TDD P4–P8)          */
/* ------------------------------------------------------------------ */

/* Sync / window header, type 2, field 0, exactly 8 bytes, little-endian:
 *   [0..3] t_us_low (u32) [4..5] dt_us (u16) [6] n [7] seq */
typedef struct {
    uint32_t t_us_low;
    uint16_t dt_us;
    uint8_t  n;
    uint8_t  seq;
} mc_sync_t;

int mc_pack_sync(const mc_sync_t *s, uint8_t buf[8]);
int mc_unpack_sync(const uint8_t buf[8], mc_sync_t *s);

/* Reconstruct the int64 timeline from a sequence of t_us_low values. */
typedef struct {
    uint32_t last_low;
    int64_t  high_us;
    int      valid;
} mc_sync_time_t;

void mc_sync_time_reset(mc_sync_time_t *t);
int64_t mc_sync_time_unwrap(mc_sync_time_t *t, uint32_t low);

/* Status frame, type 3, exactly 8 bytes, little-endian. */
#define MC_STATUS_IDLE     0
#define MC_STATUS_HOMING   1
#define MC_STATUS_PRIMED   2
#define MC_STATUS_PLAYING  3
#define MC_STATUS_HOLDING  4
#define MC_STATUS_FAULT    5
/* TMC drivers are not configured yet (UART/driver power off). The node keeps
 * retrying begin(); this is not a fault and no motion is accepted. */
#define MC_STATUS_WAIT_DRIVER 6

#define MC_STATUS_FAULT_SAMPLE_TIMEOUT  (1u << 0)
#define MC_STATUS_FAULT_SYNC_LOST       (1u << 1)
#define MC_STATUS_FAULT_OUT_OF_RANGE    (1u << 2)
#define MC_STATUS_FAULT_ACCEL           (1u << 3)
#define MC_STATUS_FAULT_UNDERRUN        (1u << 4)
#define MC_STATUS_FAULT_FOLLOWING       (1u << 5)
#define MC_STATUS_FAULT_RESET           (1u << 6)
/* A DIAG held past the thermal hold: the node stopped the whole board and
 * ignores motion/animation until a power cycle. See fly_precaution thermal_step. */
#define MC_STATUS_FAULT_THERMAL         (1u << 7)

typedef struct {
    uint8_t state;
    uint8_t fault_flags;
    uint8_t following_error[4];   /* steps, saturated at 255 */
    uint8_t buffer_depth;
    uint8_t last_seq;
} mc_status_t;

int mc_pack_status(const mc_status_t *s, uint8_t buf[8]);
int mc_unpack_status(const uint8_t buf[8], mc_status_t *s);

/* Command frame, type 4, exactly 8 bytes, little-endian:
 *   [0] action: 1 up, 2 down, 3 stop, 4 enter bootloader, 0x7F re-identify
 *   [1] axis_mask, bit n selects axis n
 *   [2..3] distance_mm   [4..5] speed_mm_s   [6] seq   [7] reserved (0)
 * Action 4 is sent to one board ID only (0…29); field 127 is rejected.
 * A re-identify command is broadcast to field 127. It tells every board to
 * drop its RAM board ID and stop; the board then answers the next ASK. */
#define MC_CMD_UP               1
#define MC_CMD_DOWN             2
#define MC_CMD_STOP             3
#define MC_CMD_ENTER_BOOTLOADER 4
#define MC_CMD_MOVE_TO          5   /* distance_mm = absolute target */
#define MC_CMD_MOTOR_ENABLE     6   /* axis_mask; field 0…29 or 31 (all) */
#define MC_CMD_MOTOR_DISABLE    7   /* axis_mask; field 0…29 or 31 (all) */
#define MC_CMD_REIDENTIFY       0x7F
#define MC_AXIS_MASK_ALL        0x0F

/* Field rules shared by the panel and the node. Actions 1, 2, 3, 6, 7 and
 * 0x7F accept a board ID 0…29 or field 31. Actions 4 and 5 accept only one
 * board ID. */
int mc_command_field_ok(uint8_t action, int field);

typedef struct {
    uint8_t  action;
    uint8_t  axis_mask;
    uint16_t distance_mm;
    uint16_t speed_mm_s;
    uint8_t  seq;
} mc_command_t;

int mc_pack_command(const mc_command_t *c, uint8_t buf[8]);
int mc_unpack_command(const uint8_t buf[8], int len, mc_command_t *c);

/* Home frame, type 5, exactly 8 bytes:
 *   [0] axis_mask
 *   [1] mode: 0 = normal home, 1 = double-home span measurement
 *   [2] reserved 0 (the old direction code is gone: every axis searches up;
 *       an inverted motor is a DIR-pin polarity fact, PARAM/DIRPOL)
 *   [3..4] max_turns (u16 LE): search cap; 0 = firmware default
 *   [5..6] backoff_mm (u16 LE): distance below the stop; 0 = firmware default
 *   [7]    flags: bit 0 = record the SG_RESULT trace (monitor) during home
 * The legacy four-zero frame is mode 0 / no cap.  A node that only
 * implements the original frame ignores the new bytes. */
#define MC_HOME_MODE_NORMAL 0
#define MC_HOME_MODE_SPAN   1
#define MC_HOME_FLAG_MONITOR_SG  (1u << 0)
typedef struct {
    uint8_t  axis_mask;
    uint8_t  mode;
    uint16_t max_turns;
    uint16_t backoff_mm;
    uint8_t  flags;       /* MC_HOME_FLAG_* */
} mc_home_t;

/* Fallback minimum homing search cap in drum turns while no axis
 * calibration is known.  With a calibration the cap is derived from the
 * drum/microsteps by mc_home_min_turns(). */
#define MC_HOME_MIN_TURNS 35u

int mc_pack_home(uint8_t axis_mask, uint8_t buf[8]);
int mc_unpack_home(const uint8_t buf[8], int len, uint8_t *axis_mask);
int mc_pack_home_ex(const mc_home_t *h, uint8_t buf[8]);
int mc_unpack_home_ex(const uint8_t buf[8], int len, mc_home_t *h);

/* Double-home span report, type 1, node → master, exactly 8 bytes:
 *   [0] axis (0…3)  [1] status (0 = ok)  [2..3] turns × 100 (u16 LE)
 *   [4..7] accepted search travel in steps (i32 LE)
 * turns is the endstop-to-endstop excursion; one-way thread length is
 * turns × circumference / 2. */
#define MC_TYPE_SPAN_REPORT 1
typedef struct {
    uint8_t axis;
    uint8_t status;
    uint16_t turns_x100;
    int32_t  accept_steps;
} mc_span_report_t;

int mc_pack_span_report(const mc_span_report_t *r, uint8_t buf[8]);
int mc_unpack_span_report(const uint8_t buf[8], mc_span_report_t *r);

/* Parameter frame, type 6, field = board 0…29 or 127.  Payload byte 0 is the
 * sub-command; the rest is parameter-specific.  Byte 0 = 1 is POSMAP: one
 * position index (0…119, or MC_POS_UNASSIGNED) per local axis 0…3, then a
 * sequence byte and two reserved zero bytes:
 *   [0] 1  [1..4] position per axis  [5] seq  [6..7] 0
 * The Fly stores the map in RAM and accepts motion frames for those four
 * position fields only.  The master re-sends it after ASSIGN, after a mapping
 * change, and before a show. */
#define MC_TYPE_PARAM          6
#define MC_PARAM_POSMAP        1
#define MC_POS_UNASSIGNED      0xFF

typedef struct {
    uint8_t position[MC_AXES_PER_NODE];
    uint8_t seq;
} mc_posmap_t;

int mc_pack_param_posmap(const mc_posmap_t *m, uint8_t buf[8]);
int mc_unpack_param_posmap(const uint8_t buf[8], int len, mc_posmap_t *m);

/* Byte 0 = 2 is DRUM: per-axis drum circumference in 0.1 mm (0 = firmware
 * default) in one frame.  Bytes 1..6 are four 12-bit values, axis 0..3,
 * LSB-first (max 409.5 mm); byte 7 is reserved 0. */
#define MC_PARAM_DRUM          2
int mc_pack_param_drum(const uint16_t circumference_0p1mm[MC_AXES_PER_NODE],
                       uint8_t buf[8]);
int mc_unpack_param_drum(const uint8_t buf[8], int len,
                         uint16_t circumference_0p1mm[MC_AXES_PER_NODE]);

/* Byte 0 = 3 is DIRPOL: the per-axis DIR-pin polarity, the one place the
 * motor wiring direction lives:
 *   [0] 3  [1..4] 0 = normal, 1 = inverted per axis  [5] seq  [6..7] 0
 * The panel stores the polarity like every other per-axis wiring fact and
 * pushes it on assign/reconnect and before a play.  The node applies it at
 * the stepper boundary (FastAccelStepper setDirectionPin pin polarity).
 * Software has one coordinate system: top is 0, downward is positive.
 * The master re-sends it whenever the stored polarity changes. */
#define MC_PARAM_DIRPOL        3
#define MC_DIR_NORMAL          0
#define MC_DIR_INVERTED        1

typedef struct {
    uint8_t inverted[MC_AXES_PER_NODE];
    uint8_t seq;
} mc_dirpol_t;

int mc_pack_param_dirpol(const mc_dirpol_t *d, uint8_t buf[8]);
int mc_unpack_param_dirpol(const uint8_t buf[8], int len, mc_dirpol_t *d);

/* Byte 0 = 4 is SPAN_CLEAR: retire one axis's RAM span count — the
 * double-home measurement a thread exchange took off (NFR-MAINT-002):
 *   [0] 4  [1] axis 0…3  [2..7] reserved 0
 * The panel sends it after deleting that axis's stored count, then pushes
 * the no-range geometry behind it.  The node stops capping a home at the
 * retired count and holds the axis at no range until a new double home
 * (FR-MOT-017); it never picks a new search cap by itself. */
#define MC_PARAM_SPAN_CLEAR    4
int mc_pack_span_clear(uint8_t axis, uint8_t buf[8]);
int mc_unpack_span_clear(const uint8_t buf[8], int len, uint8_t *axis);

/* Version query and response, types 12 and 13. The request is eight zeros;
 * the response carries a semantic version and a 32-bit build id,
 * little-endian:
 *   [0] major  [1] minor  [2] patch  [3] flags  [4..7] build (u32)
 * flags bit 0 means a dirty working tree. */
/* Missing-frame report, node → master.  Field is the answering board 0…29;
 * payload is the 8-byte show_miss report. */
#define MC_TYPE_MISS         9

#define MC_TYPE_VERSION_REQ  12
#define MC_TYPE_VERSION_RSP  13
#define MC_VERSION_FLAG_DIRTY (1u << 0)

typedef struct {
    uint8_t  major;
    uint8_t  minor;
    uint8_t  patch;
    uint8_t  flags;
    uint32_t build;
} mc_version_t;

int mc_pack_version_req(uint8_t buf[8]);
int mc_pack_version_rsp(const mc_version_t *v, uint8_t buf[8]);
int mc_unpack_version_rsp(const uint8_t buf[8], mc_version_t *v);

/* Parse "MAJOR.MINOR.PATCH" into the version identity.  An optional leading
 * 'v' is accepted (a tag and the stamped SS_FW_VERSION differ only there).
 * Each component is decimal 0…255 with no leading zero; exactly three
 * components are required.  flags and build are set to 0.  Returns 0 on
 * success, -1 on any malformed input (including a null pointer). */
int mc_version_parse(const char *text, mc_version_t *v);

/* Stamp the build identity onto a version. Parse "MAJOR.MINOR.PATCH" as
 * mc_version_parse() does; a malformed or null text stamps 0.0.0. `flags` is
 * MC_VERSION_FLAG_DIRTY when `dirty` is non-zero, and `build` is stored
 * unchanged. Returns 0 on success and -1 when `v` is null. */
int mc_version_stamp(const char *text, uint32_t build, int dirty,
                     mc_version_t *v);

/* Health / temperature frame, type 14, exactly 8 bytes, little-endian:
 *   [0] mcu_temp_c (s8) [1] otpw_mask low nibble | ot_mask high nibble
 *   [2] diag_mask low nibble | diag_suspect_mask high nibble
 *   [3] ntc_t0_c (s8) [4] ntc_bed_c (s8)
 *   [5] valid_mask [6] seq [7] homed_mask (bits 0…3)
 * The frame is periodic telemetry, not the fault path. */
#define MC_TYPE_HEALTH 14

#define MC_HEALTH_VALID_MCU        (1u << 0)
#define MC_HEALTH_VALID_NTC_T0     (1u << 1)
#define MC_HEALTH_VALID_NTC_BED    (1u << 2)
#define MC_HEALTH_VALID_DRV_STATUS (1u << 3)

#define MC_HEALTH_DRIVERS 4

typedef struct {
    int8_t  mcu_temp_c;
    uint8_t otpw_mask;    /* bits 0…3, driver pre-warning */
    uint8_t ot_mask;      /* bits 0…3, driver shutdown */
    uint8_t diag_mask;    /* bits 0…3, 1 = DIAG asserted */
    int8_t  ntc_t0_c;
    int8_t  ntc_bed_c;
    uint8_t valid_mask;
    uint8_t seq;
    uint8_t homed_mask;   /* bits 0…3: axis has a valid home reference */
    uint8_t diag_suspect_mask; /* bits 0…3: DIAG held high while the driver
                                * registers read clean — jumper/wiring
                                * suspect, not a driver fault (todo/15) */
} mc_health_t;

int mc_pack_health(const mc_health_t *h, uint8_t buf[8]);
int mc_unpack_health(const uint8_t buf[8], mc_health_t *h);

/* Position update, node → master, 1 Hz.  PARAM (type 6) with a 4-bit
 * sub-command in the low nibble and four 15-bit **folded physical positions**
 * in 0.1 mm.  The node folds its payout at the bottom before sending, so 15
 * bits (0…3276.7 mm) covers the at most T+L_i+B ≈ 2.03 m of one travel; the
 * unfolded doubled-drive payout (~3.9 m) would not fit.  The bit layout is a
 * 64-bit struct: sub 4, then axes 0…3 at 15 bits each, LSB-first.
 * 0x7FFF means the axis has no home reference. */
#define MC_PARAM_POSITION 5
#define MC_POSITION_BITS_UNHOMED 0x7FFFu

typedef struct {
    /* The storage unit is uint64_t deliberately: the fields are 4+15·4 = 64
     * bits.  With a uint16_t or uint32_t unit the compiler starts a new unit
     * (sizeof 10 or 12 B); only uint64_t packs the frame into 8 B.  The
     * values are 15-bit; a read is one 64-bit load/mask, once per frame. */
    uint64_t sub : 4;
    uint64_t axis0 : 15;
    uint64_t axis1 : 15;
    uint64_t axis2 : 15;
    uint64_t axis3 : 15;
} mc_position_bits_t;

int mc_pack_position_bits(const mc_position_bits_t *p, uint8_t buf[8]);
int mc_unpack_position_bits(const uint8_t buf[8], mc_position_bits_t *p);

/* Global machine geometry, master → node, PARAM sub-commands 6 and 7:
 *   [0] 6  [1..2] T  [3..4] L_min  [5..6] B  [7] 0     (0.1 mm)
 *   [0] 7  + four 15-bit L_i (same 64-bit struct as the position frame)
 * L_i is this motor's usable stroke, turns × C / 2 − T − B.  The animation
 * uses 0…L_min; every motor must satisfy L_i >= L_min + B. */
#define MC_PARAM_GEOMETRY 6
#define MC_PARAM_GEOMETRY_L 7

typedef struct {
    uint16_t top_margin_0p1mm;
    uint16_t l_min_0p1mm;
    uint16_t bottom_margin_0p1mm;
    uint16_t l_axis_0p1mm[MC_AXES_PER_NODE];
} mc_geometry_t;

int mc_pack_geometry(const mc_geometry_t *g, uint8_t buf[8]);
int mc_unpack_geometry(const uint8_t buf[8], int len, mc_geometry_t *g);

/* Take extent, master → node, PARAM sub-command 8:
 *   [0] 8  [1..4] take max in µm (u32 LE)  [5] seq  [6..7] 0
 * The panel reports the largest position the loaded take reaches, in
 * authored wire-scale micrometres (show_hbp_position_range).  The node maps
 * the HBP with it (FR-MOT-017): a take that fits L_min plays its authored
 * millimetres; a larger take is scaled down, speeds included, so its maximum
 * lands on L_min.  0 means "not reported"; the node then keeps the legacy
 * nominal-2000 mm mapping. */
#define MC_PARAM_TAKE 8
int mc_pack_param_take(uint32_t take_max_um, uint8_t seq, uint8_t buf[8]);
int mc_unpack_param_take(const uint8_t buf[8], int len, uint32_t *take_max_um,
                         uint8_t *seq);
/* Panel motion configuration frames, master → node, PARAM sub-commands
 * 9..12.  They travel beside DRUM: DRUM carries the circumference per axis,
 * these carry the linear envelope and the installation homing/jog facts.
 * A node that has no frame keeps its documented fallbacks. */
#define MC_PARAM_MOTION 9
typedef struct {
    uint16_t a_max_0p01m_s2;   /* acceleration, 0.01 m/s² */
    uint16_t v_max_mm_s;       /* configured linear speed cap */
    uint16_t max_steps_s;      /* measured motor-class step-rate cap */
    uint8_t seq;
} mc_motion_param_t;
int mc_pack_param_motion(const mc_motion_param_t *m, uint8_t buf[8]);
int mc_unpack_param_motion(const uint8_t buf[8], int len,
                           mc_motion_param_t *m);

#define MC_PARAM_HOME_A 10
typedef struct {
    uint16_t pre_down_mm;
    uint16_t crawl_mm;
    uint16_t crawl_speed_0p1mm_s;
    uint8_t seq;
} mc_home_a_t;
int mc_pack_param_home_a(const mc_home_a_t *h, uint8_t buf[8]);
int mc_unpack_param_home_a(const uint8_t buf[8], int len, mc_home_a_t *h);

#define MC_PARAM_HOME_B 11
typedef struct {
    uint16_t post_down_mm;     /* settle distance after the stop */
    uint16_t pos0_mm;          /* distance of pos 0 below the endstop */
    uint8_t seq;
} mc_home_b_t;
int mc_pack_param_home_b(const mc_home_b_t *h, uint8_t buf[8]);
int mc_unpack_param_home_b(const uint8_t buf[8], int len, mc_home_b_t *h);

#define MC_PARAM_JOG 12
typedef struct {
    uint16_t jog_margin_mm;
    uint16_t jog_distance_mm;
    uint16_t jog_speed_mm_s;
    uint16_t move_to_duration_ms;
} mc_jog_param_t;
int mc_pack_param_jog(const mc_jog_param_t *j, uint8_t buf[8]);
int mc_unpack_param_jog(const uint8_t buf[8], int len, mc_jog_param_t *j);

/* HBP value (µm; 0 = 0 mm, 2,000,000 = the 2000 mm wire full scale) mapped
 * into the physical position from the endstop: T + HBP · L_min / 2000 mm. */
int32_t mc_hbp_to_physical_um(int32_t hbp_um, uint16_t top_margin_0p1mm,
                               uint16_t l_min_0p1mm);

/* Apply the same mapping to a type-0 cubic segment: p0 is offset by T and
 * p0/v0/a0/j are scaled by L_min / 2000 mm. */
void mc_hbp_segment_to_physical(mc_segment_t *seg, uint16_t top_margin_0p1mm,
                                uint16_t l_min_0p1mm);

/* Map a type-0 segment through the reported take extent (FR-MOT-017,
 * todo/41): a take whose maximum is within L_min plays its authored
 * millimetres unchanged; a larger take is scaled down — p0/v0/a0/j with the
 * window length untouched — so its maximum lands on L_min.  One scale serves
 * the whole take. */
void mc_take_segment_to_physical(mc_segment_t *seg, uint16_t l_min_0p1mm,
                                 uint32_t take_max_um);

/* Commanded step position → unfolded top-origin payout in 0.1 mm.
 * Top is 0 and downward is positive, in micrometres and in step counts.
 * A count above the top pays out 0.  Un-homed is the caller's sentinel;
 * a missing steps/mm returns MC_POSITION_UNHOMED. */
#define MC_POSITION_UNHOMED 0xFFFFu
uint16_t mc_position_payout_0p1mm(int32_t current_steps,
                                  int32_t steps_per_mm_q16);

/* Position from the endstop in 0.1 mm for the doubled drive.  Per-motor
 * geometry: top margin T, usable stroke L, bottom margin B.  The payout runs
 * 0 (endstop) → T (usable top) → T+L (usable bottom) → T+L+B (bottom stop) and
 * folds; the returned position is the folded payout minus T, so it runs
 * -T … L+B … -T. */
#define MC_POSITION_POS_UNHOMED INT32_MIN
int32_t mc_position_from_endstop_0p1mm(uint16_t payout_0p1mm,
                                       uint16_t top_margin_0p1mm,
                                       uint16_t span_0p1mm,
                                       uint16_t bottom_margin_0p1mm);

/* Folded physical position (0 = endstop, T+L+B at the bottom) for the 15-bit
 * position frame; MC_POSITION_BITS_UNHOMED when the payout is un-homed. */
uint16_t mc_folded_position_0p1mm(uint16_t payout_0p1mm,
                                  uint16_t top_margin_0p1mm,
                                  uint16_t span_0p1mm,
                                  uint16_t bottom_margin_0p1mm);

/* DISC and ASSIGN carry the 6-byte Katapult/Klipper UUID followed by two
 * zero bytes; ASK is eight zero bytes.  The UUID is derived from the 8-byte
 * QSPI flash id with fasthash64 (Fly_Micro4_addressing.md §1). */
#define MC_UUID_LEN   6
#define MC_UUID_SEED  0xA16231A7u

uint64_t mc_fasthash64(const uint8_t *buf, uint32_t len, uint64_t seed);
int mc_uuid_from_flash_id(const uint8_t flash_id[8], uint8_t uuid[MC_UUID_LEN]);
int mc_uuid_equal(const uint8_t a[MC_UUID_LEN], const uint8_t b[MC_UUID_LEN]);

int mc_pack_uuid(const uint8_t uuid[MC_UUID_LEN], uint8_t buf[8]);
int mc_unpack_uuid(const uint8_t buf[8], uint8_t uuid[MC_UUID_LEN]);
void mc_pack_ask(uint8_t buf[8]);

/* ASSIGN acceptance: store field (board 0…29) only when the first six
 * payload bytes are this board's own UUID and the last two are zero.
 * *board_id is -1 while unidentified. */
int mc_assign_board(int *board_id, int field, const uint8_t payload[8],
                    const uint8_t own_uuid[MC_UUID_LEN]);

/* Katapult enter request (katapult_whitepaper.md §6.2).  The application
 * checks the signature and both pointer alignments before writing the
 * request word.  Returns 1 when the write and reset are protected, 0 otherwise. */
#define MC_CANBOOT_SIG_OFFSET 9u
#define MC_CANBOOT_SIGNATURE 0x21746f6f426e6143ULL  /* "CanBoot!" */

/* Katapult's admin SET_NODEID carries one byte.  The data pair is
 * (node << 1) + 0x100, so node 372 cannot be encoded.  Node 116 gives
 * 0x1E8/0x1E9; both are invalid show identifiers
 * (Fly_Micro4_addressing.md §2, katapult_whitepaper.md §6.3). */
#define MC_KATAPULT_NODE_BYTE 116u
/* A fleet needs one node byte per board so several boards can sit in Katapult
 * at once.  Boards 0..29 use 96..125 -> data IDs 0x1C0..0x1FB, all reserved
 * type 7 (mc_id_valid rejects them). */
#define MC_KATAPULT_NODE_BYTE_BASE 96u
/* Board id -> node byte, or -1 when the board has no fleet byte (id outside
 * 0..29). */
int mc_katapult_node_byte_for_board(int board_id);
uint32_t mc_katapult_data_id(uint8_t node);
#define MC_CANBOOT_REQUEST   0x5984E3FA6CA1589BULL

int mc_katapult_request_ok(uint64_t signature, int signature_aligned,
                           int slot_aligned);

/* The CanBoot signature is nine bytes before the bootloader reset vector
 * (katapult_whitepaper.md §6.2).  Host-tested so the byte offset cannot
 * regress to nine words. */
uintptr_t mc_katapult_signature_address(uint32_t reset_vector);

/* ------------------------------------------------------------------ */
/*  Bus budget (§5 B1–B5/B7, whitepaper §3.3, §4.6, Appendix A)        */
/* ------------------------------------------------------------------ */

int32_t mc_bus_frame_cost_bits(void);   /* 130                     */
int32_t mc_bus_frame_time_us(void);     /* 130 µs at 1 Mbit/s      */
int64_t mc_bus_ceiling_frames_s(void);  /* ≈ 7 700 frames/s        */

/* Motion frames/s = round(120·1000/(N·Δt)); -1 on bad N or Δt. */
int64_t mc_bus_motion_frames_s(int n, int dt_ms);

/* Bus load in whole percent from a frames/s count:
 * percent = round(frames × 130 / 10 000). */
int mc_bus_load_percent_frames(int64_t frames_s);

/* Motion-only load for the six §3.3 cases (52/47/35/39/35/26). */
int mc_bus_load_percent(int n, int dt_ms);

/* Load with 50 Hz sync + 30×1 Hz status + 30×1 Hz health (whitepaper §4.6:
 * 53/49/36/40/37/27).  The show miss report adds ~1.3 % once implemented. */
int mc_bus_load_percent_with_overhead(int n, int dt_ms);

/* The pattern checker budget (B4). */
int mc_bus_budget_percent(void);

/* Time a frame count occupies on the bus, in µs (B5). */
int64_t mc_bus_frames_time_us(int64_t frames);

/* Window plan check (B6): start 15–20 ms before T and finish by T+Δt. */
int mc_window_plan_ok(int64_t start_us, int64_t finish_us, int64_t T_us,
                      int64_t dt_us);

/* Cadence change (B8): reject while a segment is in flight or away from a
 * pattern boundary; update *cur_n / *cur_dt_ms on success. */
int mc_cadence_change(int n, int dt_ms, int segment_in_flight,
                      int at_boundary, int *cur_n, int *cur_dt_ms);

/* Convert a distance in micrometres to whole steps under a Q16 steps-per-mm
 * calibration: steps = um · q16 / (1000 · 65536), rounded.  The single source
 * of truth for distance→steps; move-to and jog share it so the two cannot
 * drift apart.  (The jog path once re-implemented this inline and dropped the
 * /1000, inflating every jog — and the 5 mm precaution margin — by 1000×, which
 * made every UP jog be rejected as "already at the top stop".) */
int64_t mc_um_to_steps_q16(int64_t um, int32_t steps_per_mm_q16);

/* Absolute move from a homed coordinate.  target_um and the step count
 * are the same coordinate: top is 0, downward is positive.  Returns the
 * signed step delta from the current stepper position. */
int32_t mc_move_to_delta_steps(int32_t current_steps, int32_t target_um,
                               int32_t steps_per_mm_q16);

/* The same delta with the stroke hold (FR-MOT-017): when span_steps > 0 the
 * target magnitude is held at the stored range before the conversion, in
 * step space, so a manual move-to past the stroke is held at the stroke and
 * not faulted.  span_steps <= 0 means "no range": the move runs as
 * requested under supervision. */
int32_t mc_move_to_delta_steps_span(int32_t current_steps, int32_t target_um,
                                    int32_t steps_per_mm_q16,
                                    int32_t span_steps);

/* Rest-to-rest transition of `delta_steps` in `duration_ms`.  For a
 * triangular profile the peak speed is 2·d/T and acceleration 4·d/T².
 * Returns 0 on success. */
int mc_transition_speed_accel(int32_t delta_steps, uint32_t duration_ms,
                              uint32_t *speed_hz, uint32_t *accel_hz2);

/* ------------------------------------------------------------------ */
/*  Playback polynomial (whitepaper §4.7; TDD §6)                      */
/* ------------------------------------------------------------------ */

#define MC_AXIS_COUNT 4

enum {
    MC_AXIS_IDLE = 0,
    MC_AXIS_PLAYING = 1,
    MC_AXIS_HOLD = 2
};

#define MC_FAULT_TYPE   (1u << 0)
#define MC_FAULT_RANGE  (1u << 1)
#define MC_FAULT_ACCEL  (1u << 2)
#define MC_FAULT_JOIN   (1u << 3)
#define MC_FAULT_CHUNK  (1u << 4)

/* Submit one complete segment for one axis. tseg_us is the segment length.
 * Returns 0 when accepted, -1 when rejected (type, range, thread, join).
 * An accepted segment does not consult the previous message. */
int mc_trajectory_push(int axis_id, int type, int64_t t_start_us,
                       int64_t tseg_us, const mc_segment_t *seg);

/* Evaluate the active segment at a timeline tick. Returns micrometres,
 * -1 while the axis has no accepted segment. */
int32_t mc_eval(int axis_id, int64_t t_us);

/* Axis state and the last held position (for join and fault tests). */
int mc_axis_state(int axis_id);
int mc_axis_fault_flags(int axis_id);
int32_t mc_axis_held_um(int axis_id);

/* Clear all axis state and step accumulators. */
void mc_core_reset(void);

/* ------------------------------------------------------------------ */
/*  Fly-side transition: closing position/velocity deltas (todo/18)    */
/* ------------------------------------------------------------------ */

/* Policy: an animation may start from any position, and two concatenated
 * animations may meet with a position and/or speed delta.  The Fly closes
 * such a delta in a fixed time — not faster, not slower — unless the
 * physical limits demand longer.  A cubic (constant-jerk) profile carries
 * (p_from, v_from) to (p_to, v_to) inside the join tolerance.  The
 * profile may overshoot the target when the boundary speeds demand it;
 * overshoot stays inside the travel and inside the limits below.
 *
 * The transition is internal to the Fly and never crosses the bus, so it
 * is planned in full-precision micrometre arithmetic — the 8-byte wire
 * codes cannot carry it: one jerk code (1 m/s³) moves a 4 s profile by
 * more than 10 m of position.
 *
 * Widths: every stored quantity fits int32 (position ≤ 2·10⁶ µm, speed
 * ≤ 1.31·10⁶ µm/s, the policy limits below, duration ≤ 60 s).  int64
 * appears only where the house already uses it: the show clock and the
 * staged scratch of the Horner evaluation (µm·µs products exceed 2³¹ —
 * the same trick seg_eval_um uses). */
#define MC_TRANSITION_D_US        4000000   /* 4 s tracking policy   */
#define MC_TRANSITION_D_MAX_US    30000000  /* stretch ceiling: 30 s */
/* Fallback linear limits used only while no panel/drum limit is known. */
#define MC_TRANSITION_V_MAX_UM_S  300000    /* 300 mm/s fallback      */
#define MC_TRANSITION_A_MAX_UM_S2 1500000   /* +1.5 m/s² fallback     */

/* Polynomial profile in the normalised-time basis: with s = τ/d ∈ [0, 1],
 *   p(τ) = p0 + c1·s + c2·s² + c3·s³ + c4·s⁴ + c5·s⁵   [µm].
 * The transition planner sets c4 = c5 = 0 (cubic); the correction planner
 * uses the quintic so acceleration is continuous at both ends.
 * Normalising at plan time keeps the evaluation error below 3 µm for any
 * duration and keeps every coefficient inside int32. */
typedef struct {
    int32_t p0_um;    /* start position, µm            */
    int32_t v0_ums;   /* start speed, µm/s             */
    int32_t c1_um;    /* basis coefficients, µm        */
    int32_t c2_um;
    int32_t c3_um;
    int32_t c4_um;
    int32_t c5_um;
    int32_t d_us;     /* duration, µs                  */
} mc_transition_t;

/* Plan (p_from_um, v_from_ums) -> (p_to_um, v_to_ums) over exactly d_us.
 * Returns 0 and fills *out when the profile's ends land inside the join
 * tolerance (±1 position code, ±40 µm/s) and its interior stays inside
 * the travel; -1 otherwise (the caller stretches d_us — see
 * mc_transition_duration). */
int mc_transition_plan(int32_t p_from_um, int32_t v_from_ums,
                       int32_t p_to_um, int32_t v_to_ums,
                       int32_t d_us, mc_transition_t *out);

/* Pure evaluation of a planned profile; τ clamped to [0, d_us].
 * Returns µm / µm/s, -1 on a null profile or τ < 0. */
int32_t mc_transition_eval_um(const mc_transition_t *tr, int32_t tau_us);
int32_t mc_transition_speed_um_s(const mc_transition_t *tr, int32_t tau_us);

/* Acceleration of the planned profile at τ, µm/s²: the basis
 * differentiated twice, a(τ) = (2·c2 + 6·c3·s)·10⁶/d², s = τ/d.  Linear
 * in τ, so its extremes are the ends — the duration check reads exactly
 * these two points.  -1 on a null profile or τ < 0. */
int32_t mc_transition_accel_um_s2(const mc_transition_t *tr, int32_t tau_us);

/* Policy duration, in closed form: the Hermite basis bounds the profile
 * by |a(τ)| ≤ 6|Δp|/T² + (4|v₀|+2|v₁|)/T (acceleration is linear in τ:
 * its extremes are the ends) and |v(τ)| ≤ max(|v₀|,|v₁|) + 1.5|Δp|/T
 * (the basis coefficients satisfy |c₀|+|c₁| ≤ 1).  Inverting both bounds
 * gives the shortest T that clears the limits by construction — exact at
 * rest, conservative otherwise — so D = max(MC_TRANSITION_D_US, T_a,
 * T_v), capped at MC_TRANSITION_D_MAX_US, and mc_transition_plan plus an
 * exact limit check (ends, speed vertex, position roots) verify the one
 * candidate.  No search, no sampling.  Returns 0 with *d_us, or -1 when
 * the profile cannot be kept inside the travel (the caller falls back to
 * a stopped MOVE_TO pre-position). */
int mc_transition_duration(int32_t p_from_um, int32_t v_from_ums,
                           int32_t p_to_um, int32_t v_to_ums,
                           int32_t *d_us);

/* The axis end a joining frame is checked against — the same pair
 * mc_trajectory_push uses: PLAYING -> the active segment's planned end
 * (position and speed codes; the animation end a frame joins against — a
 * running correction rides on top of the segment and is not part of the
 * join; a running transition reports its own end); HOLD -> the held
 * position at rest; IDLE -> *known = 0 (the physical position is unknown
 * until the wiring seeds it with mc_axis_seed).  Returns 0, -1 for a bad
 * axis id. */
int mc_axis_end(int axis_id, int32_t *p_code, int32_t *v_code,
                int *known);

/* Seed an IDLE axis with its known physical position (wiring: after
 * homing, or from the driver's step counter).  The axis becomes HOLD at
 * rest and its faults clear.  Returns -1 when the axis is not IDLE or
 * the position is outside the travel. */
int mc_axis_seed(int axis_id, int32_t p_um);

/* Close the delta between the axis end and (p_to_um, v_to_ums): plan at
 * the policy duration and run the transition profile from t_start_us.
 * This is the join-repair path — a frame that does not join the axis end
 * starts a transition instead of raising MC_FAULT_JOIN; MC_FAULT_JOIN
 * clears, other faults stay.  The window segment pushed at T joins the
 * transition's end; a window pushed before the transition lands is
 * rejected (-1) rather than accepted over it.
 *
 *   PLAYING, profile finished -> transition from the planned end;
 *   PLAYING, segment in flight -> -2 (a mid-window gap is corruption,
 *       not a boundary; the fault path stays);
 *   HOLD    -> transition from the held position at rest;
 *   IDLE    -> -1 (position unknown; seed first).
 *
 * Returns 0 with *d_us_out set to the planned duration. */
int mc_transition_push(int axis_id, int64_t t_start_us,
                       int32_t p_to_um, int32_t v_to_ums,
                       int32_t *d_us_out);

/* ------------------------------------------------------------------ */
/*  Fly-side correction: the tracking loop                             */
/* ------------------------------------------------------------------ */

/* The correction is the whitepaper's start reference: the axis keeps
 * playing the animation, and a profile in delta space carries the axis's
 * position/speed delta onto the animation — position = animation +
 * correction, the correction landing at zero.  The delta is reduced with
 * the policy duration — not faster, not slower — unless the physical
 * limits demand longer.  Unlike a transition, the correction never
 * replaces the animation: the frame that found the delta plays, and the
 * following windows chain against the animation end as usual.
 *
 * Delta space has no absolute-position bounds: the correction is internal
 * to the fly, and the chunk path clamps the composite into the stored band
 * (FR-MOT-017) — the endstop guarantee lives there, not here. */

/* Plan the correction profile (dp_um, dv_ums) -> (0, 0) over exactly
 * d_us (zero initial acceleration).  Returns 0, -1 on a bad input. */
int mc_correction_plan(int32_t dp_um, int32_t dv_ums, int32_t d_us,
                       mc_transition_t *out);

/* Quintic correction profile: (dp, dv, da) -> (0, 0, 0) over exactly d_us.
 * Matching the acceleration delta da makes the composite acceleration
 * continuous when a correction starts or is re-referenced; the end has zero
 * position, speed and acceleration so landing on the animation has no
 * acceleration step.  Returns 0, -1 on a bad input. */
int mc_correction_plan_ex(int32_t dp_um, int32_t dv_ums, int32_t da_ums2,
                          int32_t d_us, mc_transition_t *out);

/* Policy duration for the correction: D = max(MC_TRANSITION_D_US, T_a,
 * T_v), capped at MC_TRANSITION_D_MAX_US, using the axis's derived limits.
 * Returns 0 with *d_us, or -1 when no duration inside the ceiling keeps the
 * profile inside the limits. */
int mc_correction_duration(int32_t dp_um, int32_t dv_ums, int32_t *d_us);
int mc_correction_duration_ex(int32_t dp_um, int32_t dv_ums,
                              int32_t da_ums2, int32_t *d_us);

/* Start (or re-reference) the axis's correction: plan at the policy
 * duration from the current delta (dp, dv, da) — axis minus animation —
 * and run it from t_start_us.  The extended form matches acceleration so a
 * re-reference does not jump it; the plain form uses da = 0.  PLAYING or
 * HOLD -> 0 with *d_us_out; IDLE -> -1 (position unknown; seed first). */
int mc_correction_start(int axis_id, int64_t t_start_us, int32_t dp_um,
                        int32_t dv_ums, int32_t *d_us_out);
int mc_correction_start_ex(int axis_id, int64_t t_start_us, int32_t dp_um,
                           int32_t dv_ums, int32_t da_ums2,
                           int32_t *d_us_out);

/* Retire the correction (stop, reset, fault, fresh seed): the axis keeps
 * its segment/hold state; mc_eval returns the animation alone. */
void mc_correction_stop(int axis_id);

/* The axis speed at t_us in µm/s: the active segment's speed plus the
 * running correction's.  PLAYING -> 0; HOLD -> 0 at rest; IDLE -> -1. */
int mc_axis_speed_um_s(int axis_id, int64_t t_us, int32_t *v_ums);

/* The axis acceleration at t_us in µm/s²: the active segment's acceleration
 * plus the running correction's.  PLAYING -> 0; HOLD -> 0; IDLE -> -1. */
int mc_axis_accel_um_s2(int axis_id, int64_t t_us, int32_t *a_ums2);

/* The show path's push: identical checks to mc_trajectory_push — type,
 * range, acceleration floor, the step-remainder rule — except the join.
 * The caller (the node) owns the join: it measures the frame against the
 * animation end and starts or re-references a correction for a delta it
 * cannot ignore.  A range or acceleration violation faults the axis as
 * usual. */
int mc_trajectory_push_managed(int axis_id, int type, int64_t t_start_us,
                               int64_t tseg_us, const mc_segment_t *seg);

/* ------------------------------------------------------------------ */
/*  Steps and chunks (whitepaper §4.7, §5.3, §5.4; TDD §7)             */
/* ------------------------------------------------------------------ */

/* Q16.16 steps/mm for the fallback 40 mm diameter drum, 200 steps/rev at
 * 1/16 microstepping (25.4648 steps/mm). One payout revolution moves the
 * load by the drum circumference (mechanical_analysis.md, Doubled drive). */
#define MC_STEPS_PER_MM_Q16 1668861
int32_t mc_steps_per_mm_q16(void);

/* Motion-limit inputs and their derivation (all per axis):
 *   steps/rev = 200 × microsteps
 *   steps/mm  = steps/rev / (circumference_0p1mm / 10)
 *   max speed = min(configured v_max, physical step-rate cap × linear step)
 *   max accel = configured a_max
 *   max stroke = 2000 mm × steps/mm (load travel; one payout turn = C)
 * The inputs are the installation facts: drum, microsteps, the measured
 * motor-class step ceiling, and the panel's chosen linear envelope.  The
 * constants below are explicit fallbacks only until the panel supplies a
 * value. */
#define MC_DEFAULT_MICROSTEPS 16
#define MC_DEFAULT_MAX_STEPS_S 51800   /* 0.7 × measured 74 kstep/s NEMA-17 */
#define MC_DEFAULT_V_MAX_UM_S 300000
#define MC_DEFAULT_A_MAX_UM_S2 1500000
#define MC_AUTHORING_STROKE_UM 2000000
typedef struct {
    int32_t steps_per_mm_q16;
    int32_t max_speed_um_s;      /* effective linear speed cap          */
    int32_t max_accel_um_s2;     /* configured linear acceleration cap  */
    int32_t max_speed_steps_s;   /* effective step-rate cap, steps/s    */
    int32_t max_accel_steps_s2;  /* acceleration in steps/s²            */
    int32_t max_stroke_steps;    /* 2000 mm of load travel in steps     */
    int32_t physical_speed_um_s; /* step-rate cap converted with the drum */
} mc_axis_motion_t;

/* Pure derivation from the installation facts.  circumference 0 or
 * out-of-range falls back to the default drum/steps-mm explicitly; a zero
 * microsteps / max_steps / v_max / a_max takes the documented fallback. */
int mc_derive_axis_motion(uint16_t circumference_0p1mm, uint16_t microsteps,
                          uint32_t max_steps_s, int32_t v_max_um_s,
                          int32_t a_max_um_s2, mc_axis_motion_t *out);

/* Same derivation from an already-known Q16 steps/mm calibration (the
 * movement planners hold per-axis facts in that form). */
int mc_derive_motion_from_q16(int32_t steps_per_mm_q16, uint32_t max_steps_s,
                              int32_t v_max_um_s, int32_t a_max_um_s2,
                              mc_axis_motion_t *out);

/* Apply the drum-derived calibration and limits for one axis in one call:
 * a new drum value cannot leave the old speed/acceleration/stroke limits
 * behind.  steps/mm and the three limits move together. */
int mc_set_axis_motion(int axis, uint16_t circumference_0p1mm,
                       uint16_t microsteps, uint32_t max_steps_s,
                       int32_t v_max_um_s, int32_t a_max_um_s2);
/* Update only the linear/step-rate envelope, keeping the axis's drum
 * calibration.  A panel MOTION frame uses this beside DRUM. */
int mc_set_axis_motion_limits(int axis, uint32_t max_steps_s,
                              int32_t v_max_um_s, int32_t a_max_um_s2);
int mc_axis_motion(int axis, mc_axis_motion_t *out);
uint16_t mc_axis_microsteps(int axis);

/* Per-axis calibration: Q16.16 microsteps per millimetre from the drum
 * circumference and microstepping.  The default is MC_STEPS_PER_MM_Q16.
 * mc_core_reset() keeps the calibration.  Range guards against a bad config
 * (roughly a 10 mm … 100 mm drum at 1/16 … 1/32). */
#define MC_STEPS_PER_MM_Q16_MIN 100000      /*   1.53 steps/mm */
#define MC_STEPS_PER_MM_Q16_MAX 20000000    /* 305.2  steps/mm */
int mc_set_axis_steps_per_mm_q16(int axis, int32_t q16);
int32_t mc_axis_steps_per_mm_q16(int axis);

/* The stored playable span in um (0 = unknown).  Micrometres and step
 * counts are the same coordinate: top is 0, downward is positive.
 * mc_um_to_steps_axis / mc_steps_to_um_axis convert units only.
 * A chunk target outside [floor_um, span_um] is held at the band edge
 * (FR-MOT-017): the commanded position stays inside the stored range,
 * the stream keeps running and no MC_FAULT_RANGE is raised. */
int mc_set_axis_span_um(int axis, int32_t um);
int32_t mc_axis_span_um(int axis);
int mc_set_axis_floor_um(int axis, int32_t um);
int32_t mc_axis_floor_um(int axis);

/* Use the per-axis value when it is positive, otherwise the firmware default
 * MC_STEPS_PER_MM_Q16. Pure; the caller has already read the axis value. */
int32_t mc_steps_per_mm_or_default_q16(int32_t axis_q16);

/* Stop deceleration cap for a lost master/frame, in steps/s².  Derived
 * from the axis's configured max acceleration and its drum calibration. */
#define MC_STOP_DECEL_UM_S2 MC_DEFAULT_A_MAX_UM_S2
int32_t mc_stop_decel_steps_s2(int axis);

/* Convert a drum circumference (0.1 mm) to Q16.16 steps/mm at 200 steps/rev
 * and an explicit microstep count (0 uses the fallback).  0 circumference
 * returns the fallback default; an out-of-range circumference returns 0 so
 * the caller can fall back. */
int32_t mc_steps_per_mm_q16_from_drum(uint16_t circumference_0p1mm,
                                      uint16_t microsteps);
int32_t mc_steps_per_mm_q16_from_circumference_0p1mm(
    uint16_t circumference_0p1mm);

/* Worst-case homing search cap in drum turns: unwind + wind of the full
 * 6 m worst-case travel (mechanical_analysis.md §4), derived from the
 * axis calibration and microsteps.  q16 <= 0 or microsteps 0 falls back to
 * the documented baseline MC_HOME_MIN_TURNS. */
uint16_t mc_home_min_turns(int32_t steps_per_mm_q16, uint16_t microsteps);

/* Round a micrometre position to the nearest whole step. */
int32_t mc_um_to_steps(int32_t um);

/* Convert whole steps back to micrometres (inverse of mc_um_to_steps). */
int32_t mc_steps_to_um(int32_t steps);

/* Axis-calibrated variants used by the playback path. */
int32_t mc_um_to_steps_axis(int axis, int32_t um);
int32_t mc_steps_to_um_axis(int axis, int32_t steps);

/* Compute one timed chunk ending at t_us. The tick count is
 * chunk_us × 16. Returns 0 on success, -1 when the chunk is outside the
 * FasTimed limits or a per-axis delta exceeds MC_MAX_STEPS_PER_CHUNK. */
int mc_step_chunk(int16_t steps[4], uint16_t *ticks, int64_t t_us,
                  int32_t chunk_us);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_CORE_H */
