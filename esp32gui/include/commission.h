/*
 * commission — discovery, board-ID assignment, grid mapping and the
 * commissioning test run.
 *
 * Identity rules are in doc/Fly_Micro4_addressing.md. The master sends ASK
 * (type 11) every 5 s; unidentified boards answer DISC (type 8) with their
 * 6-byte Katapult/Klipper UUID; the master answers ASSIGN (type 10) with the board ID
 * in the 7-bit field and the UUID in the payload. The board never learns
 * a grid position.
 *
 * The home/up/down controls use type 5 (HOME) and type 4 (COMMAND). The
 * payload layout is the commissioning extension documented in
 * doc/esp32gui_whitepaper.md §9 and must stay in sync with the Fly-Micro4
 * firmware once that firmware implements it.
 *
 * Version query/response uses types 12/13 (motion_core.h). The master sends
 * VERSION_REQ to field 127; each board answers VERSION_RSP with its semantic
 * version and build id.
 */

#ifndef COMMISSION_H
#define COMMISSION_H

#include <stdbool.h>
#include <stdint.h>

#include "can_transport.h"
#include "config_store.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  SS_MOTOR_HOME = 0,
  SS_MOTOR_UP,
  SS_MOTOR_DOWN,
  SS_MOTOR_STOP
} ss_motor_action_t;

typedef struct {
  bool used;
  uint8_t uuid[SS_UUID_LEN];
  int board_id;  /* -1 until ASSIGN */
  bool advertised;
  bool status_seen;
  uint8_t state;
  uint8_t fault_flags;
  uint8_t following_error[4];
  uint8_t buffer_depth;
  uint8_t last_seq;
  uint32_t last_seen_ms;
  uint32_t last_status_ms;
  bool health_seen;
  uint32_t last_health_ms;
  int8_t mcu_temp_c;
  uint8_t otpw_mask;
  uint8_t ot_mask;
  uint8_t diag_mask;
  uint8_t diag_suspect_mask;  /* DIAG held high, registers clean (todo/15) */
  int8_t ntc_t0_c;
  int8_t ntc_bed_c;
  uint8_t health_valid;
  uint8_t health_seq;
  uint8_t homed_mask;   /* bits 0…3 */
  /* Panel-orchestrated HOME ALL progress. The node is never asked to home a
   * mask; the panel sends one axis at a time. */
  uint8_t axis_failed;  /* bits 0…3: last HOME ALL attempt failed */
  uint8_t axis_active;  /* 0xFF none, else the axis being homed */
  /* Bits 0…3: the panel sent DISENGAGE for this axis (driver de-energised,
   * stored zero retired).  A re-energising command — HOME, HOME x2, jog,
   * move-to or board PWR ON — clears the bit, so the MOTOR screen stops
   * showing the axis as free to turn by hand. */
  uint8_t disengaged_mask;
  bool version_seen;
  char sw_version[24];
  uint8_t version_flags;   /* bit 0 dirty */
  uint32_t current_build;  /* 0 = unknown */
  uint32_t last_version_ms;
  int assigned_positions;  /* count of grid positions for this board */
  /* Last double-home span measurement (type 1). */
  bool span_seen;
  uint8_t span_axis;
  uint8_t span_status;
  uint16_t span_turns_x100;
  int32_t span_accept_steps;
  uint32_t last_span_ms;
  /* Last PARAM/POSITION frame: folded physical position from the endstop,
   * 0.1 mm.  MC_POSITION_BITS_UNHOMED means no home reference. */
  bool position_seen;
  uint16_t position_folded_0p1mm[4];
  uint32_t last_position_ms;
  /* Last missing-frame report (4 × 10 windows). */
  uint16_t miss_mask[4];
  uint8_t miss_group;
  uint8_t miss_counter;
  uint32_t miss_reports;
} ss_node_t;

typedef struct {
  uint32_t discovered_boards;
  uint32_t assigned_boards;
  uint32_t discovered_steppers;
  uint32_t assigned_positions;
  uint32_t unassigned_steppers;
  uint32_t unassigned_positions;
  uint32_t capacity;
  uint32_t online_boards;
  uint32_t ask_count;
  uint32_t disc_count;
  uint32_t assign_count;
  uint32_t tx_errors;
  uint32_t miss_reports;
} ss_commission_stats_t;

/* Reset the registry and arm the first ASK. Does not start the transport. */
void commission_init(void);

/* CAN RX callback body: push to the monitor and update discovery/status. */
void commission_on_frame(const ss_can_frame_t *frame, void *ctx);

/* Main-loop service: send the 5 s ASK, persist newly assigned board IDs,
 * advance the test run. Call at >= 10 Hz. */
void commission_poll(void);

/* Re-copy the persisted (uuid -> board_id) map after a config save/reset
 * or a discovered-board edit. Call from the main loop, not the CAN callback. */
void commission_reload_config(void);

int commission_node_count(void);
bool commission_get_node(int index, ss_node_t *out);
const ss_commission_stats_t *commission_stats(void);
int commission_find_node(const uint8_t uuid[SS_UUID_LEN]);

/* Selection used by the Grid/Nodes/Motor screens. */
int commission_selected_index(void);
void commission_select(int index);

/* Commission one motor. UP/DOWN jog `distance_mm`; HOME uses the HOME frame;
 * STOP cancels motion on that axis. Returns false when the board is unknown,
 * unassigned, or the transport rejected the frame. */
bool commission_test_motor(const uint8_t uuid[SS_UUID_LEN], uint8_t axis,
                           ss_motor_action_t action, uint16_t distance_mm,
                           uint16_t speed_mm_s);

/* All-motors jog of one board (todo 43): every assigned axis in one COMMAND
 * frame.  Refused unless every used axis is homed and has a stored range and
 * the node is not homing/faulted/waiting for its driver (FR-MOT-017). */
bool commission_test_motor_all(const uint8_t uuid[SS_UUID_LEN], bool up,
                               uint16_t distance_mm, uint16_t speed_mm_s);
/* Stop every axis of one board (always available, even without a range). */
bool commission_test_motor_all_stop(const uint8_t uuid[SS_UUID_LEN]);

/* Home one axis with an explicit search cap (spool turns).  The panel sends
 * the stored span from the last double-home test so a full excursion cannot
 * hit the firmware's default cap.  0 keeps the firmware default. */
bool commission_home(const uint8_t uuid[SS_UUID_LEN], uint8_t axis,
                     uint16_t max_turns, uint16_t backoff_mm);

/* Move one axis to an absolute HBP position (mm from the homed top) over the
 * node's 2 s transition.  Used by the show player to bring the ball from the
 * current homed position to the pattern's first absolute position. */
bool commission_move_to(const uint8_t uuid[SS_UUID_LEN], uint8_t axis,
                        uint16_t target_mm);

/* Run the double-home span measurement on one axis.  The node homes in both
 * directions, stores the measured turns, moves to the bottom and answers with
 * a type-1 SPAN_REPORT. */
bool commission_measure_span(const uint8_t uuid[SS_UUID_LEN], uint8_t axis,
                             uint16_t max_turns);

/* Take one completed span report (from the CAN handler) exactly once. */
bool commission_take_span_report(int *board_id, uint8_t *axis,
                                 uint8_t *status, uint16_t *turns_x100);

/* Operational stop for every board (type 4, field 127). Not the hardwired
 * E-stop in FR-MOT-011. */
/* Ask every board for its software version (type 12, field 127). Results
 * arrive as type-13 responses and are kept in ss_node_t.sw_version. */
bool commission_query_versions(void);

/* Clear one board's version and send VERSION_REQ to that board ID only. */
bool commission_query_version(int board_id);

/* Send the persisted motor 0..3 -> grid position map to one board, or to
 * every assigned board.  The node stores it in RAM; the panel re-sends it
 * after ASSIGN, after a position change and before a show. */
bool commission_send_posmap(int board_id);

/* Grid positions for a board's local motors 0–3 (0xFF = unassigned). */
bool commission_positions_for_board(int board_id, uint8_t position[4]);
void commission_sync_posmaps(void);

/* Effective L_min in 0.1 mm: min(operator cap, shortest usable stroke over
 * all commissioned axes with a measured span).  0 when unknown.  This is
 * the value commission_send_geometry pushes and the SHOW screen displays. */
int32_t commission_effective_l_min_0p1mm(bool *cap_clamped);

/* Send the global geometry (T/L_min/B) and the four per-axis L_i to one
 * board or every assigned board.  The node applies it to the HBP mapping and
 * the folded position frame.  Call after a span report, a drum or geometry
 * change, and after an assign. */
bool commission_send_geometry(int board_id);
void commission_send_geometry_all(void);

/* Retire one axis's RAM span count on the node (PARAM/SPAN_CLEAR): the
 * thread exchange deleted the stored measurement.  The caller pushes the
 * no-range geometry behind this frame (FR-MOT-017, NFR-MAINT-002). */
bool commission_clear_span(int board_id, uint8_t axis);

/* De-energise one axis's motor (single-axis MOTOR_DISABLE, TMC2209 hold
 * current off) so the sphere can be turned by hand while aligning the grid;
 * the other axes of the board stay energised.  The axis is recorded as
 * disengaged until a re-energising command (HOME, HOME x2, jog, move-to,
 * board PWR ON) clears the record.  The caller retires the stored zero
 * behind the frame (span store, SPAN_CLEAR, no-range geometry): a
 * hand-turned axis has no range until a new HOME / HOME x2 (FR-MOT-017).
 * Returns false when the board is unknown, unassigned, or the transport
 * rejected the frame — the record is only set on a sent frame. */
bool commission_disengage_axis(const uint8_t uuid[SS_UUID_LEN], uint8_t axis);

/* Send the loaded take's extent (PARAM/TAKE: the largest authored position
 * the take reaches, wire-scale µm) to one board or every assigned board.
 * The node maps the HBP with it (FR-MOT-017, todo/41): a take that fits
 * L_min plays its authored millimetres; a larger take is scaled down, speeds
 * included, so its maximum lands on the stroke.  Call on load — the panel
 * does not refuse a too-large take any more. */
bool commission_send_take_extent(int board_id, uint32_t take_max_um);
void commission_send_take_extent_all(uint32_t take_max_um);

/* Panel-orchestrated HOME ALL: the panel sends one axis at a time to every
 * assigned board (mode 0 normal, 1 double-home span). The node never homes a
 * mask by itself. Call commission_home_all_poll() from the main loop. */
bool commission_home_all_start(uint8_t mode);
void commission_home_all_stop(void);
void commission_home_all_poll(void);
bool commission_home_all_active(void);
uint8_t commission_home_all_axis(void);
uint8_t commission_home_all_mode(void);

/* True when an online board reports a fault state or fault bits.  The show
 * task uses it to stop the run instead of continuing a pattern with a dead
 * ball. */
bool commission_any_fault(void);

/* True when every node that has reported a status is idle (no show motion).
 * Used to confirm an operational STOP; offline nodes are ignored. */
bool commission_all_stopped(void);

bool commission_stop_all(void);

/* Enable or disable the driver outputs.  board_id < 0 broadcasts to every
 * board (field 127); axis_mask 0 selects all four axes. */
bool commission_motor_power(bool enable, int board_id);

/* Commissioning cascade: requires every grid position to be assigned. Rows
 * run back to front; within a row the order is left->right, then right->left
 * on the next row. Each assigned sphere drops test_drop_mm slowly, then the
 * next one starts after test_step_delay_ms. This is not HBP3 playback. */
bool commission_test_run_start(void);
void commission_test_run_stop(void);
void commission_test_run_poll(void);
bool commission_test_run_active(void);
int commission_test_run_remaining(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMISSION_H */
