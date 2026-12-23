#pragma once

#include <stdint.h>

#include "fly_bsp.h"
#include "homing_core.h"
#include "homing_trace.h"

// StallGuard homing against the upper mechanical stop
// (doc/motion_streaming_whitepaper.md §5.7).
//
// The search uses the run current, StealthChop and a slow constant speed.
// DIAG is blanked through the acceleration ramp and the finite move's
// deceleration tail; after that the first usable DIAG edge is the stop (the
// per-full-step torque ripple pulses DIAG every ~8 ms at 2000 step/s, so no
// sustained-low hold is possible). The latched DIAG edge is the accept.
//
// The single homing path is band-calibrated. The axis first moves down the
// pre-down, runs a bounded Measure up over it less a 5 mm clearance converted
// with the axis steps/mm (5,333 -> 4,800 on the 30 mm spool; a full-length
// Measure would climb back to the stop when the ball starts there), retracts
// to the Measure start and only then runs the endstop Search from there. The
// Search prefix the Measure traversed is known free: a DIAG in it lowers
// SGTHRS and repeats the Search from the same start (max_adjust), so the first
// slow measurement is verified by the real search and the Search never
// accelerates into a stop that may be at the start.
//
// One SG_RESULT read per 20 ms fills the 1 s SG ring; the delayed mean adapts
// SGTHRS during the search. The bench parameters come from
// doc/bench/tmc2209/2026-11-15-M0-SC-300-16-01: 100 mA lifts, 30 mA slips,
// and on that rig negative steps raise while positive steps drive into the
// bottom stop.
//
// One axis is homed at a time. A CAN HOME mask is queued and homed
// sequentially. Homing owns the axis: do not command move/run/mode/current on
// it while busy(). A STOP cancels the search and restores the normal current.
//
// Everything here is policy over `fly_bsp::Ops`: no Arduino, no TMC driver, no
// `millis`, no `Serial`. The state is one struct the caller owns and hands in
// (`Controller`), so a host test resets it and the firmware loop does too.
// Every entry point takes the ops table; nothing here reaches for a hardware
// singleton.

namespace homing {

enum class State : uint8_t {
    Idle,
    Search,
    Backoff,
    Fault,
};

// Why start() refused a queue. Recorded on the controller so callers can say
// which gate fired instead of one lumped message.
enum class StartReject : uint8_t {
    None,
    Busy,        // a search is already running
    InvalidMask,  // empty mask or bits outside the drive count
    NotReady,
    Running,
};

// The bench/UI configuration is pure data; it lives in homing_core so the
// host tests can move and clamp it. The fixed SGTHRS = 90 bootstrap is
// calibrated on AX0 (c50, 300 mA, 2000 step/s): free lift SG 212-256, top stop
// 48-166 with dips to 0. Tune only from a logged `home` SG min/max.
using Config = homing_core::Config;

/* Step sign toward the upper stop, per drive, measured on the bench:
 * AX0 = -1, AX1 = +1, AX2 = +1.  AX3 follows AX0's wiring until measured. */
constexpr int8_t kAxisUpSign[fly_bsp::kAxisCount] = {-1, +1, +1, -1};

// One progress/log line per kLogIntervalMs of search.
constexpr uint32_t kLogIntervalMs = 500;

// Position-stamped SG_RESULT trace of the last search. One sample per
// successful 20 ms SG read (~50/s). 10,000 entries cover 200 s, longer than
// the 176 s AX0 span at 2,000 step/s; beyond that the ring keeps the newest.
// 10,000 x 8 B = 80,000 B, leaving ~146 KiB of the 256 KiB app RAM for
// stack/heap (doc/memory_map.md §6).
constexpr uint32_t kSgLogSize = 10000;

// The whole homing policy: phase machine, per-axis bookkeeping, SG ring,
// SGTHRS gate and trace. `log_storage` is caller-owned so the 80 kB trace can
// live wherever the caller puts it.
struct Controller {
    Config defaults;          // bench/UI defaults, editable by the caller
    Config config;            // the config of the home in flight
    homing_core::SpanStore spans;
    homing_core::PhaseState phase;

    /* Configured step sign toward the upper stop per axis (kAxisUpSign by
     * default). A HOME frame carrying an explicit direction makes the node
     * remember it, so later position reports and MOVE_TO use it too. */
    int8_t axis_up_sign[fly_bsp::kAxisCount];
    uint8_t up_sign_override = 0;
    uint8_t pending_mask = 0;
    StartReject start_reject = StartReject::None;
    uint8_t start_reject_axis = 0xFF;  // axis that failed the readiness gate
    uint8_t axis = 0xFF;
    uint8_t homed_mask = 0;
    const char* reason = "";

    // SG ring and the SGTHRS write decision (Search only).
    homing_core::SgRing ring;
    homing_core::SgWriteGate sg_write_gate;
    uint8_t written_sgthrs = 90;

    // SG statistics of the home in flight.
    uint32_t next_log_ms = 0;
    uint32_t last_sg_ms = 0;
    uint16_t sg_value = 0;
    // Band-window samples only (ramp/decel blanked, sg != 0), the same
    // window homing_core::makeParams gates the trip with.
    uint32_t sg_band_samples = 0;
    // Band-window minimum/maximum (see bandOpen): the calibration-relevant
    // SG range, excluding ramp/decel dips that pollute raw sg_min/sg_max.
    uint16_t sg_band_min = 0;
    uint16_t sg_band_max = 0;
    uint16_t sg_min = 0;
    uint16_t sg_max = 0;
    uint32_t sg_reads = 0;
    uint32_t sg_fails = 0;
    uint32_t detect_ms = 0;
    int32_t detect_travel = 0;
    bool detected = false;

    // Set by the caller: the log sink and its room test, the normal
    // (non-homing) TMC settings of one axis and the axis steps/mm. Null means
    // "not available": no log line, and the search restores to the config it
    // started from instead of to the driver's live values.
    void (*log_line)(const char* text, void* ctx);
    void* log_ctx = nullptr;
    bool (*log_room)(void* ctx);
    char log_pending[4][256];  // critical lines held until TX has room
    uint8_t log_pending_head = 0;
    uint8_t log_pending_count = 0;
    // The driver's normal settings for `axis` (run/hold current, SGTHRS,
    // TCOOLTHRS). Filled into the restore state at the start of a home.
    bool (*driver_config)(void* ctx, uint8_t axis,
                          homing_core::RestoreState* out);
    // Q16.16 steps per millimetre of `axis`, 0 when unknown.
    int32_t (*steps_per_mm_q16)(void* ctx, uint8_t axis);

    // The trace over caller-owned storage: capacity plus read access.
    // homing_trace::Ring is not copyable, so the controller carries its
    // capacity and index here and init() binds them to log_storage.
    uint32_t log_capacity = 0;
    uint32_t log_total = 0;
    uint32_t log_head = 0;
    homing_trace::Entry* log_storage = nullptr;
};

// Reset a controller to its power-on state. `defaults` is the bench default
// config; `log_storage` must hold kSgLogSize entries and outlive the call. The
// trace ring is bound to that storage here.
void init(Controller& c, const Config& defaults,
          homing_trace::Entry* log_storage);

const Config& defaults(const Controller& c);

/* Derived default geometry in steps for this axis: r = 50 mm pre-down and
 * b = 60 mm backoff unless the Config overrides them. The double-home check
 * requires b > r. */
int32_t defaultPreDownSteps(const Controller& c, uint8_t axis);
int32_t defaultBackoffSteps(const Controller& c, uint8_t axis);

/* Per-axis measured endstop-to-endstop span in spool rotations. 0 uses the
 * default cap. The homing cap and timeout are derived from it. */
bool setSpanTurns(Controller& c, uint8_t axis, uint16_t turns);
uint16_t spanTurns(const Controller& c, uint8_t axis);

// Queue mask (bit 0 = axis 0). Returns false if busy, the mask is empty, or an
// axis is not ready/running. `override` may be null.
bool start(Controller& c, const fly_bsp::Ops& bsp, uint8_t axis_mask,
           const Config* override_config = nullptr);

// The gate that refused the last start() call (StartReject::None on success).
// `startRejectAxis` is the axis that failed readiness, or 0xFF when no single
// axis did (busy / invalid mask).
StartReject startReject(const Controller& c);
uint8_t startRejectAxis(const Controller& c);

// Drive the state machine. Call from the main loop after the TMC poll.
void poll(Controller& c, const fly_bsp::Ops& bsp, uint32_t now_ms);

// Stop the search and restore the normal current/mode. Safe when idle.
void cancel(Controller& c, const fly_bsp::Ops& bsp);

// Emergency/reinit escape: abandon the search/restore state without touching
// the TMC.  The caller reinitializes the driver and disables the axes.  The
// home reference is invalidated.
void abort(Controller& c);

bool busy(const Controller& c);
bool faulted(const Controller& c);

// Bit n is set when axis n has a valid home reference (top position).
uint8_t homedMask(const Controller& c);
// Drop the home reference for the axes in mask (bit per axis) without touching
// the drivers. A DIAG hit outside homing uses this: the assertion is not proof
// that the axis reached the top, so the axis must be homed again.
void invalidate(Controller& c, uint8_t axis_mask);
State state(const Controller& c);
uint8_t activeAxis(const Controller& c);

// Steps from accept-zero to where the axis rests once backed off:
// -up_sign * backoff_steps (negative when up_sign = +1, i.e. the axis
// backed down from an upper stop).
int32_t homePositionSteps(const Controller& c);

// Step sign toward the top for this axis (+1/-1), including the per-home
// override stored on the controller.
int8_t upSign(const Controller& c, uint8_t axis);

/* Remember a configured step sign toward the top for one axis (+1/-1).
 * Axes never set keep kAxisUpSign. */
void set_axis_up_sign(Controller& c, uint8_t axis, int8_t sign);

// Commanded position at the last accepted stop, read before the position is
// zeroed. The double-home measurement uses the second home's value as N: the
// first home zeroed the stop, so the position at the next stop is the full
// excursion. 0 before the first home.
int32_t lastAcceptPositionSteps(const Controller& c);

// One human-readable state line, no trailing newline. Returns the length, or 0
// when `cap` is too small (`out[0]` is then '\0').
uint32_t format_state(const Controller& c, char* out, uint32_t cap);

// The SG trace: one CSV row per entry plus the header/footer counts.
void logClear(Controller& c);
// Samples ever written by the home in flight (the ring keeps the newest
// kSgLogSize of them).
uint32_t logSamples(const Controller& c);
// Entries readable now.
uint32_t logKept(const Controller& c);
uint32_t formatLogRow(const Controller& c, uint32_t index, char* out,
                      uint32_t cap);

}  // namespace homing