#pragma once

#include <stdint.h>

#include "fly_bsp.h"

// Pure decision logic for the StallGuard homing search. No Arduino, no
// FastAccelStepper: the firmware feeds it the commanded travel, the latched
// DIAG edge and the timers; the host tests drive it directly.
//
// There is deliberately no `isRunning()` input. FastAccelStepper can report
// not-running for a just-queued move, and treating that as "the move ended"
// put the firmware into FaultWait while the finite move kept running. The
// search is bounded by commanded travel instead: reach the cap, or stop
// making progress at all.
//
// DIAG is blanked through the acceleration ramp and the deceleration tail of
// the finite move. After that the *first* usable DIAG edge is the stop: there
// is no hold, duty count or majority test. The per-full-step torque ripple
// pulses DIAG every ~8 ms at 2000 µstep/s, so a sustained-low test can never
// be met.
//
// With a pre-down (cfg.pre_down_steps > 0, the normal configuration) the axis
// measures a bounded, known-free up-run, retracts to its start and only then
// runs the Search from there. Both the band and the confirming window use only the
// armed constant-speed part: the acceleration ramp and the deceleration/
// slow-speed tail pulse DIAG and collapse SG on their own (measured 0..8 in
// the Measure's decel tail), so they are blanked for the trip and kept out of
// the band. The Search prefix the Measure traversed is the confirming window:
// a DIAG in it is a false trip that lowers SGTHRS and restarts the Search from
// the same start, so the first measurement is checked against a real search
// and the Search never accelerates into a stop that may be at the start
// position.

namespace homing_core {

enum class Action : uint8_t {
    Continue,
    Accept,        // stop and record home
    RaiseCurrent,  // stop, raise the current and retry
    FaultTravel,   // commanded travel reached the cap
    FaultTimeout,  // search took too long
    FaultNoProgress,  // commanded travel stopped advancing before the cap
};

struct Params {
    int32_t max_travel_steps;
    uint32_t timeout_ms;
    uint32_t accel_blank_ms;   // blank DIAG through the acceleration ramp
    uint32_t progress_timeout_ms;
    int32_t settle_steps;      // ignore DIAG until this commanded travel
    int32_t decel_zone_steps;  // ignore DIAG here; the finite move is ending
};

struct State {
    uint32_t last_progress_ms;
    int32_t last_traveled;
};

// Reset the timers at the start of one search (or one current-retry).
void reset(State* state, uint32_t now_ms);

// Evaluate the search once. `elapsed_ms` is now_ms minus the search start;
// `traveled` is the commanded travel from the start; `diag` is true for a
// latched DIAG rising edge (or a DIAG abort of the SG read).
Action evaluate(const Params& params, State* state, uint32_t now_ms,
            uint32_t elapsed_ms, int32_t traveled, bool diag,
            uint16_t current_ma, uint16_t run_ma);

// R2 ordering: the SG ring rolls, the SGTHRS decision runs, and a successful
// write clears the DIAG latch BEFORE the latch is sampled; a pre-write edge is
// never passed to evaluate. An edge arriving during the following sg_read
// (sg_aborted) still counts. `latched_after_write` is the latch read after
// roll + decision + write.
bool diagForEval(bool latched_after_write, bool sg_aborted);

// Pick SGTHRS from the free-running SG_RESULT mean measured over the whole
// search. The DIAG/software threshold is 2*SGTHRS, placed at half
// the free mean: the sampled free dips stay above it (20 ms rows give minima
// 160/170/58 against means 228/183/100; the 8 ms ripple phase moves the sampled
// minimum, the mean is stable), while the stop falls below. 0 means the mean is
// unusable.
uint8_t adaptive_sgthrs_free_mean(uint16_t free_mean);

// One min-based adjust of the SGTHRS register. The DIAG level is 2*SGTHRS in
// SG_RESULT units; drop it by band/8 (band = sg_max - sg_min, accumulated), but
// never above the measured minimum, floored at 0. A narrow band therefore
// settles just below the minimum; a deeper measured dip pulls it below. The
// step is at least 1 so the loop always makes progress. Returns the new
// SGTHRS (>=1).
uint8_t adjust_sgthrs(uint8_t sgthrs_cur, bool sg_seen, int16_t sg_min,
                      int16_t sg_max);

// The production stall decision: DIAG asserts when SG_RESULT <= 2*SGTHRS.
// This is the same comparator the firmware drives through the TMC2209
// SGTHRS register; tests and replay feeds use it instead of restating the
// doubling in the test.
bool sg_trip(uint16_t sg, uint8_t sgthrs);

// ---------------------------------------------------------------------------
// SG ring: 100 buckets of 10 ms. The constants are sized from the spool
// table in doc/todo.md §0.1: a 10 ms bucket moves 0.1875 mm on the c30 spool
// and 0.50 mm on the c80 target spool, while one full step (8 ms) moves
// 0.15 mm and 0.40 mm. A bucket cannot smooth the 8 ms full-step ripple;
// the SGTHRS deadband does that.
constexpr uint32_t kBucketMs = 10;
constexpr uint8_t kRingBuckets = 100;
constexpr int32_t kSgthrsDeadband = 4;
static_assert(kBucketMs * kRingBuckets == 1000,
              "the SG ring must span one second");

// One SG_RESULT sample per kSgSampleMs of search, measured with millis wrap.
// The hw takes the latch once per poll and starts a read only when this is
// true; a slow poll therefore samples once, never in a burst.
constexpr uint32_t kSgSampleMs = 20;
bool sg_sample_due(uint32_t now_ms, uint32_t last_sample_ms);

struct SgRing {
    uint16_t buckets[kRingBuckets];
    uint32_t sum;
    uint16_t count;
    uint32_t bucket_start_ms;
    uint8_t head;      // next bucket to write
    uint8_t completed; // saturates at kRingBuckets
    bool started;      // false until the first sample
};

void sg_ring_reset(SgRing* ring);

// Record one successful SG_RESULT read into the open bucket. Do not call on a
// failed read or a DIAG abort.
void sg_ring_sample(SgRing* ring, uint16_t sg, uint32_t now_ms);

// Close every bucket whose 10 ms window has ended. Returns the number stored.
// An empty bucket copies the previous average once a bucket exists.
uint8_t sg_ring_roll(SgRing* ring, uint32_t now_ms);

// False until 100 buckets are complete. Then returns the oldest completed
// bucket: (head - kRingBuckets) mod kRingBuckets. It never returns the open
// bucket.
bool sg_ring_delayed(const SgRing& ring, uint16_t* sg);

enum class SgthrsAction : uint8_t {
    Hold,
    Write,
};

struct SgthrsDecision {
    SgthrsAction action;
    uint8_t candidate;
};

// One decision per roll. Hold while the free mean is unusable or the candidate
// moves the SGTHRS byte by 4 or less. The candidate is derived from the free
// SG measured while running; there is no fixed floor (the correct value
// depends on the motor and spool and must not be hard-coded).
SgthrsDecision sgthrs_decision(uint8_t written, uint16_t delayed_sg);

// Apply one roll's decision through the BSP. On Write, issue one verified
// stall-guard write and store the candidate in *written. The DIAG latch is
// left intact: the BSP has no pin level, so a discarded stop edge (held high)
// would never be seen again. Returns true only when a threshold was written.
bool write_sgthrs(const fly_bsp::Ops& ops, uint8_t axis, uint16_t delayed_sg,
                  uint8_t* written);

// Adaptive SGTHRS write backoff. A failed verification is usually an IFCNT
// read failure (the write has no reply and may have landed), so retrying on
// every 10 ms roll hammers the shared UART. Allow at most one attempt per
// kSgthrsRetryMs.
constexpr uint32_t kSgthrsRetryMs = 1000;

struct SgWriteGate {
    uint32_t next_try_ms = 0;
};

bool sg_write_allowed(const SgWriteGate& gate, uint32_t now_ms);
void sg_write_record(SgWriteGate* gate, bool ok, uint32_t now_ms);

// Commanded travel of a trapezoidal FastAccelStepper move at `elapsed_ms`.
// Used instead of getCurrentPosition() in the search loop: that read drains the
// Pico PIO RX FIFO and can stall against the stepper task. The result is
// clamped to `cap`; the finite move itself is the hard bound.
int32_t travelAt(uint32_t elapsed_ms, uint32_t speed_hz, uint32_t accel_hz2,
                 int32_t cap);

// Constant-speed window of a trapezoidal move: past the acceleration ramp,
// before the deceleration tail. SG samples only inside this window feed
// free-band statistics (ramp/decel dips are move artifacts, not a stall).
bool bandOpen(uint32_t elapsed_ms, int32_t traveled, uint32_t speed_hz,
              uint32_t accel_hz2, int32_t cap);

// ---------------------------------------------------------------------------
// Homing geometry derived in steps. Pure: the caller resolves the per-axis
// steps/mm (Q16.16) so this module needs no motion_core dependency.

// Slow back-down after a stop: crawl this far in kCrawlMs, then the
// remainder of the backoff at normal speed. The dwell before it is kStopDwellMs.
constexpr int32_t  kCrawlMm = 10;
constexpr uint32_t kStopDwellMs = 1000;   // hold at the stop before back-down
constexpr uint32_t kCrawlMs = 9000;       // crawl duration for the slow move
constexpr int32_t kPreDownMm = 50;
constexpr int32_t kBackoffMm = 60;
constexpr int32_t kSettleMm = 40;
constexpr uint32_t kSettleBlankMs = 20;

int32_t steps_for_mm(int32_t mm, int32_t steps_per_mm_q16);

// -1 derives the default distance; 0 disables the pre-down; >0 is used as is.
int32_t derive_pre_down_steps(int32_t configured_steps, int32_t q16);
// -1 derives the default crawl distance (10 mm); 0 disables; >0 is used as is.
int32_t derive_crawl_steps(int32_t configured_steps, int32_t q16);
// 0 or -1 derive the default backoff; >0 is used as is.
int32_t derive_backoff_steps(int32_t configured_steps, int32_t q16);
// -1 derives the default settle distance; >=0 is used as is.
int32_t derive_settle_steps(int32_t configured_steps, int32_t q16);
// DIAG blanking after the threshold write, at the search speed.
int32_t settle_blank_steps(uint32_t speed_hz);

// The Measure must stop short of the endstop even when the ball starts on it.
// The pre-down puts the Measure start `pre_down_steps` below that start, so a
// full-length Measure (5333 steps on the current rig) climbs back to the stop
// and leaves the stop inside the confirming Search prefix; the Search then
// treats the real stop as a false trip and lowers until AdjustLimit. Keep a
// 5 mm mechanical clearance below the stop, converted with the axis steps/mm
// (5333 -> 4800 on the 30 mm spool, 106.67 steps/mm; 5333 -> 5013 on a
// 64 steps/mm spool): the Measure then ends 5 mm below the stop and the Search
// sees the stop past its known-free prefix. The clearance is in millimetres
// because it is mechanical; the step count follows the spool. 0 disables the
// Measure (no pre-down or no steps/mm).
constexpr int32_t kMeasureMarginMm = 5;
int32_t derive_measure_steps(int32_t pre_down_steps, int32_t q16);

/* No stored turn count: the search may have to cross a doubled stroke that
 * fills the room. The ceiling is 3 m one-way, so the end-to-end run is
 * N = 2 × 3 m / C turns and the cap is N × 200 × microsteps. steps/mm is
 * thread millimetres (one revolution pays out C), so that cap is
 * steps_for_mm(2 × 3000, q16). 0 asks for this; a positive value is kept. */
constexpr int32_t kCeilingStrokeMm = 3000;
int32_t derive_max_travel_steps(int32_t configured_steps, int32_t q16);

// Per-axis measured endstop-to-endstop span, in spool rotations. 0 means the
// default cap applies. A plain store so the host can test the bounds.
constexpr uint8_t kMaxAxes = 4;

struct SpanStore {
    uint16_t turns[kMaxAxes] = {};
};

bool set_span_turns(SpanStore* store, uint8_t axis, uint16_t turns);
uint16_t span_turns(const SpanStore* store, uint8_t axis);

// Bench/UI search configuration. Pure data with the bench defaults; the
// firmware owns the mutable instance. Derivation into a PhaseConfig happens at
// start time (see the geometry helpers above).
struct Config {
    uint16_t start_ma = 300;      // lowest current with a usable top SG signal
    uint16_t step_ma = 25;        // escalation step on an immediate assert
    uint8_t  sgthrs = 90;         // bootstrap stall threshold
    uint32_t speed_hz = 2000;
    uint32_t accel_hz2 = 2000;
    uint16_t microsteps = 16;
    int32_t  max_travel_steps = 0;  // 0 derives the 3 m ceiling cap
    int32_t  backoff_steps = 0;   // 0 derives 60 mm from the calibration
    /* The double-home span measurement's second home searches down toward
     * the lower stop; every normal home searches toward the top.  A phase
     * choice, not a wiring fact.  Position increases downward. */
    bool     search_down = false;
    int32_t crawl_steps = -1;   // slow back-down start: 10 mm in kCrawlMs
    int32_t  pre_down_steps = -1; // -1 derives 50 mm; 0 disables
    /* Pre-down direction: false = away from the search stop (normal home),
     * true = along the search (reverse span home from the top). */
    bool     pre_down_along_search = false;
    int32_t  settle_steps = -1;   // -1 derives 40 mm; 0 disables
    /* Panel-supplied millimetre overrides (v6 motion config).  -1 keeps the
     * step defaults above; these are converted with each axis's steps/mm. */
    int32_t  pre_down_mm = -1;
    int32_t  backoff_mm = -1;
    int32_t  crawl_mm = -1;
    int32_t  settle_mm = -1;
    uint32_t crawl_speed_0p1mm_s = 0;  // 0 = default kCrawlMs
    uint32_t settle_ms = kStopDwellMs;  // hold at the stop before retract
    uint32_t timeout_ms = 180000; // search timeout
    bool     use_span_cap = true; // false uses max_travel_steps verbatim
    /* Span-measurement fast moves; conservative because the ball is caught
     * at the bottom turnaround. The larger spool has the larger load torque
     * (T = F × r) and the smaller detent margin, so it is the first to lose
     * steps at a given acceleration. */
    uint16_t fast_speed_mm_s = 300;
    uint16_t fast_accel_mm_s2 = 500;
};

// ---------------------------------------------------------------------------
// Phase sequencing (pure). The wiring feeds observations in and applies the
// returned effects through the BSP; no phase decision lives in the wiring.

// Search phases. FaultWait / CancelWait only wait for the axis to stop before
// restoring the normal current and chopper mode; the mode write is only legal
// with the axis stopped.
enum class Phase : uint8_t {
    Idle,
    PreDown,
    Measure,   // bounded short search in the precaution (no-endstop) region
    Adjust,    // back down + lower SGTHRS after a false trip
    Retract,   // back down to the Measure start after a clean Measure
    Search,
    RaiseWait,
    StopWait,
    Crawl,     // slow back-down: first 10 mm in kCrawlMs
    Backoff,
    FaultWait,
    CancelWait,
    Fault,
};

enum class FaultReason : uint8_t {
    None = 0,
    SearchStart,         // starting the search move failed
    PreDownStart,        // starting the pre-down move failed
    TravelLimit,         // commanded travel reached the cap before a stop
    Timeout,             // search took too long
    NoProgress,          // commanded travel stopped advancing before the cap
    CurrentRaise,        // raising the current for the retry failed
    SearchRestart,       // restarting the search failed
    MeasureStart,        // starting the bounded measurement move failed
    AdjustBackoff,       // starting the adjust back-down move failed
    AdjustLimit,         // false trips persisted after max_adjust lowers
    RetractStart,        // starting the back-down after a clean Measure failed
    BackoffStart,        // starting the backoff move failed
    CrawlStart,          // starting the slow crawl back-down failed
    RestoreAfterHome,    // restoring normal operation before backoff failed
    RestoreFailed,       // restoring normal operation kept failing
    CancelRestoreFailed, // restoring normal operation kept failing on cancel
    DriverFault,         // driver fault bits set
    Mode,                // StealthChop select failed            (startSearch)
    Current,             // homing current write failed          (startSearch)
    StallGuardThreshold, // SGTHRS write failed                  (startSearch)
    Tcoolthrs,           // TCOOLTHRS write failed               (startSearch)
};

constexpr uint32_t kRestoreGiveUpMs = 5000;

struct PhaseConfig {
    /* true: the search runs down (the span measurement's reverse home);
     * false: the normal home searches toward the top.  Wiring direction
     * lives in the DIR-pin polarity, never as a software sign here.
     * Position increases downward. */
    bool search_down = false;
    uint32_t speed_hz = 2000;
    uint32_t accel_hz2 = 2000;
    uint16_t microsteps = 16;
    int32_t max_travel_steps = 0;  // 0 until derive_max_travel_steps fills it
    uint32_t timeout_ms = 180000;
    uint32_t settle_ms = kStopDwellMs;  // hold at the stop before restore + backoff
    uint16_t step_ma = 25;       // current escalation step on RaiseCurrent
    uint16_t run_ma = 0;         // normal run current; escalation clamp
    int32_t pre_down_steps = 0;  // free path down before the search; 0 disables
    bool pre_down_along_search = false;  // pre-down in the search direction

    int32_t backoff_steps = 1;   // backoff below the stop after accept
    int32_t crawl_steps = -1;   // slow back-down start (steps); <= 0 disables


    uint32_t crawl_ms = kCrawlMs; // duration of the slow (crawl) back-down
    int32_t settle_steps = 0;    // ignore DIAG until this commanded travel
    bool use_span_cap = true;    // derive the cap/timeout from span_turns
    uint16_t span_turns = 0;     // measured endstop-to-endstop span; 0 = none
    uint8_t sgthrs = 90;         // bootstrap SGTHRS for the search
    // Band-calibrated homing: >0 runs a bounded Measure in the precaution (pre-down)
    // region, back down to its start (Retract) and only then run the endstop
    // Search. The Search prefix the Measure traversed is known free, so a DIAG
    // there is a false trip that lowers the level again. The trip level starts
    // at cfg.sgthrs and is lowered by adjust_pct % of the measured band width
    // per false trip.
    int32_t measure_steps = 0;   // bounded measurement run length; 0 disables
    uint16_t adjust_pct = 10;    // lower the trip by this % of band width
    uint8_t max_adjust = 5;      // give up (fault) after this many lowers
};

// Saved normal (non-homing) settings, restored after a search/fault/cancel.
struct RestoreState {
    bool saved = false;
    uint16_t run_ma = 0;
    uint16_t hold_ma = 0;
    uint8_t sgthrs = 0;
    uint32_t tcoolthrs = 0;
};

// Fill a restore record from the driver's normal settings and mark it saved.
// Pure: the caller reads the driver values, this function only maps them.
void fill_restore_state(uint16_t run_ma, uint16_t hold_ma, uint8_t sgthrs,
                        uint32_t tcoolthrs, RestoreState* out);

struct PhaseState {
    Phase phase = Phase::Idle;
    PhaseConfig cfg;
    uint32_t start_ms = 0;       // start of the current (re)search
    uint32_t stop_ms = 0;        // when the accepted stop settled
    bool stop_timed = false;
    uint32_t restore_start_ms = 0;
    int32_t search_cap = 0;      // finite-move travel cap
    uint32_t search_timeout_ms = 0;
    int32_t home_steps = 0;      // steps from home: 0 at stop, backoff after
    int32_t accept_position = 0; // commanded position read before zeroing
    uint16_t current_ma = 0;     // current homing current
    State core;                  // evaluate() timing state
    bool restore_pending = false;
    RestoreState restore;        // saved normal settings for restoreNormal

    // Band-calibrated homing state.
    uint16_t sgthrs_cur = 0;     // SGTHRS in use; 0 = cfg.sgthrs
    uint8_t adjust_count = 0;    // false trips handled so far
    bool sg_seen = false;        // band has at least one sample
    int16_t sg_min = 0;          // free-band minimum over the Measure run
    int16_t sg_max = 0;          // free-band maximum over the Measure run
    int32_t measure_travel = 0;  // commanded travel at the false trip
    bool measure_done = false;   // a bounded Measure completed cleanly
    bool adjust_to_search = false; // Adjust backs down, then re-runs Search
    int32_t confirm_steps = 0;     // Search prefix known free by a clean Measure
    bool window_cleared = false;   // one-shot DIAG latch clear when the window opens
};

// TMC retry loops (pure over the BSP). Retry counts match the firmware.
bool setStallGuardRetry(const fly_bsp::Ops& ops, uint8_t axis, uint8_t sgthrs);      // 3
bool setTcoolthrsRetry(const fly_bsp::Ops& ops, uint8_t axis, uint32_t value);      // 3
bool setCurrentsRetry(const fly_bsp::Ops& ops, uint8_t axis, uint16_t run_ma,
                      uint16_t hold_ma);                                            // 10
bool setSpreadCycleRetry(const fly_bsp::Ops& ops, uint8_t axis, bool enable);       // 3

// currents, stall guard, tcoolthrs, spread-cycle on. Clears `saved` only when
// every step succeeded. Nothing saved -> false, no BSP call.
bool restoreNormal(const fly_bsp::Ops& ops, uint8_t axis, RestoreState* state);

constexpr uint32_t kTcoolthrsOpen = 0xFFFFFu;

// Which one of the two stop calls a poll makes. An accept aborts the
// generator: a decelerating stop would carry the axis on into the stop. Every
// other stop is a decelerating stopMove.
enum class StepStop : uint8_t {
    None,   // no stop was requested this poll
    Stop,   // stepper_stop: a decelerating stopMove
    Abort,  // stepper_stop_now: stop the generator now, no deceleration
};

// The ordered effect list of one result. `stepPhase()` fills it and the
// caller issues it through `fly_bsp::Ops`. It is a value, not state: the
// decision of which call runs in which order lives here and nowhere else.
struct PhaseEffects {
    bool diag_take = false;       // consume the accepted edge
    bool diag_clear = false;      // drop the latch and the sticky bit
    bool raise_current = false;   // write current_ma before anything moves
    uint16_t current_ma = 0;
    StepStop stop = StepStop::None;
    bool set_position = false;    // rebase the commanded position, no move
    int32_t position = 0;
    bool enable = false;          // stepper_enable(enable_value)
    bool enable_value = false;
    bool start = false;           // one finite move
    uint32_t reconfig_speed_hz = 0;   // >0: stepper_configure(speed, accel) for this start
    uint32_t reconfig_accel_hz2 = 0; // with the reconfigure flag
    int32_t start_steps = 0;
    FaultReason start_fault = FaultReason::SearchStart;  // if start fails
};

struct PhaseResult {
    Phase phase = Phase::Idle;   // resulting phase
    PhaseEffects fx;             // ordered BSP effects to apply
    bool reset_ring = false;     // reset the SG ring + evaluate state
    bool restore_normal = false; // apply restore, then call restoreApplied()
    bool reconfigure = false;    // stepper_configure(speed_hz, accel_hz2)
    bool accepted = false;       // usable DIAG stop this poll
    int32_t accept_position = 0;
    bool homed = false;          // home reference valid (backoff done)
    int32_t home_steps = 0;
    bool faulted = false;
    FaultReason fault = FaultReason::None;
    bool cancelled = false;
};

// Issue one result's effects through the BSP in the order the list names:
// diag_take, the stop call, stepper_set_position, stepper_enable, the current
// raise, diag_clear, then the move. The returned reason is the one that failed:
// FaultReason::CurrentRaise when the current write is refused, otherwise the
// move's `start_fault`. FaultReason::None when every call was accepted. A null
// function pointer for a call the list names is skipped: a partial table must
// not be called through.
//
// The order and the choice of call are this module's, not the driver's. The
// firmware file that fills `Ops` performs one call per function pointer and
// makes no decision of its own (doc/todo/hostgate-12).
FaultReason applyEffects(const fly_bsp::Ops& ops, uint8_t axis,
                         const PhaseResult& result);

// Blanking / zone derivation previously in `params`.
Params makeParams(const PhaseState& state);

// Start one axis: configure, reset timers/state, then pre-down or search.
// Returns the effects for the first move; on a failed setup the wiring raises
// the fault. `pre_down`/`backoff`/`settle` are read from `cfg` (already
// derived in steps). `current_ma` is the homing current (run current).
PhaseResult startPhase(PhaseState* state, const PhaseConfig& cfg,
                       uint32_t now_ms, uint16_t current_ma,
                       const fly_bsp::Ops* ops = nullptr, uint8_t axis = 0);

// (Re)start the search move: derive the travel cap, reset timers, reset the
// evaluate state + ring flag. Order: spread-cycle off, currents, stall guard,
// TCOOLTHRS=0xFFFFF; a failure faults mode/current/sgthrs/tcoolthrs and does
// not call the later operations. `ops==nullptr` skips the register setup.
// After a clean Measure the first cfg.measure_steps of the search are set as
// the confirming window (state->confirm_steps); the cap is not reduced because
// the search starts at the Measure start, not at its end.
PhaseResult startSearch(PhaseState* state, uint32_t now_ms,
                        const fly_bsp::Ops* ops = nullptr, uint8_t axis = 0);

// One poll. `stepper_stopped` is read for the current phase; `diag` is the
// latched rising edge this poll (or a DIAG abort); `stepper_position` is the
// commanded travel at this poll, signed toward the stop, and becomes the
// accept position before any effect is applied; `driver_fault` is the
// driver-fault check;
// `restored` is unused here (see restoreApplied).
struct PhaseInput {
    uint32_t now_ms = 0;
    bool stepper_stopped = false;
    bool diag = false;
    // The live DIAG pin level (1 = asserted). Search and Measure treat a held
    // level as a stop once their usable window is open; the core gates it with
    // the same accel-blank/settle/decel rule as the edge, so a level seen
    // before the window or in the decel tail is discarded. The latch bite is
    // still `diag`; a level that stays high after the window-open clear
    // produces no new edge, which is why the live level is an input too.
    bool diag_level = false;
    int32_t stepper_position = 0;
    const fly_bsp::Ops* ops = nullptr;  // for startSearch inside stepPhase
    uint8_t axis = 0;
    uint16_t sg = 0;      // one SG_RESULT sample this poll (band measurement)
    bool sg_valid = false;
};
PhaseResult stepPhase(PhaseState* state, const PhaseInput& input);

// Applied by the wiring after a `restore_normal` effect ran; `restored_ok`
// is restoreNormal()'s result. Pure continuation of StopWait/FaultWait/
// CancelWait.
PhaseResult restoreApplied(PhaseState* state, bool restored_ok, uint32_t now_ms);

// Stop the search and restore; valid in any phase.
PhaseResult cancelPhase(PhaseState* state, uint32_t now_ms);

// Emergency escape: drop phase state without touching hardware.
void abortPhase(PhaseState* state);

// Raise a fault from the wiring (setup/register failure, driver fault).
PhaseResult raiseFault(PhaseState* state, FaultReason reason, uint32_t now_ms);

// `homing::State` mapping for the panel/CAN surface.
enum class PhaseReport : uint8_t { Idle, Search, Backoff, Fault };

bool phaseBusy(Phase phase);
bool phaseFaulted(Phase phase);
PhaseReport phaseReport(Phase phase);

const char* faultReasonString(FaultReason reason);

}  // namespace homing_core
