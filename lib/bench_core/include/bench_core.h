#pragma once

#include <stdint.h>

#include "homing_core.h"

// Bench-console line parser. Pure: no Serial, no GPIO, no boot ROM. The
// hardware executor performs the parsed command.

namespace bench_core {

constexpr uint8_t kAxisCount = 4;
constexpr uint8_t kMaxArgs = 12;
constexpr uint16_t kLineLength = 96;

enum class Cmd : uint8_t {
    Help,
    Status,
    Pos,
    Read,
    Stats,
    Cur,
    Sg,
    Mode,
    Tcool,
    Micro,
    Chop,
    Pwm,
    SendDelay,
    Monitor,
    TimeUart,
    Sample,
    Line,
    Idle,
    Raw,
    Span,
    Home,
    Accel,
    Cosine,
    Move,
    Run,
    Stop,
    Enable,
    Bootsel,
    Quiet,
    Reinit,
    Selftest,
    Scan,
    Bbprobe,
    Diag,
};

struct AxisArg {
    bool all;
    uint8_t axis;
};

struct CurArg {
    uint8_t axis;
    uint16_t run_ma;
    uint16_t hold_ma;
};

struct SgArg {
    uint8_t axis;
    bool off;
    uint8_t value;
};

struct ModeArg {
    uint8_t axis;
    bool spread;
};

struct TcoolArg {
    uint8_t axis;
    uint32_t value;
};

struct MicroArg {
    uint8_t axis;
    uint16_t microsteps;
    bool intpol;
};

struct AxisHexArg {
    uint8_t axis;
    uint32_t value;
};

struct SendDelayArg {
    uint8_t axis;
    uint8_t delay;
};

struct MonitorArg {
    uint8_t axis;
    uint32_t seconds;
    uint32_t interval_ms;
};

struct TimeUartArg {
    uint8_t axis;
    uint16_t n;
};

struct SampleArg {
    bool query;
    uint32_t cycles;
};

struct LineArg {
    uint32_t us;
};

struct IdleArg {
    bool query;
    uint32_t bits;
};

struct RawArg {
    uint8_t axis;
    uint8_t reg;
    bool write;
    uint32_t value;
};

struct SpanArg {
    bool list;
    bool run;      // "span run <axis> <turns>" starts the double-home measurement
    uint8_t axis;
    uint16_t turns;
};

struct HomeArg {
    enum class Sub : uint8_t { Start, Stop, Status, Log, LogClear };
    Sub sub;
    uint8_t axis;
    bool set_start_ma;
    uint16_t start_ma;
    bool set_speed;
    uint32_t speed_hz;
    bool set_sgthrs;
    uint8_t sgthrs;
    bool set_accel;
    uint32_t accel_hz2;
    bool set_settle;
    uint32_t settle_ms;
    bool set_sign;
    int8_t up_sign;
    bool set_geometry;
    int32_t backoff_steps;
    int32_t pre_down_steps;
    int32_t settle_steps;
    bool set_cap;              // optional hard travel cap (search_cap)
    int32_t max_travel_steps;
};

// Apply only the fields the `home` command actually set onto `base`. Pure:
// the executor sets microsteps from the driver and calls homing::start.
homing_core::Config home_config(const HomeArg& arg,
                                const homing_core::Config& base);

struct AccelArg {
    uint8_t axis;
    uint32_t steps_s2;
};

struct CosineArg {
    enum class Sub : uint8_t { Start, Stop, Status };
    Sub sub;
    uint8_t axis;
    uint32_t amp_mm;
    uint32_t period_ms;
    uint32_t circ_mm;
    bool set_sign;
    int8_t up_sign;
    bool set_cycles;
    uint32_t cycles;
};

struct MoveArg {
    uint8_t axis;
    int32_t steps;
    uint32_t hz;
};

struct RunArg {
    uint8_t axis;
    uint32_t hz;
    bool forward;
};

struct StopArg {
    bool all;
    uint8_t axis;
};

struct EnableArg {
    uint8_t axis;
    bool enable;
};

struct QuietArg {
    bool set;
    bool value;
};

struct BbprobeArg {
    bool all;
    uint8_t address;
};

union Body {
    AxisArg axis;
    CurArg cur;
    SgArg sg;
    ModeArg mode;
    TcoolArg tcool;
    MicroArg micro;
    AxisHexArg axis_hex;
    SendDelayArg send_delay;
    MonitorArg monitor;
    TimeUartArg time_uart;
    SampleArg sample;
    LineArg line;
    IdleArg idle;
    RawArg raw;
    SpanArg span;
    HomeArg home;
    AccelArg accel;
    CosineArg cosine;
    MoveArg move;
    RunArg run;
    StopArg stop;
    EnableArg enable;
    QuietArg quiet;
    BbprobeArg bbprobe;
};

struct Command {
    Cmd cmd;
    Body body;
};

struct ParseResult {
    bool ok;
    const char* error;
    Command command;
};

// Parse one line. `microsteps` holds the current per-axis settings; they are
// needed for the `home ... backoff_mm circ_mm` step arithmetic. The line is
// copied, so the caller's buffer is not modified.
ParseResult parse(const char* line, const uint16_t microsteps[kAxisCount]);

// Busy-owner gating for the hardware executor. Homing owns the axis, so a
// register or motion command is rejected while a search runs. A bench cosine
// permits only read-only and stop/help commands.
bool blocked_by_homing(Cmd cmd);
bool allowed_during_sine(Cmd cmd);

// Line assembly for the serial console. `feed` returns true once per complete
// non-empty line (CR or LF terminates); a line longer than the buffer is
// discarded up to the next terminator. The buffer is caller-owned.
class LineReader {
  public:
    LineReader(char* buffer, uint32_t capacity);

    void reset();

    // Feed one byte. Returns true when a complete line is ready in buffer().
    bool feed(int byte);

    const char* line() const { return buffer_; }

  private:
    char* buffer_;
    uint32_t capacity_;
    uint32_t length_;
    bool discard_;
};

// Returns true when `line` contains at least one non-whitespace character.
bool arm_line(const char* line);

// Arming rule for the bench console. A completed, non-whitespace line arms
// the console and is executed. Whitespace-only lines and over-long discarded
// lines do not arm. Arming lasts until reset (reboot) and is not affected
// by `quiet`.
class ConsoleArmer {
  public:
    bool armed() const { return s_armed; }

    void reset() { s_armed = false; }

    // Feed a completed line (LineReader::feed returned true). Returns true
    // when the line may be executed: the line armed the console, or it was
    // already armed. A whitespace-only line never arms and never executes.
    bool feed(const char* line);

  private:
    bool s_armed = false;
};

}  // namespace bench_core
