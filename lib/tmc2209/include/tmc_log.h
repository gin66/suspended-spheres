#pragma once

#include <stddef.h>
#include <stdint.h>

// Minimal Arduino-Serial-like log sink for the TMC module. The module keeps
// no platform output code; the platform installs the sink.
//
// The sink receives complete lines (the text up to and including the final
// newline). tmc2209.cpp aliases `Serial` to this object so the existing
// print/println call sites stay readable.
//
// Line contract (bench 29 Dec): one printDriver line can outgrow the old
// 192-byte buffer, which silently dropped its tail and newline and merged
// the next writer into the same stream line. A line now always ends framed
// with '\n'; content that outgrows the buffer is cut and the cut is marked
// visibly ("...[truncated]"), never silent.

namespace tmc2209 {

using LogSink = void (*)(const char* text);

void set_log_sink(LogSink sink);

inline constexpr size_t kLogBufSize = 256;
inline constexpr const char kLogOverflowMarker[] = "...[truncated]";

struct Log {
    void print(const char* s);
    void print(char c);
    void print(int v);
    void print(unsigned v);
    void print(long v);
    void print(unsigned long v);
    void print(int v, int base);
    void print(unsigned v, int base);
    void print(unsigned long v, int base);

    void println();
    void println(const char* s);
    void println(char c);
    void println(int v);
    void println(unsigned v);
    void println(long v);
    void println(unsigned long v);
    void println(int v, int base);
    void println(unsigned v, int base);
    void println(unsigned long v, int base);

  private:
    void append(const char* s);
    void append_char(char c);
    void append_unsigned(uint32_t v, int base);
    void flush();

    char buf_[kLogBufSize];
    size_t len_ = 0;
    bool overflow_ = false;
};

extern Log tmc_serial;

}  // namespace tmc2209
