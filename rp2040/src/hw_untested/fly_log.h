#pragma once

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#include "bench_console.h"

// The one Serial gate for the field path. Prints only while the bench
// console is armed (quiet mutes just the periodic CAN statistics, see
// rt_console_stats); every Fly log line goes through this function. The
// console's own command replies print unconditionally (they must be visible
// once the console is armed).
//
// Buffer budget: tmc2209::kLogBufSize is 256 bytes (a full status dump is
// ~230 chars including its newline), so the format buffer must be larger
// than the tmc sink buffer or the tail and newline are cut here even after
// the tmc fix (todo 21 bench re-test). Keep this at 320 bytes; an overlong
// line is visibly marked and still framed with a final newline.
inline void fly_log(const char* fmt, ...) {
    if (!bench_console::logs_enabled()) return;
    char buf[320];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if ((size_t)n >= sizeof(buf)) {
        static const char kMarker[] = "...[truncated]\n";
        const size_t marker_len = sizeof(kMarker) - 1;
        const size_t keep = sizeof(buf) - marker_len - 1;
        memcpy(buf + keep, kMarker, marker_len);
        buf[keep + marker_len] = '\0';
    } else if (n > 0 && buf[n - 1] != '\n' &&
               (size_t)n + 1 < sizeof(buf)) {
        buf[n] = '\n';
        buf[n + 1] = '\0';
    }
    Serial.print(buf);
}
