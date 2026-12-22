#pragma once

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#include "bench_console.h"

// The one Serial gate for the field path. Prints only while the bench
// console is armed (quiet mutes just the periodic CAN statistics, in
// rt_console_stats); every Fly log line goes through this
// function. The console's own command replies print unconditionally (they
// must be visible once the console is armed).
inline void fly_log(const char* fmt, ...) {
    if (!bench_console::logs_enabled()) return;
    char buf[224];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    Serial.print(buf);
}
