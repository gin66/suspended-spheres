#include "tmc_log.h"

#include <string.h>

namespace tmc2209 {

namespace {

LogSink s_sink = nullptr;

}  // namespace

Log tmc_serial;

void set_log_sink(LogSink sink) {
    s_sink = sink;
}

void Log::append_char(char c) {
    // Overflow budget: content stops at kLogBufSize - marker - 2 so the
    // marker, the framing '\n' and the flush NUL always fit; flush may then
    // write buf_[len_].
    constexpr size_t kContentMax = kLogBufSize - (sizeof(kLogOverflowMarker) - 1) - 2;
    if (!overflow_ && len_ >= kContentMax) {
        overflow_ = true;
        memcpy(buf_ + len_, kLogOverflowMarker, sizeof(kLogOverflowMarker) - 1);
        len_ += sizeof(kLogOverflowMarker) - 1;
    }
    if (overflow_) {
        // Keep the line framing, drop the content: a cut line must still
        // end with '\n' so the next writer starts on a fresh stream line.
        if (c == '\n' && len_ + 1 < kLogBufSize) buf_[len_++] = '\n';
        return;
    }
    buf_[len_++] = c;
}

void Log::append(const char* s) {
    while (*s != '\0') {
        append_char(*s++);
    }
}

void Log::append_unsigned(uint32_t v, int base) {
    char tmp[16];
    int n = 0;
    const bool hex = base == 16;
    if (v == 0) {
        tmp[n++] = '0';
    } else {
        while (v != 0 && n < (int)sizeof(tmp)) {
            const uint32_t d = v % (uint32_t)base;
            tmp[n++] = (char)(d < 10 ? '0' + d : 'a' + (d - 10));
            v /= (uint32_t)base;
        }
    }
    while (n > 0) {
        append_char(tmp[--n]);
    }
    (void)hex;
}

void Log::flush() {
    buf_[len_] = '\0';
    if (s_sink != nullptr && len_ > 0) s_sink(buf_);
    len_ = 0;
    overflow_ = false;
}

void Log::print(const char* s) { append(s); }
void Log::print(char c) {
    const char s[2] = {c, '\0'};
    append(s);
}
void Log::print(int v) {
    if (v < 0) {
        append("-");
        append_unsigned((uint32_t)(-(int64_t)v), 10);
    } else {
        append_unsigned((uint32_t)v, 10);
    }
}
void Log::print(unsigned v) { append_unsigned(v, 10); }
void Log::print(long v) {
    if (v < 0) {
        append("-");
        append_unsigned((uint32_t)(-(long long)v), 10);
    } else {
        append_unsigned((uint32_t)v, 10);
    }
}
void Log::print(unsigned long v) { append_unsigned((uint32_t)v, 10); }
void Log::print(int v, int base) {
    if (v < 0 && base == 10) {
        append("-");
        append_unsigned((uint32_t)(-(int64_t)v), 10);
    } else {
        append_unsigned((uint32_t)v, base);
    }
}
void Log::print(unsigned v, int base) { append_unsigned(v, base); }
void Log::print(unsigned long v, int base) {
    append_unsigned((uint32_t)v, base);
}

void Log::println() {
    append("\n");
    flush();
}
void Log::println(const char* s) {
    append(s);
    println();
}
void Log::println(char c) {
    print(c);
    println();
}
void Log::println(int v) {
    print(v);
    println();
}
void Log::println(unsigned v) {
    print(v);
    println();
}
void Log::println(long v) {
    print(v);
    println();
}
void Log::println(unsigned long v) {
    print(v);
    println();
}
void Log::println(int v, int base) {
    print(v, base);
    println();
}
void Log::println(unsigned v, int base) {
    print(v, base);
    println();
}
void Log::println(unsigned long v, int base) {
    print(v, base);
    println();
}

}  // namespace tmc2209
