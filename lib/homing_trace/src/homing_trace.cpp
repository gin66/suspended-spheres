#include "homing_trace.h"

namespace homing_trace {
namespace {

// Write the decimal digits of value to out (no terminator). Returns the count.
uint32_t put_uint(char* out, uint32_t value) {
    char tmp[10];
    uint32_t n = 0;
    do {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0);
    for (uint32_t i = 0; i < n; ++i) {
        out[i] = tmp[n - 1u - i];
    }
    return n;
}

}  // namespace

Ring::Ring(Entry* storage, uint32_t capacity)
    : storage_(storage), capacity_(capacity), head_(0), total_(0) {}

void Ring::clear() {
    head_ = 0;
    total_ = 0;
}

void Ring::push(const Entry& entry) {
    if (capacity_ == 0 || storage_ == nullptr) {
        return;
    }
    storage_[head_] = entry;
    head_ = (head_ + 1u) % capacity_;
    ++total_;
}

uint32_t Ring::kept() const {
    return total_ < capacity_ ? total_ : capacity_;
}

const Entry& Ring::at(uint32_t index) const {
    const uint32_t oldest = (head_ + capacity_ - kept()) % capacity_;
    return storage_[(oldest + index) % capacity_];
}

uint32_t format_row(const Entry& entry, char* out, uint32_t cap) {
    if (out == nullptr || cap == 0) {
        return 0;
    }
    char buf[24];
    uint32_t n = 0;
    int32_t v = entry.traveled;
    if (v < 0) {
        buf[n++] = '-';
        n += put_uint(buf + n, (uint32_t)(-(int64_t)v));
    } else {
        n += put_uint(buf + n, (uint32_t)v);
    }
    buf[n++] = ',';
    n += put_uint(buf + n, entry.sg);
    buf[n++] = ',';
    n += put_uint(buf + n, entry.thr);
    if (n + 1u > cap) {
        out[0] = '\0';
        return 0;
    }
    for (uint32_t i = 0; i < n; ++i) {
        out[i] = buf[i];
    }
    out[n] = '\0';
    return n;
}

}  // namespace homing_trace
