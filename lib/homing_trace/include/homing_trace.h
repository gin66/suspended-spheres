#pragma once

#include <stdint.h>

// Position-stamped SG_RESULT trace from a homing search. Pure ring over
// caller-owned storage: the firmware keeps its 10,000-entry array, the host
// tests use a small one. No Arduino, no Serial.

namespace homing_trace {

struct Entry {
    int32_t traveled;   // commanded travel from the search start
    uint16_t sg;        // SG_RESULT sample
    uint16_t thr;       // DIAG threshold (2 x SGTHRS)
};

class Ring {
  public:
    Ring(Entry* storage, uint32_t capacity);
    Ring(const Ring&) = delete;
    Ring& operator=(const Ring&) = delete;

    void clear();

    // Append one sample. The storage keeps the newest `capacity` entries.
    void push(const Entry& entry);

    uint32_t capacity() const { return capacity_; }
    uint32_t total() const { return total_; }   // samples ever written
    uint32_t kept() const;                       // entries readable now

    // Oldest-first access; `index` must be < kept().
    const Entry& at(uint32_t index) const;

  private:
    Entry* storage_;
    uint32_t capacity_;
    uint32_t head_;   // next write slot
    uint32_t total_;
};

// Format one entry as "traveled,sg,thr" (no newline). Returns the written
// length, or 0 when `cap` is too small. Always null-terminates on success.
uint32_t format_row(const Entry& entry, char* out, uint32_t cap);

}  // namespace homing_trace
