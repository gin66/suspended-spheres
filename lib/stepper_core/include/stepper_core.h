#pragma once

#include <stdint.h>

// Retry policy for one fixed-duration stepper chunk. Pure: the platform
// callback returns its own result code and classifies it; this module only
// owns the attempt loop and the return contract.

namespace stepper_core {

enum class AttemptKind : uint8_t {
    Done,   // queued (or nothing to queue): success
    Retry,  // injected direction-change pause: try again
    Fail,   // hard rejection: stop and report the code
};

// The caller's last-attempt marker when every attempt asked for a retry.
constexpr int kExhausted = -100;

// Run attempt(ctx) up to `max_attempts` times. Returns 0 on Done, the
// classified code on Fail, and kExhausted when the attempts run out while
// still retrying. Null callbacks or max_attempts <= 0 return kExhausted.
int run(int (*attempt)(void* ctx), void* ctx,
        AttemptKind (*classify)(int code), int max_attempts);

}  // namespace stepper_core
