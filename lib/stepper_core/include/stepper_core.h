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

// ---------------------------------------------------------------------------
// The accept/abort rebase choice (doc/motion_streaming_whitepaper.md §5.7).
//
// The accept path stops the generator and rebases the commanded position
// with setCurrentPosition. getCurrentPosition is never called on this path:
// it suspends the call and the following move is dropped. forceStopAndNewPosition
// is never called either: it suspends the next command and the backoff move
// is dropped. The position itself is never read; the caller supplies it
// (the accepted stop, zeroed, is the normal home position).

struct RebaseOps {
    void (*force_stop)(void* ctx);
    void (*resume_commands)(void* ctx);
    void (*set_position)(void* ctx, int32_t position);
    // Declared for the contract double only. stop_generator and
    // rebase_position never call it — it is the forbidden call.
    int32_t (*get_position)(void* ctx);
};

// Stop the generator: forceStop() ends the ramp and drains the queue;
// resumeCommands() re-arms the queue so the following move (the backoff
// retract) is accepted.
void stop_generator(const RebaseOps& ops, void* ctx);

// Rebase the commanded position with setCurrentPosition. Never moves the
// axis, never reads it. The position passed is the accepted position.
void rebase_position(const RebaseOps& ops, void* ctx, int32_t position);

}  // namespace stepper_core
