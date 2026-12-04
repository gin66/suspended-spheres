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

// FastAccelStepper `moveTimed` result codes 2.0.2 (fas_arch/result_codes.h).
// The firmware static_asserts these against the library enum, so the pure
// mapping is host tested while the numbers cannot drift silently.
constexpr int kTimedOk = 0;
constexpr int kTimedDirPin2msPauseAdded = 5;
constexpr int kTimedDirChangePauseInjected = 6;
constexpr int kTimedMoveEmpty = 8;

// Map a moveTimed result code to the retry policy: OK and MoveEmpty are Done,
// the two direction-pause codes are Retry, everything else is Fail.
AttemptKind classify_timed(int code);

// The two calls that abort one axis: force_stop() then re-arm the command
// queue. The order is the application's; the library semantics are cited in
// FastAccelStepper.h (forceStop drains queued steps, resumeCommands accepts
// the next move).
struct AbortCalls {
    void* ctx = nullptr;
    void (*force_stop)(void* ctx) = nullptr;
    void (*resume)(void* ctx) = nullptr;
};
void abort_axis(const AbortCalls& calls);

// One ramped stop with the supplied acceleration. FastAccelStepper only
// adopts a new acceleration on the next command, so the stop is issued as
// moveByAcceleration(-accel, false).
struct DecelCalls {
    void* ctx = nullptr;
    void (*move_by_acceleration)(void* ctx, int32_t acceleration) = nullptr;
};
void decelerate_axis(const DecelCalls& calls, uint32_t accel_steps_s2);

}  // namespace stepper_core
