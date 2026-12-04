#include "stepper_core.h"

namespace stepper_core {

int run(int (*attempt)(void* ctx), void* ctx,
        AttemptKind (*classify)(int code), int max_attempts) {
    if (attempt == nullptr || classify == nullptr || max_attempts <= 0) {
        return kExhausted;
    }
    for (int i = 0; i < max_attempts; ++i) {
        const int code = attempt(ctx);
        const AttemptKind kind = classify(code);
        if (kind == AttemptKind::Done) {
            return 0;
        }
        if (kind == AttemptKind::Fail) {
            return code;
        }
    }
    return kExhausted;
}

AttemptKind classify_timed(int code) {
    switch (code) {
        case kTimedOk:
        case kTimedMoveEmpty:
            return AttemptKind::Done;
        case kTimedDirPin2msPauseAdded:
        case kTimedDirChangePauseInjected:
            return AttemptKind::Retry;
        default:
            return AttemptKind::Fail;
    }
}

void abort_axis(const AbortCalls& calls) {
    if (calls.force_stop != nullptr) calls.force_stop(calls.ctx);
    if (calls.resume != nullptr) calls.resume(calls.ctx);
}

void decelerate_axis(const DecelCalls& calls, uint32_t accel_steps_s2) {
    if (calls.move_by_acceleration == nullptr) return;
    calls.move_by_acceleration(calls.ctx, -(int32_t)accel_steps_s2);
}

}  // namespace stepper_core
