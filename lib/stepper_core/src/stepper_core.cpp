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

}  // namespace stepper_core

namespace stepper_core {

void stop_generator(const RebaseOps& ops, void* ctx) {
    if (ops.force_stop == nullptr || ops.resume_commands == nullptr) {
        return;
    }
    ops.force_stop(ctx);
    ops.resume_commands(ctx);
}

void rebase_position(const RebaseOps& ops, void* ctx, int32_t position) {
    if (ops.set_position == nullptr) {
        return;
    }
    ops.set_position(ctx, position);
}

}  // namespace stepper_core
