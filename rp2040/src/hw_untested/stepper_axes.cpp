#include "stepper_axes.h"

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <hardware/pio.h>

#include "board_pins.h"
#include "stepper_core.h"

static_assert(board::kDriveCount == NUM_PIO_STATE_MACHINES,
              "FastAccelStepper needs one PIO state machine per Fly-Micro4 drive");

// The pure retry mapping is host tested; these pin its numbers to the library
// enum so a library update cannot change the meaning silently.
static_assert((int)MoveTimedResultCode::OK == stepper_core::kTimedOk,
              "FastAccelStepper OK value changed");
static_assert((int)MoveTimedResultCode::DirPin2msPauseAdded ==
                  stepper_core::kTimedDirPin2msPauseAdded,
              "FastAccelStepper DirPin2msPauseAdded value changed");
static_assert((int)MoveTimedResultCode::DirChangePauseInjected ==
                  stepper_core::kTimedDirChangePauseInjected,
              "FastAccelStepper DirChangePauseInjected value changed");
static_assert((int)MoveTimedResultCode::MoveEmpty ==
                  stepper_core::kTimedMoveEmpty,
              "FastAccelStepper MoveEmpty value changed");

namespace stepper_axes {
namespace {

FastAccelStepperEngine engine;
FastAccelStepper* axes[board::kDriveCount] = {};
bool s_enabled[board::kDriveCount] = {};

void force_stop_call(void* p) {
    static_cast<FastAccelStepper*>(p)->forceStop();
}

void resume_call(void* p) {
    static_cast<FastAccelStepper*>(p)->resumeCommands();
}

void move_by_acceleration_call(void* p, int32_t acceleration) {
    static_cast<FastAccelStepper*>(p)->moveByAcceleration(acceleration, false);
}

struct TimedChunkCtx {
    FastAccelStepper* stepper;
    int16_t steps;
    uint16_t ticks;
    uint32_t actual;
};

int timed_attempt(void* p) {
    TimedChunkCtx* ctx = static_cast<TimedChunkCtx*>(p);
    return (int)ctx->stepper->moveTimed(ctx->steps, (uint32_t)ctx->ticks,
                                        &ctx->actual, true);
}

}  // namespace

void begin() {
    // FastAccelStepper claims the first PIO block with free state machines.
    // PIO1 is already claimed by can2040, so the engine loads its program on
    // PIO0 and takes all four state machines there.
    engine.init();

    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        const board::DrivePins& pins = board::kDrives[i];
        // The board carries a hardware pull-up on every DIAG net (bench
        // 27 Dec: jumper removed -> the line reads high through it, the
        // driver pulls it low when installed). The MCU internal pull-up
        // stays off; a plain input is enough, and the held-high level is
        // what marks a removed jumper / broken wiring (todo/15).
        pinMode(pins.diag, INPUT);

        axes[i] = engine.stepperConnectToPin(pins.step);
        if (axes[i] == nullptr) {
            continue;
        }
        axes[i]->setDirectionPin(pins.dir);
        axes[i]->setEnablePin(pins.en, board::kEnableActiveLow);
        // A suspended ball is held by current, not by a brake. Auto-enable
        // would drop the driver after the auto-disable delay, so outputs stay
        // enabled explicitly until a caller disables them.
        axes[i]->setAutoEnable(false);
        axes[i]->setSpeedInHz(1000);
        axes[i]->setAcceleration(500);
        axes[i]->disableOutputs();
    }
}

FastAccelStepper* axis(uint8_t index) {
    if (index >= board::kDriveCount) {
        return nullptr;
    }
    return axes[index];
}

void setAxisEnabled(uint8_t index, bool enabled) {
    FastAccelStepper* stepper = axis(index);
    if (stepper == nullptr) {
        return;
    }
#ifdef SS_BENCH_OUTPUTS_OFF
    // The CAN-quiet bench image still runs the step generators. An enable
    // from the show or the console does not turn the power stage on.
    enabled = false;
#endif
    if (enabled) {
        stepper->enableOutputs();
    } else {
        stepper->disableOutputs();
    }
    s_enabled[index] = enabled;
}

bool isAxisEnabled(uint8_t index) {
    return index < board::kDriveCount && s_enabled[index];
}

bool isRunning(uint8_t index) {
    FastAccelStepper* stepper = axis(index);
    return stepper != nullptr && stepper->isRunning();
}

void setEnabled(bool enabled) {
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        setAxisEnabled(i, enabled);
    }
}

void setSpeed(uint8_t index, uint32_t speed_hz) {
    FastAccelStepper* stepper = axis(index);
    if (stepper != nullptr) {
        stepper->setSpeedInHz(speed_hz);
    }
}

void setAcceleration(uint8_t index, uint32_t accel_steps_s2) {
    FastAccelStepper* stepper = axis(index);
    if (stepper != nullptr) {
        stepper->setAcceleration((int32_t)accel_steps_s2);
    }
}

void setDirPolarity(uint8_t index, bool inverted) {
    if (index >= board::kDriveCount) {
        return;
    }
    FastAccelStepper* stepper = axes[index];
    if (stepper == nullptr) {
        return;
    }
    /* The library argument is "DIR high when the position counter
     * increases". Increasing position is downward. inverted swaps the pin
     * level so a motor wired the other way still moves down on a positive
     * count. The library's parameter name is not a weight direction. */
    stepper->setDirectionPin(board::kDrives[index].dir, !inverted);
}

void decelerate(uint8_t index, uint32_t accel_steps_s2) {
    FastAccelStepper* stepper = axis(index);
    if (stepper != nullptr) {
        /* Negative: apply this acceleration, then stopMove(). */
        stepper_core::DecelCalls calls;
        calls.ctx = stepper;
        calls.move_by_acceleration = move_by_acceleration_call;
        stepper_core::decelerate_axis(calls, accel_steps_s2);
    }
}

bool move(uint8_t index, int32_t steps) {
    FastAccelStepper* stepper = axis(index);
    if (stepper == nullptr) {
        return false;
    }
    return stepper->move(steps) == MOVE_OK;
}

bool run(uint8_t index, bool forward) {
    FastAccelStepper* stepper = axis(index);
    if (stepper == nullptr) {
        return false;
    }
    MoveResultCode rc = forward ? stepper->runForward() : stepper->runBackward();
    return rc == MOVE_OK;
}

void stop(uint8_t index) {
    FastAccelStepper* stepper = axis(index);
    if (stepper != nullptr) {
        stepper->stopMove();
    }
}

void stopAll() {
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        stop(i);
    }
}

void abortAll() {
    for (uint8_t i = 0; i < board::kDriveCount; i++) {
        FastAccelStepper* stepper = axis(i);
        if (stepper == nullptr) {
            continue;
        }
        stepper_core::AbortCalls calls;
        calls.ctx = stepper;
        calls.force_stop = force_stop_call;
        calls.resume = resume_call;
        stepper_core::abort_axis(calls);
    }
}

int timedChunk(uint8_t index, int16_t steps, uint16_t ticks) {
    FastAccelStepper* stepper = axis(index);
    if (stepper == nullptr || ticks == 0) {
        return -1;
    }
    TimedChunkCtx ctx{stepper, steps, ticks, 0};
    return stepper_core::run(timed_attempt, &ctx, stepper_core::classify_timed,
                             4);
}

int32_t currentPosition(uint8_t index) {
    FastAccelStepper* stepper = axis(index);
    return stepper != nullptr ? stepper->getCurrentPosition() : 0;
}

bool moveTo(uint8_t index, int32_t position) {
    FastAccelStepper* stepper = axis(index);
    if (stepper == nullptr) {
        return false;
    }
    return stepper->moveTo(position) == MOVE_OK;
}

}  // namespace stepper_axes
