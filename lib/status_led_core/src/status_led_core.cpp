#include "status_led_core.h"

#include "motion_core.h"

namespace status_led_core {

namespace {

struct Segment {
    uint16_t ms;
    bool on;
};

struct Pattern {
    const Segment* segments;
    uint8_t count;
    bool repeat;
};

const Segment kBoot[] = {
    {500, true},
    {1, false},
};

const Segment kUnidentified[] = {
    {100, true}, {200, false},
    {100, true}, {200, false},
    {1400, false},
};

const Segment kIdle[] = {
    {50, true},
    {1950, false},
};

const Segment kHoming[] = {
    {250, true},
    {250, false},
};

const Segment kPlaying[] = {
    {50, true},
    {9950, false},
};

const Segment kHolding[] = {
    {100, true}, {200, false},
    {100, true}, {200, false},
    {100, true}, {200, false},
    {1100, false},
};

const Segment kFault[] = {
    {100, true},
    {100, false},
};

const Segment kWaiting[] = {
    {200, true},
    {1800, false},
};

const Pattern kPatterns[] = {
    {kBoot, 2, false},
    {kUnidentified, 5, true},
    {kIdle, 2, true},
    {kIdle, 2, true},
    {kHoming, 2, true},
    {kPlaying, 2, true},
    {kHolding, 7, true},
    {kFault, 2, true},
    {kWaiting, 2, true},
};

const Pattern& pattern_for(State state) {
    return kPatterns[static_cast<uint8_t>(state)];
}

void start(Machine* m, State state, uint32_t now_ms) {
    m->state = state;
    m->index = 0;
    m->segment_start_ms = now_ms;
    m->started = true;
    m->level = pattern_for(state).segments[0].on;
}

}  // namespace

void init(Machine* m) {
    m->fault_latched = false;
    m->started = false;
    m->level = false;
}

bool set(Machine* m, State state, uint32_t now_ms) {
    if (m->fault_latched && state != State::Fault) {
        return m->level;
    }
    if (state == State::Fault) {
        m->fault_latched = true;
    }
    if (m->started && state == m->state) {
        return m->level;
    }
    start(m, state, now_ms);
    return m->level;
}

void clear_fault(Machine* m) {
    m->fault_latched = false;
}

bool set_mc_state(Machine* m, uint8_t mc_state, uint32_t now_ms) {
    switch (mc_state) {
        case MC_STATUS_HOMING:
            return set(m, State::Homing, now_ms);
        case MC_STATUS_PRIMED:
            return set(m, State::Primed, now_ms);
        case MC_STATUS_PLAYING:
            return set(m, State::Playing, now_ms);
        case MC_STATUS_HOLDING:
            return set(m, State::Holding, now_ms);
        case MC_STATUS_FAULT:
            return set(m, State::Fault, now_ms);
        case MC_STATUS_WAIT_DRIVER:
            return set(m, State::Waiting, now_ms);
        case MC_STATUS_IDLE:
        default:
            return set(m, State::Idle, now_ms);
    }
}

bool tick(Machine* m, uint32_t now_ms) {
    if (!m->started) {
        return m->level;
    }

    const Pattern& pattern = pattern_for(m->state);
    for (;;) {
        const Segment& segment = pattern.segments[m->index];
        const uint32_t elapsed = now_ms - m->segment_start_ms;
        if ((int32_t)elapsed < 0 || elapsed < segment.ms) {
            return m->level;
        }

        if (!pattern.repeat && m->index + 1 >= pattern.count) {
            m->level = segment.on;
            m->started = false;
            return m->level;
        }

        m->segment_start_ms += segment.ms;
        m->index++;
        if (m->index >= pattern.count) {
            m->index = 0;
        }
        m->level = pattern.segments[m->index].on;
    }
}

}  // namespace status_led_core
