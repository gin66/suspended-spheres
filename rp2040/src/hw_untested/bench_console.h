#pragma once

#include "release_gate.h"

// USB-serial bring-up console for current and StallGuard tuning. It drives
// the same stepper_axes and tmc2209 modules as the CAN path. This is a bench
// interface, not a production operator interface; the release build compiles
// the implementation out and leaves these stubs so the main loop stays
// unchanged.
#if defined(SS_RELEASE)

namespace bench_console {

inline void begin() {}
inline void poll() {}
inline bool take_reinit_request() { return false; }
inline bool logs_enabled() { return false; }

}  // namespace bench_console

#else

namespace bench_console {

void begin();
void poll();

// Set by the `reinit` command. The main loop stops the axes and re-runs the
// TMC bring-up, so the node can be reconfigured after the motor supply is
// applied without unplugging USB.
bool take_reinit_request();

// Runtime serial-log switch. False suppresses the periodic CAN statistics and
// the per-command logs; CAN traffic itself is unchanged.
bool logs_enabled();

}  // namespace bench_console

#endif
