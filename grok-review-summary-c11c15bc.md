# Review Summary

- **Mode**: local
- **Target**: uncommitted Fly-node implementation
- **Files reviewed**: 67 (doc/motion_streaming_whitepaper.md, doc/todo.md, lib/homing_core/include/homing_core.h, lib/homing_core/src/homing_core.cpp, rp2040/src/bench_console.cpp, rp2040/src/bench_console.h, rp2040/src/can_node.cpp, rp2040/src/can_node.h, rp2040/src/homing.cpp, rp2040/src/homing.h, and 57 more)
- **Diff stats**: 28 files changed, 765 insertions(+), 6781 deletions(-); 39 untracked files
- **Issue counts**: 4 bugs, 2 suggestions, 0 nits

## Top issues

- [bug] rp2040/src/hw_untested/homing.cpp:28 -- The homing phase machine is still the live sequencer in hw_untested, so the gate cannot see motion, current, or DIAG-accept decisions.
- [bug] rp2040/src/hw_untested/homing.cpp:444 -- A DIAG edge latched under the old SGTHRS still accepts a home in the same poll that writes the new threshold.
- [bug] rp2040/src/hw_untested/tmc2209.cpp:520 -- Current, chopper, microstep, GCONF, and stallArmed formulas are duplicated; the chip is programmed from the ungated copies.
- [bug] tests/fly_coverage.sh:53 -- motion_core, tmc_uart_bits, and show_core are advisory, and a missing profile entry is treated as success.
- [suggestion] rp2040/src/hw_untested/tmc2209.cpp:146 -- diagWatchTripped treats any IRQ bit as a stall, and the comment still mentions pin level.

See the full review at: /var/folders/8p/vwy_4mh12cn5t3kxl0hcq4jr0000gn/T/grok-jochen/grok-review-c11c15bc.md
