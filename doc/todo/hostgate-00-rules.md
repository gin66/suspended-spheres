# Host-gate rules

The work order is `doc/todo/hostgate-*.md`, in filename order. `doc/todo/hwgate-*.md`
is withdrawn. Do not execute it.

`rp2040/src/hw_untested/` is the driver underneath `fly_bsp::Ops`. It initialises
pins, PIO, UART timing, CAN, and the stepper driver, and it fills the function
pointers. It does not decide. The main loop, homing, span, frame handling, and
the bench command effects live above the API, in `lib/`, and the host binary
links those files.

`fly_bsp::Ops` is function pointers and `void* ctx`. No latch, no position, no
counter, no flag stored in the API. Hardware state stays in the driver file,
private. Policy state is an explicit struct the loop owns.

A test counts only when it calls the production function and fails if that
function is wrong. These do not count:

- a test that returns 0 without an assertion
- a `cov` test whose result is discarded
- an assertion against a double the test wrote
- a CSV whose samples are not inputs to the production function
- a percentage from `tests/fly_coverage.sh`
- a comment in FastAccelStepper, including the "about 20 ms" line on
  `forceStop()`
- a new bench capture. The fixtures under `tests/fixtures/homing/` and
  `doc/bench/homing_repeatability/` are the record.

Do not flash. Do not add a test that passes on the current tree by
construction. The commit that adds a test for a fix shows that test failing
on the parent, with the command and the output.
