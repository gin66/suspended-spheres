# Host gate and link

Runs after the other `rp2040-e*.md` code changes. Do not flash.

- [ ] `./tests/run.sh` exits 0.
- [ ] `tests/fly_coverage.sh` exits 0 with `fly_loop` and the moved homing and span functions on the required list at 100% lines and branches.
- [ ] `pio run -d rp2040` links for a normal build and for `SS_RELEASE=1`. The two images contain `bench_console` and `sine`. Compare `firmware.bin` sizes and record the delta at the bottom of this file.
