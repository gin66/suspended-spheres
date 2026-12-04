# Panel upgrade validation

After `panel-upgrade-3-idf6.md`. Compare against the baseline recorded in
`panel-upgrade-0-sdk-path.md`.

- [ ] Build `esp32usb`, `esp32can_bench`, `esp32can`.
- [ ] Run `./tests/run.sh` and the host screen preview.
- [ ] Hardware: boot log, panel init/reset, touch, CH422G USB/CAN readback, SD mount, 1 Mbit/s CAN, GitHub HTTPS update, panel OTA, no stripes/tearing.
- [ ] Compare flash/RAM use against the baseline.
