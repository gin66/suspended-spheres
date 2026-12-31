# Memory map — panel and Fly-Micro4

Sections 1–5 are the Waveshare 7" show controller, measured from the
`esp32usb` build on 2026-11-09, after the CAN scope, node-firmware screens
and the type-14 health telemetry. Those numbers are link-time figures;
runtime heap and task stacks are lower because LVGL and the CAN consumer
allocate from the remaining internal RAM. Section 6 is the Fly-Micro4 node.

Regenerate after a build:

```sh
cd esp32gui
pio run -e esp32usb
~/.platformio/packages/toolchain-xtensa-esp32s3/bin/xtensa-esp32s3-elf-size \
  -A .pio/build/esp32usb/firmware.elf
```

The full linker map is `.pio/build/esp32usb/firmware.map`; it is a build
artifact and is not tracked.

---

## 1. Flash — 16 MiB

Partition table from `partitions_16m.csv`:

| Region | Offset | Size | Purpose |
|--------|--------|------|---------|
| bootloader + partition data | `0x000000` | `0x9000` | ROM bootloader, partition table, boot_app0 |
| `nvs` | `0x009000` | `0x004000` | 16 KiB NVS |
| `otadata` | `0x00D000` | `0x002000` | OTA selector |
| `phy_init` | `0x00F000` | `0x001000` | PHY calibration |
| `ota_0` | `0x010000` | `0x600000` | application slot A, 6 MiB |
| `ota_1` | `0x610000` | `0x600000` | application slot B, 6 MiB |
| `coredump` | `0xC10000` | `0x040000` | 256 KiB |
| `spiffs` | `0xC50000` | `0x3B0000` | 3.69 MiB config store; optional one-generation Fly bundle (`/fw_fly.*`, ~94 KiB) when no SD card is mounted |

Current application image:

| Section | Bytes |
|---------|-------|
| `.flash.text` (code) | 407 472 |
| `.flash.rodata` | 231 220 |
| `.eh_frame` | 9 152 |
| `.flash.appdesc` | 256 |
| **Linked sections** | **648 100** |
| **`firmware.bin`** | **737 052** (0.70 MiB) |
| **Free in the 6 MiB OTA slot** | **~5.30 MiB** |
| **Free in both OTA slots** | **~10.6 MiB** |

`firmware.bin` is larger than the linked-section sum because it also carries
initialised data and image padding.

ROM cost is not the constraint. The OTA slot stays large enough for the future
HBP2 playback code and a second recovery image.

---

## 2. Internal SRAM

| Region | Used | Total | Note |
|--------|------|-------|------|
| `.dram0.data` | 15 317 | — | initialised variables |
| `.dram0.bss` | 136 808 | — | zero-initialised variables |
| `.noinit` | 3 | — | survives software reset |
| **static RAM** | **152 128** | **327 680** | **46.4 %** |
| DIRAM `.text` | 57 239 | — | code placed in DIRAM |
| DIRAM total | 209 364 | 341 760 | 61.3 %, includes DIRAM code |
| DIRAM free at link | 132 396 | — | heap, task stacks, LVGL objects |
| IRAM | 16 384 | 16 384 | 100 %: vectors 1 028 + fast text 15 356 |
| RTC slow | 12 | 7 680 | |

The largest internal-RAM objects in this build:

| Object | Bytes | Owner |
|--------|-------|-------|
| `s_draw_buf` | 32 000 | LVGL partial RGB565 draw buffer, 20 lines |
| Upgrade worker stack | 16 384 | static 4 096-word stack, created on UPGRADE |
| Network task stack | 16 384 | dynamic; TLS, `release.json`, panel/Fly manifests |
| Release metadata | ~3 200 | PSRAM (`rc_release_t`) |
| Animation library | ~1 800 | 32 cached `.hbp` rows, copied under a critical section |
| Show task stack | 8 192 | `show_player`, core 0, dynamic internal heap |
| UI snapshot | 18 952 | PSRAM (`s_snapshot`) and LVGL copy (`s_snap`) |
| CAN monitor table | 14 336 | PSRAM, 256 × 56 B identifier rows |
| CAN snapshot scratch | 14 336 | PSRAM, 256 × 56 B copy before the UI snapshot |
| Commission node registry | 2 640 | 30 nodes, including health |
| CAN monitor ring | 2 560 | PSRAM, 128 queued RX frames |
| SPIFFS config | 2 060 | `/config.bin`, version 2 keyed by UUID |
| Config test order | 480 | 120 positions |

The CAN scope table, ring and snapshot scratch now live in PSRAM, and the
GitHub `release.json`/parse block moved there too. The mbedTLS port allocates
its 2 × 16 KiB TLS buffers from PSRAM (`esp32gui/src/mbedtls_mem.cpp`): the
precompiled library is internal-only, and a GitHub connect failed with
`MBEDTLS_ERR_SSL_ALLOC_FAILED` when the internal heap was fragmented. The
static-RAM figures above are from before those moves; re-measure the table
with `xtensa-esp32s3-elf-size firmware.elf` and the map after the next
release.

Runtime heap must also hold the Arduino/FreeRTOS task stacks, the 64 000 B
RGB bounce pair, and the SPIFFS cache. LVGL objects come from PSRAM. Keep at
least ~64 KiB of DIRAM free at runtime after the bounce allocation; the
link-time free figure above is not a runtime guarantee.

---

## 3. PSRAM — 8 MiB octal, 80 MHz

The module is `ESP32-S3-WROOM-1-N16R8`. `CONFIG_SPIRAM_USE_MALLOC=y` and
`CONFIG_SPIRAM_MODE_OCT=y`.

| User | Bytes | Note |
|------|-------|------|
| RGB panel framebuffers | 1 536 000 | two `800 × 480 × 2 B` buffers, allocated by `esp_lcd` in PSRAM |
| LVGL full-frame draw buffer | 0 | not allocated in the default partial build (`BOARD_WS7_FULL_FRAME=0`); when enabled it is 768 000 B |
| Grid canvas | 512 000 | `688 × 372 × 2 B`, read-only position view, drawn only on change |
| Motor canvas | 278 760 | `404 × 345 × 2 B`, interactive position grid, drawn only on change |
| LVGL object pool | — | `lv_mem_custom.cpp`; fallback to internal on failure |
| UI snapshot | 18 952 | `s_snapshot` and `s_snap` |
| CAN scope scratch | 14 336 | `s_can_scratch` copy before the UI snapshot |
| SD Fly scan / selected image | ≤ 100 000 | one verified Fly app, PSRAM; freed when replaced |
| SD panel image | ≤ 786 432 | read for the OTA write, PSRAM; freed after `esp_ota_end` |
| Application log ring | 262 144 | 256 KiB, `APP_LOG_DEFAULT_BYTES` |
| Rotation scratch | 32 000 | partial render, only when the panel is not in landscape |
| **HBP2 show body** | **≤ 4 194 304** | whole file in PSRAM, see §4 |
| **Committed total** | **~6.51 MiB** | landscape, partial render: two framebuffers + both grid canvases + show body |
| **Margin** | **~1.49 MiB** | heap, fragmentation, future buffers |

The two panel framebuffers, the partial draw buffer (internal RAM) and the two
grid canvases are the display-path allocations.  The RGB DMA scans a pair of
20-line bounce buffers in internal RAM (2 × 20 × 800 × 2 = 64 000 B, allocated
by `esp_lcd` at panel create, not in the static table above).  The scanout
must not read a PSRAM framebuffer directly: a stall underruns the FIFO and
the picture stays shifted, because stream mode does not realign it.  The
full-frame LVGL buffer remains available but is not used by default. LVGL
object memory is allocated from PSRAM first (`lv_mem_custom.cpp`).

---

## 4. HBP2 playback: whole body in PSRAM, not continuous SD streaming

The SD card is a source, not the live playback medium. A stalled SD read must
not stall the CAN stream, so the show task never reads the card during a show.

- At load, the player reads the whole file once (header, block table, body).
  It validates the header, every block boundary and every block CRC32 before
  the first frame is sent.
- The body is copied to one PSRAM allocation and played from there; SD is
  idle during the show. A file larger than the 4 MiB cap is refused at load
  rather than streamed.
- On a short read, a bad CRC or a parse failure: the show does not start and
  the reason is shown on the SHOW screen. There is no stale-frame fallback.

Budget at `N=3`, `Δt=10 ms`, 120 motors:

```
frames/s = 120 / (3 × 0.010 s) = 4000
bytes/s  = 4000 × 8 B = 32 000 B/s = 31.25 KiB/s
4 MiB    ≈ 131 s of frames
```

Proposed cache layout:

| Parameter | Value |
|-----------|-------|
| Chunk size | 256 KiB (≈ 8 s at 32 KiB/s) |
| Slots | 16 |
| Total | 4 MiB |
| Refill high-water mark | keep ≥ 4 chunks (≈ 32 s) queued |
| Low-water warning | < 2 chunks (≈ 16 s) |
| Underrun | precaution hold |

The cache is large enough to hide normal SD latency and a multi-second stall.
A card that cannot sustain 32 KiB/s or that fails CRC repeatedly is a fault,
not something the PSRAM buffer should mask indefinitely.

If a later codec reduces the file size, keep the cache size and increase the
covered time.  Do not move the grid canvases back to individual widgets: the
canvas buffers are what keep the screen entry under ~0.2 s.

---

## 5. Rules for future changes

- Re-run the size command after adding a screen, buffer or table. Update this
  file when a row moves by more than about 8 KiB.
- Do not put LVGL objects or task stacks in PSRAM without measuring the redraw
  cost; the house panel already showed that moving objects to PSRAM makes the
  UI slower.
- Keep the 20-line bounce in front of the RGB DMA, and keep
  `ws7_msync` on short chunks. LVGL draws into the PSRAM framebuffer the
  bounce is not reading. One `esp_cache_msync` of a whole frame freezes the
  cache for longer than the refill window; the driver then restarts the scan
  and the panel flashes. The partial LVGL draw buffer stays in internal RAM.
- The HBP2 cache is the first place to take PSRAM from. The framebuffers and
  log ring are fixed; the remaining ~1.49 MiB is the precaution margin.

---

## 6. Fly-Micro4 SRAM

Measured from `rp2040/.pio/build/fly_micro4/firmware.elf` on 2026-11-18
with `arm-none-eabi-size -A`. Link-time only. The board was not asked for a
live `mallinfo`. `.bss` includes the show node's `SHOW_PENDING_RING = 256`
buffer (4 axes × 256 × 10 B ≈ 10 KiB). Regenerate with:

```sh
~/.platformio/packages/toolchain-rp2040-earlephilhower/bin/arm-none-eabi-size \
  -A rp2040/.pio/build/fly_micro4/firmware.elf
```

The RP2040 has 264 KiB of SRAM. The linker gives the application 256 KiB at
`0x20000000` and two 4 KiB scratch banks. There is no PSRAM.

| Region | Bytes | Note |
|--------|------:|------|
| `.ram_vector_table` | 192 | |
| `.data` | 9 584 | initialised variables |
| `.bss` | 18 444 | zero-initialised variables, incl. the show ring |
| **static main RAM** | **28 028** | **10.7 % of 256 KiB** |
| **heap (the remainder)** | **233 924** | **228.4 KiB, free at link** |
| scratch stacks | 4 096 | 2 KiB on core 0, 2 KiB on core 1 |

The flash file `firmware.bin` is 112 828 bytes (110.2 KiB). That includes the
BOOTSEL prefix, which a Katapult payload does not carry:

| Piece | Bytes |
|-------|------:|
| `.boot2` | 256 |
| `.ota` | 10 032 |
| `.partition` | 2 000 |
| `.text` | 81 488 |
| `.rodata` | 9 468 |
| `.data` initialisers | 9 584 |
| **Katapult payload** (`.text` + `.rodata` + `.data`) | **100 540 (98.2 KiB)** |

A 98.2 KiB image placed in the heap leaves 133 384 bytes (130.3 KiB) of
that heap at link time. The largest static objects are the show node ring
(~10 KiB), `fas_queue` (1 408 B) and `fas_stepper` (864 B). Runtime
`malloc` from the Arduino core and USB is not in this table. The fleet
buffer in `firmware_release_whitepaper.md` §4.7 uses this heap. Re-measure
before the image crosses about 160 KiB, which still leaves roughly 60 KiB
of heap beside the buffer.
