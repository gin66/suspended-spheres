# Installation Controller — Waveshare 7" ESP32 Panel

> The show controller and the operator UI.
> Motion payloads, timing, and node playback stay in
> `motion_streaming_whitepaper.md`. Node identity and CAN-ID allocation stay
> in `Fly_Micro4_addressing.md`. This note names the panel, the process
> split, and the directory the sources live in.

The reference implementation is the house panel at
`../ESP32_projects/ESP32/28_hauszentrale`. That project already runs LVGL on
this board, switches GPIO 19/20 between native USB and the CAN transceiver,
and renders the same UI sources on the Mac. Copy that board bring-up. Do
not copy the heater, power, or sensor application.

---

## 1. Decision

The installation master is a **Waveshare ESP32-S3-Touch-LCD-7**. It is both
the CAN controller for the show and the touch UI. The UI is **LVGL 9**.

| Role | Machine |
|------|---------|
| Pattern authoring and 3-D preview | PC (`motion_streaming_whitepaper.md` §6) |
| Show playback, commissioning, operator UI | This panel, sources in `esp32gui/` |
| Per-ball motion | 30 × Fly-Micro4 (`controller_analysis.md`) |

`motion_streaming_whitepaper.md` §6.6 already prefers an embedded master for
the installation and keeps the PC for authoring and bench work. This note
names that master. The panel joins the same classic CAN 2.0B bus as the
nodes, at **1 Mbit/s**. The 125 kbit/s rate in the house panel is that
project's heater bus.

---

## 2. What the panel does

- Plays an HBP2 playback file from microSD: precomputed cubic frames, sync,
  and the ASK / DISC / ASSIGN commissioning exchange. The panel does not
  bake or fit motion.
- Shows run / stop, the active pattern, grid health, and faults on the
  800 × 480 panel.
- Stops the show on the panel when a node or the bus reports a fault. The
  hardwired E-stop remains the power removal in `FR-MOT-011`.

The panel does not author patterns and does not draw the Three.js view.
Those stay on the PC.

---

## 2.1 Storage and SD-card playback

Authoring and baking stay on the PC. The panel reads one **HBP2** file from
microSD (CH422G IO4 is the card-select line). The file is the single playback
format:

```
HBP2 header      # grid, cadence, window, codec, calibration, sha256
block table      # offsets, sizes, CRC32 per block
frames           # 8-byte cubic wire frames, window-major
```

- The body is already the wire stream (`p0:u16, v0:s16, a0:s16, j:s16`), one
  frame per motor per `N·Δt`. No trajectory fitting or pattern bake runs on
  the panel.
- **Playback does not depend on continuous SD streaming.** The panel reads
  the whole HBP2 file into one PSRAM buffer at load (the body cap is 4 MiB;
  a larger file is refused), validates every block CRC, and the `show` task
  consumes only PSRAM. SD is idle during the show.
- One second of frames is about 32 KB at `N=3`, `Δt=10 ms`. The 4 MiB cache
  target covers about 131 s of playback; the exact internal-RAM, flash and
  PSRAM budget is in `memory_map.md`.
- Missing SD, a corrupt block or a short read stops the show with a precaution
  hold and a log entry; it never continues with stale or partial frames.
  Every block CRC32 is checked at load. The header SHA-256 is stored but not
  yet verified by the firmware.
- `codec` is `none` in the first firmware. Compression, if added, is a
  per-block codec: an 8–16 KB block decompresses independently, so one bad
  block does not take down the file.
- The panel verifies the header and block table at load time and shows the
  pattern name, duration and codec on the Show screen.
- `PAUSE` stops after the window that was already sent has finished, so the
  node holds exactly at a window boundary; `PLAY` then resumes at the next
  window. `STOP` stops immediately. `CYCLE` repeats a take continuously: the loaded
  stream wraps by absolute window index before the lookahead runs out, with
  no STOP or refill pause between loops. A take whose last window does not
  match its first plays into the node's tracking-loop correction (position =
  animation + a decaying delta profile) instead of stopping.

The PC still watches and bakes `.anim.json`; it only writes HBP2 when the
report is clean.

---

## 3. Where the source lives

```
esp32gui/                  PlatformIO project
├── platformio.ini         Waveshare panel flags; see §5
├── src/                   ESP32-only: RGB panel, GT911, CH422G, TWAI
├── ui/                    LVGL screens, no ESP-IDF includes
├── host/                  Mac build of ui/ against LVGL; writes PNGs
                          (one per screen, in English and Italian)
└── include/
```

The board bring-up, the commissioning model, the UI and HBP2 playback are
implemented. The CAN transport boundary uses the real TWAI driver in every
checked-in env; the mock (`SS_CAN_MOCK`) is an opt-in upper-layer test double,
never part of the release. WiFi onboarding, explicit
CONNECT/AP, GitHub release pull and browser upload are implemented; no
`.private` secret is compiled. Credentials live in NVS. The panel UI contract is
`esp32gui_ui_design.md`; the image update is
`firmware_release_whitepaper.md` §3.

The local `app_log`, `app_watchdog` and `can_monitor` adapt the useful
concepts from `../ESP32_projects/ESP32/prj_template` (`tpl_debug_log`,
`tpl_system` `WATCH()`, `tpl_net_watchdog`) and
`28_hauszentrale/src/can_monitor.cpp`. They are local modules; no template
header and no secret is linked.

`lib/motion_core/` stays the shared integer core. `esp32gui/platformio.ini`
points at it with `lib_extra_dirs = ../lib`, the same way `rp2040/` does.
Do not copy the core into `esp32gui/`.

`rp2040/` remains the Fly-Micro4 firmware. `esp32gui/` is the master.

The house panel's useful split is:

- `tpl_ws7` and `tpl_display` own the RGB panel, the GT911, and the CH422G.
- Application screens are plain LVGL and compile in `host_harness/` with a
  stub for the bus.
- The CAN task is separate from the LVGL task. A display flush does not run
  inside the TWAI receive path.

`esp32gui/host/` follows that harness: one CMake build, the same `ui/`
sources, PNG output, no board. Screen changes are reviewed from those PNGs
before a flash.

---

## 4. Board facts the firmware keeps

These are measured or fixed in `28_hauszentrale`, not re-derived here.
Pins come from Waveshare `waveshare_lcd_port.h` and `waveshare_twai_port.h`.

| Item | Value |
|------|-------|
| Module | ESP32-S3, 240 MHz, 16 MB flash, 8 MB octal PSRAM (`qio_opi`) |
| Panel | ST7262, RGB565, 800 × 480, parallel RGB, 16 data pins |
| Orientation | Landscape, `BOARD_WS7_ROTATION=1` (LVGL rotation 0). Settings can turn the picture and the touch 180°; that choice is stored in NVS (`ssui`/`rot180`) and does not change the LVGL rotation |
| Touch | GT911, I²C GPIO 8 / 9, shared with the CH422G |
| Expander | CH422G. IO1 touch reset, IO2 backlight, IO3 panel reset, IO4 SD CS, IO5 `USB_SEL` |
| CAN transceiver | TJA1051, high-speed, behind an FSUSB42UMX |
| TWAI pins | TX GPIO 20, RX GPIO 19 |
| Console | CH9102 on UART0, GPIO 43 / 44 |

`USB_SEL` steers GPIO 19/20:

| CH422G IO5 | GPIO 19/20 connected to |
|------------|-------------------------|
| LOW | Native USB on the USB-C connector |
| HIGH | TJA1051 CAN transceiver |

The CH9102 console is not on that mux. With the mechanical UART switch in
the ESP32 position, esptool and the serial log still work while CAN is
running. Native USB on GPIO 19/20 does not.

Consequences, already paid for in the house panel:

- `ARDUINO_USB_MODE=0`. GPIO 19/20 are the TWAI pins, not a USB-OTG CDC.
- `setup()` drives `USB_SEL` low before anything else, then raises it only
  when the config says CAN is on and `twai_start()` runs.
- **No compiled secrets.** `template.h`, `tpl_wifi`, `wifi_secrets.*`,
  `private_bot.h` and `private_sha.h` are not used. WiFi credentials and the
  admin hash live in NVS (`Preferences` namespace `ssnet`); `FORGET` deletes
  them. The service paths are USB/UART flashing through the CH9102, the
  microSD image path (`firmware_release_whitepaper.md` §3.3), GitHub pull and
  browser upload (§3.7–§3.9).
- Diagnostics that must be read while the show runs are drawn on the panel.
  The UART0 log remains available; native USB does not, once CAN is on.
- The build uses the 16 MHz `BOARD_WS7_PCLK_HZ` default in `board_ws7.cpp`,
  about 39 Hz scanout. Scanout uses two PSRAM framebuffers behind a 20-line
  internal bounce buffer. LVGL stays in partial mode and draws into the
  buffer the bounce is not reading; the refill takes the new buffer at the
  next frame boundary. The stock PlatformIO
  ESP32 platform made the RGB/LVGL path several times slower; the house panel
  uses pioarduino `61.04.00` (Arduino 4.0.0 on ESP-IDF 6.1.1).

The installation bitrate is 1 Mbit/s, the rate in `controller_analysis.md`.
The TJA1051 is a high-speed transceiver and is specified for that rate. It
has not been measured yet on the Fly-Micro4 bus.

The bus has two 120 Ω ends: this panel and the last Fly-Micro4. This panel needs
no soldering for termination — its onboard CAN jumper is set to 120 Ω; the NC
position disconnects that resistor. The far end is the last Fly-Micro4 with
termination jumper J3 inserted. Every other Fly-Micro4 leaves J3 open and
presents no 120 Ω, and R39/R58 stay fitted — no desoldering
(`controller_analysis.md`).

The panel's CAN connector is CANH/CANL. The nodes already share one 24 V
star ground; the panel ground joins that same star.

---

## 5. Build flags worth keeping

`esp32gui/platformio.ini` takes the house panel's pioarduino platform and
drops the house application (heater, power and sensor) dependencies. It keeps:

```
platform = pioarduino 61.04.00 (Arduino 4.0.0 / ESP-IDF 6.1.1)
board = waveshare_esp32_s3_touch_lcd_7
board_build.flash_size = 16MB
board_build.arduino.memory_type = qio_opi
board_build.partitions = partitions_16m.csv
-DARDUINO_USB_MODE=0
-DARDUINO_USB_CDC_ON_BOOT=0
-DBOARD_WS7_ROTATION=1
-DBOARD_WS7_DRAW_LINES=20
-DBOARD_WS7_TOUCH_X_OFFSET=-1
-DBOARD_WS7_TOUCH_Y_OFFSET=5
-DLV_CONF_PATH=include/lv_conf.h
custom_sdkconfig =
    CONFIG_LCD_RGB_RESTART_IN_VSYNC=n
    CONFIG_TWAI_SUPPRESS_DEPRECATE_WARN=y
; the mock transport is opt-in: -DSS_CAN_MOCK for upper-layer tests only
lib_deps = lvgl/lvgl@~9.2.0
lib_extra_dirs = ../lib
```

The board is the official `waveshare_esp32_s3_touch_lcd_7.json` copied into
each project's `boards/` directory (`esp32gui/boards`, `esp32cantx/boards`);
the local copy omits `-DARDUINO_USB_MODE=1`, so the project's
`ARDUINO_USB_MODE=0` is not redefined. The upstream board JSON advertises
8 MB flash and a different partition table, so the local 16 MB / `qio_opi` /
`partitions_16m.csv` overrides in `platformio.ini` are intentional; the house
module is `ESP32-S3-WROOM-1-N16R8`.

Arduino 4.0 / ESP-IDF 6.1 changed the RGB panel GPIO fields to `gpio_num_t`
and replaced the color-depth field with `in_color_format`; see
`board_ws7.cpp`. The legacy TWAI driver is deprecated, hence
`CONFIG_TWAI_SUPPRESS_DEPRECATE_WARN=y` until the `esp_twai.h` migration.

`build_src_filter` is ignored by the ESP-IDF framework on pioarduino, so
`src/ui_build.cpp` includes `ui/ui.cpp` into the firmware build. The host
harness compiles `ui/ui.cpp` directly. LVGL is 9.2, matching the house
panel.

---

## 6. Tasks on the panel

| Task | Owns | Does not own |
|------|------|----------------|
| `ui` | LVGL screens, touch, fault text | CAN sockets, step timing |
| `can` | TWAI at 1 Mbit/s, frame queues | Drawing |
| `show` | Pattern clock, `lib/motion_core`, sync and motion frames | LVGL objects |

The show task is the master scheduler in `motion_streaming_whitepaper.md`
§6.6: sample ticks at `1/Δt`, sync frames, buffering, and a precaution stop. It
runs from a hardware timer or a pinned FreeRTOS task. LVGL's handler runs
on the other core and never calls `twai_transmit`.

The UI and commissioning service run in the Arduino main loop, and the
transport owns its own RX task (TWAI build) or delivers synchronously (mock
build). The `show` task in `src/show_player.cpp` is pinned to core 0, reads
the HBP2 body into PSRAM, and sends one sync plus 120 position frames per
window at `T − 20 ms`; it is the only task that drives a frame burst. Before
that it samples the HBP position range and refuses a take outside the stored
`[margin, margin + span]`; an old 2 m-authored file is rejected rather than
played into the endstop. It then sends `MOVE_TO` to the first HBP position on
every active axis and waits 2.2 s, so the node's absolute playback starts from
the homed coordinate and not from its backoff position. The
SPIFFS config store is mutated only from the main loop; the CAN callback
only updates the RAM registry and queues `ASSIGN`.

---

## 7. Screens

Enough to operate and commission the piece. Navigation is a right-hand
88 px icon-only rail with four destinations ordered by use frequency: SHOW,
BUILD, CONNECT, SERVICE; the content area is 712 × 480. BUILD and SERVICE
open card hubs; SHOW opens the performance console. The rail marks the active
section with an accent rule at its left edge. The full information
architecture, network rules and disabled-state policy are in
`esp32gui_ui_design.md`. The host harness renders each screen to a PNG and
runs a layout-overlap audit before a screen is treated as done; the PNGs live
in `esp32gui/host/png/`, and the host harness renders both languages.

| Section / screen | Shows |
|--------|--------|
| Show | Now playing, elapsed time, PLAY/PAUSE/STOP/CYCLE, `.hbp` library from `/sdcard/animations` with add/remove, compact CAN/board/thermal status; PLAY is enabled by a valid selected file, not by playlist membership; PLAY is refused with a blocking HOME REQUIRED modal if any assigned axis is not homed; while playing the library slot becomes the square immediate STOP and the playlist stays visible |
| Build hub | Grid & Layout, Boards, Align Motors, Test & Config |
| Grid | Read-only one cell per ball: assigned, free, thermal warning, fault; the grid size is set on Test & Config |
| Nodes | Discovered boards by 6-byte UUID, board ID, online state, running `sw` version, assigned positions, MCU temperature, TMC OTPW/OT, health age |
| Motor | Selected board and axis (assigned axes are green); under each AX button the live position and the stored end-to-end span (turns); board health; HOME, HOME x2, press-and-hold FWD/BACK, STOP; the last double-home span; tap a grid cell to choose the position, then assign/unassign |
| Axis home | 30 board tiles, four per-axis flags (green homed, red failed, yellow homing, blue assigned, grey never homed and unassigned); HOME ALL / HOME ALL x2 / STOP; PWR ON / PWR OFF for all boards, or the board whose tile is selected (tap a tile; tap again/empty tile = all); homes every online board one axis at a time, with no grid assignment required |
| Config | Grid size, test-run drop/speed/gap, serpentine, save/reset/clear, SPIFFS state |
| Connect | Explicit OFF / CONNECT / AP, scan with security and RSSI, password keypad with SHOW/HIDE, service, AP password/rotate/edit, join/browser QR, disconnect reason |
| Service hub | Firmware, CAN scope, Log, System |
| Firmware | Fly node image, panel image from SD, GitHub check/install, fleet upgrade; 30 tiles on one page in 6 × 5 order; board ID, neutral queued, the one yellow Katapult board, green verified, dim excluded; `QUERY ALL`, `UPGRADE ALL OUTDATED`, `UPGRADE SELECTED`, `STOP`, image version/build/source and `n / 30` |
| CAN | Received-frame scope by identifier (raw ID, type, count, last data), TX sent/rejected, RX drops, bus-off state; clear |
| Log | Recent PSRAM log ring, boot count, last watchpoint, last precaution hold, thermal transitions |
| System | Running firmware/build, boot, uptime, capacity, last OTA boot-check result, CAN state, WiFi/IP, online boards, assigned positions, node image, SD counts/free, display timeout (OFF, 30 s, 60 s, 300 s, 1 h), display rotation (0° or 180°) |

The Show player takes one file. The playlist is a staging list, not a gate:
a valid selected animation enables PLAY whether or not it has been added to
the playlist. AppleDouble `._*` files are ignored by the SD scan, so the
first animation is a real `.hbp`.

The Animations screen is the file-selection UI. The SD enumeration and the
HBP2 load/playback backend are implemented: `LOAD SELECTED` starts (or
resumes) `show_player`, which validates the header and every block CRC, copies
the body to PSRAM and streams it. The host harness fills the list with sample
files. The screen reads only from the snapshot.

The CAN scope keeps 256 identifiers: a running show already uses 120
per-motor type-0 IDs plus 30 status IDs, 30 health IDs and the sync ID, and
commissioning and version traffic need headroom on top. Only received frames
are counted.

`QUERY ALL` clears `version_valid`, sends `VERSION_REQ` (type 12) to field
127, waits 2 s and retries only the missing board IDs, up to three attempts.
Boards answer with `VERSION_RSP` (type 13) after `1 ms × (board_id mod 10)`;
the panel keeps the version, build and dirty flag per board
(`motion_streaming_whitepaper.md` §4.5). In-place update is
`katapult_whitepaper.md`: one board at a time, over Katapult. `UPGRADE ALL
OUTDATED` and `UPGRADE SELECTED` use the same `lib/fleet_core` queue and one
yellow tile.
The release identity, the panel image load and the identified board list with
`UPGRADE ALL OUTDATED` are `firmware_release_whitepaper.md`. The host test
order is `firmware_release_tdd.md`. GitHub Releases of that image are created
by the tag workflow in the release paper §1.6.

The Network screen is fed from the snapshot. WiFi is off after reset; CONNECT
joins a selected or stored network and retries without AP fallback; AP is an
explicit upload mode. Actions that need a network are disabled with a reason.
The UI is bilingual. Every user-visible label is a field of the
`lang_strings_t` struct in `lib/lang_core/`, with one English
(`lang_en`, the default) and one Italian (`lang_it`) instance; call sites
read the field from the active copy, so switching is one struct copy. The
Settings screen carries a `LANGUAGE` selector (`en` / `it`) whose choice is
persisted under `ssui`/`lang` in Preferences and restored before any screen
is built at boot; a missing, empty or unknown key is English. A switch
re-applies the recorded labels of the visible screen only and never rebuilds
a screen. The log lines stay English: they are diagnostics, not UI text.
STA connects with modem sleep disabled: with the default power save the panel
missed DNS replies (`EAI_FAIL`) and GitHub closed a stalled asset connection.
The panel is mains powered, so the extra receive time costs nothing.

With WiFi connected to a network and the HTTP service on, `/` serves the SD
animation page in STA mode: the animation list, **STORE ANIMATION** and a
DELETE action per file. `GET /api/animations` returns the JSON list;
`POST /api/animations` uploads one `.hbp`; `POST /api/animations/delete`
removes one file. With no admin hash set the page is open while the service is
explicitly on; setting an admin requires Basic auth. The setup AP remains the
initial network-setup path, not the only file-transfer path.

Commissioning text uses the rules in `Fly_Micro4_addressing.md`. The panel
is the master that sends ASK and ASSIGN. It stores the host map
`(uuid, axis) → position`. The nodes still do not know the grid
position. The checked-in image still persists an 8-byte id; the move to the
6-byte UUID is `katapult_whitepaper.md` §9.

### 7.1 Node health telemetry

Each board sends the type-14 `HEALTH` frame from
`motion_streaming_whitepaper.md` §4.5 at 1 Hz once it has a board ID. The
panel consumes it for display and logging; it is not the fault path. DIAG and
the type-3 status frame (1 Hz heartbeat, sent immediately on a state or fault
change) remain the fast indication.

The node registry carries `mcu_temp_c`, `otpw_mask`, `ot_mask`, `diag_mask`,
`ntc_t0_c`, `ntc_bed_c`, `valid_mask`, `health_seq` and `health_age_ms`.
Presentation:

- Nodes list: `MCU 42 °C`, a TMC aggregate (`OK`, `OTPW`, `OT`) and the health
  age. Show `--` when no health frame has arrived or it is older than 3 s.
  The TMC aggregate is also `--` while `valid_mask` bit 3 is clear, because
  the driver `DRV_STATUS` has not been read.
- Motor detail: per-driver `OTPW`/`OT` and `DIAG` masks, the NTC values when
  `valid_mask` says they are fitted, and the last health age.
- Grid: amber for `OTPW` (thermal warning); `OT` is red/fault.
- Show: a thermal summary (`0 warn`, `max MCU 47 °C`) next to the bus and node
  counts.
- Log: `OTPW`/`OT` transitions with global-timeline timestamps.
- CAN scope: type-14 frames appear like any other received identifier.

A missing health frame is not a fault. The type-3 status frame is the primary
online/fault indication; the health view is read-only and only reflects the
snapshot.

The screen flows are in §9.

---

## 8. What stays out of `esp32gui/`

- The Three.js simulator and the `.anim.json` authoring loop.
- Fly-Micro4 step generation, PIO, and TMC2209 UART. That is `rp2040/`.
- House-panel application code: heater curves, SML power, water model,
  Matter, Telegram.
- A second copy of the CAN ID map or the cubic frame layout.
- Telegram and every `.private` secret. WiFi and network OTA are implemented
  with NVS credentials; the CH9102 UART and the microSD card remain the
  no-network service paths. Network behavior is in `esp32gui_ui_design.md`.

---

## 9. Commissioning and configuration

### 9.1 Workflow

1. **Discover.** The master sends `ASK` (type 11, field 0) every 5 s. A board
   without a board ID answers `DISC` (type 8, field 0) with its 6-byte UUID
   and two zero bytes. The master sends `ASSIGN` (type 10) with the board ID
   in the field and that same payload. A known UUID keeps the board ID it
   had in the host map. This is `Fly_Micro4_addressing.md` §3.
2. **Assign steppers.** The Nodes list shows every discovered board, its
   board ID and how many positions it owns. The Motor screen selects one
   board and one local axis (0–3) and assigns it to a grid position. The map
   is one-to-one: assigning a position removes the position's previous owner
   and any previous position of the same `(uuid, axis)`.  An assignment or
   unassignment is sent to the nodes and written to SPIFFS immediately, so it
   survives a restart without pressing SAVE.
3. **Jog and home.** The Motor screen sends `HOME` (type 5) or `COMMAND`
   (type 4) with a long finite jog (2 m cap) at the configured test speed.
   These are commissioning moves, not playback. The node does not use the cubic
   playback evaluator for them. FWD/BACK start a long jog on press; release
   sends STOP, so the axis runs while the finger stays down and decelerates
   when it lifts. The AXIS HOME screen drives `HOME ALL` across every online
   board, axis 0 to 3 in turn; it is pure axis homing and does not require the
   axis to own a grid position yet. HOME x2 runs
   the double-home span measurement: home to the top, home again from the
   opposite winding, store the endstop-to-endstop turns, move to the bottom
   and report the turns. The panel stores the result in NVS and uses it as the
   search cap for later homes.
4. **Test the cascade.** With every position assigned, `START TEST RUN`
   walks rows from the back to the front. Inside a row the order is
   left→right, and the next row is right→left (serpentine). Each sphere drops
   `test_drop_mm` slowly; the next command follows after the move time plus
   `test_step_delay_ms`. The default is 100 mm at 20 mm/s with a 300 ms gap.
   The run refuses to start if a position has no live board.
5. **Save.** `SAVE TO SPIFFS` writes the grid size, the position map, the
   `(uuid → board_id)` map and the test parameters to `/config.bin`.

The grid is row-major with **row 0 = back** and **column 0 = left**. Position
`p = row × cols + column`. The Fly-Micro4 never learns `p`; it only sees the
motor field from `Fly_Micro4_addressing.md` §2 on motion frames and its
board ID on the housekeeping frames.

### 9.2 Persistent configuration

`/config.bin` on SPIFFS is a packed, CRC32-checked `ss_config_t`:

| Field | Meaning |
|-------|---------|
| `grid_cols`, `grid_rows` | 10 × 10 or 10 × 12 in normal use (`1..12` accepted) |
| `test_drop_mm`, `test_speed_mm_s`, `test_step_delay_ms`, `test_serpentine` | Commissioning cascade |
| `brightness` | 10–100 % (reserved; CH422G backlight is on/off today) |
| `positions[120]` | `assigned`, 6-byte `uuid`, `axis` per grid position |
| `boards[30]` | `uuid → board_id`, so a returning board keeps its motor fields |

A missing or invalid file writes defaults: 10 × 12, 100 mm, 20 mm/s, 300 ms,
serpentine on. The HBP2 playback file remains read-only on SD and is not part
of this store. A card failure or a corrupt block still stops the show, as in
§2.1.

### 9.3 Proposed commissioning frames

The HOME/COMMAND payloads are the commissioning extension defined in
`motion_streaming_whitepaper.md` §4.5 and implemented in `rp2040/`.

```
HOME (type 5), field = board 0–29, exactly 8 bytes:
  [0]      axis mask, bit0 = Drive0 … bit3 = Drive3
  [1]      mode: 0 = normal, 1 = double-home span measurement
  [2]      direction: 0 = firmware default, 1 = +, 2 = −
  [3..4]   u16 search cap in spool turns, little-endian (0 = default)
  [5..7]   zero

SPAN_REPORT (type 1), node → master, exactly 8 bytes:
  [0]      axis 0–3
  [1]      status: 0 = ok
  [2..3]   u16 endstop-to-endstop turns × 100
  [4..7]   i32 accepted search travel in steps

COMMAND (type 4), field = board 0–29 or 127, exactly 8 bytes:
  [0]      op: 1 = UP, 2 = DOWN, 3 = STOP, 4 = ENTER_BOOTLOADER
  [1]      axis mask, bits 0–3
  [2..3]   u16 distance_mm, little-endian
  [4..5]   u16 speed_mm_s, little-endian
  [6]      sequence, wraps at 256
  [7]      zero
```

`ENTER_BOOTLOADER` is sent to one board ID, never to board 31. The distance
and speed bytes are zero. It does not jog: the speed and distance checks
apply to opcodes 1 and 2. The handler is `katapult_whitepaper.md` §6.2.

`STOP` with board 31 and mask `0x0F` is the operational stop-all. It is not
the hardwired E-stop of `FR-MOT-011`. A node must reject an axis mask outside
`0x0F`, a speed outside its precaution range, or a move that leaves the 0–2000 mm
range; it must hold and report a fault rather than clamp.

The panel stores the reported turns per board and axis in NVS. A later normal
HOME sends `ceil(turns)` as `[3..4]`, so the search covers the full excursion
even above the firmware's default cap. If the firmware chooses a different
layout, change this section, `esp32gui/src/commission.cpp` and the node
together. Do not keep two layouts.
