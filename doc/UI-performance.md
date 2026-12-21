# UI performance — measurements and countermeasures

Panel: Waveshare ESP32-S3-Touch-LCD-7, 800 × 480 RGB565, 16 MHz PCLK,
LVGL 9.2. Host tests and the screen harness do not model this panel's redraw
cost; the numbers below are from the real panel with the bench build
(`SS_BENCH_CONSOLE=1`).

## 1. Measurement hook

The bench console has:

```
press grid|motor|setup|show|config|assign|unassign|home|span|up|down|stop|play
```

`bench_ui_press()` queues the press; the main loop executes it under the LVGL
mutex. The log timestamps four points:

| Log line | Meaning |
|----------|---------|
| `press <name> start +N ms` | command parsed |
| `screen <n> built +N ms` | `ui_show_screen()` finished, including the immediate `ui_update()` of the new screen |
| `press <name> action +N ms` | action returned |
| `lv_task N ms (render pending) flush F/M ms` | one `lv_task_handler()`; `F` partial bands, `M` ms in `draw_bitmap()` |
| `render <label> +N ms` | first completed flush after the change |

`board_ws7_frame_reset()` / `board_ws7_frame_flush_count()` /
`board_ws7_frame_flush_ms()` separate LVGL CPU from display copy time.  The
`flush F/M` field is the per-refresh band count and the total time spent in
`esp_lcd_panel_draw_bitmap()`, not just the last band.

The snapshot task also logs `ui_update N ms` when it exceeds 20 ms.

## 2. What the measurements showed

Early run, before the fixes below:

| Event | Measured |
|-------|----------|
| `ui_update` while another screen was visible | 139–257 ms, one 792 ms spike |
| deferred SPIFFS save | 600–700 ms |
| full-frame display, screen entry | 215–376 ms, 63–65 ms of that in one `draw_bitmap` |
| full-frame, assign update | 237 ms |
| partial display, assign/unassign | 10–39 ms, flush 0–2 ms |
| partial display, screen entry before the canvas work | Show 191 ms, Setup 152 ms, Motor 335–436 ms, Grid 448–530 ms |
| partial display, steady Motor screen before the label/hidden fixes | 25–32 ms per 500 ms snapshot |
| partial display, steady Show screen before the label/hidden fixes | 106–111 ms per 500 ms snapshot |

Interpretation:

- The **config save** was the worst single stall (0.6–0.7 s) and was being
  called from the ASSIGN/UNASSIGN touch handler. It also made two buttons look
  pressed at once because the LVGL loop was blocked.
- `ui_update` was updating **every screen**, visible or not. The hidden Log
  textarea (4 KiB) and hidden lists dominated: 139–257 ms.
- Full-frame mode copies the whole 800 × 480 frame into PSRAM on every
  flush (63–65 ms) even when only one cell changed. Partial mode flushes only
  the invalidated bands (0–2 ms for a one-cell change).
- Full-screen redraws are dominated by LVGL CPU, not the panel copy: the Grid
  and Motor screens take ~300–500 ms to redraw 120 small widgets.

## 3. Final measured result (2026-11-27, panel `0.1.15-local19`)

| Event | Measured |
|-------|----------|
| ASSIGN/UNASSIGN action | 12 ms |
| ASSIGN/UNASSIGN first visible frame | 36 ms |
| deferred config save | 33–90 ms (in-place write) |
| Show steady state | 25–32 ms per 500 ms snapshot |
| Grid → Motor/Config within BUILD | action 3–5 ms, frame 157–185 ms |
| Show ↔ BUILD section change | action 16–19 ms, frame 132–194 ms |
| first Grid/Motor visit | canvas already primed at boot; no 300 ms draw |

The remaining 130–190 ms is the full-screen LVGL render on a section/screen
change. Interaction, assignment, saving and the 500 ms refresh are now fast.
Navigation between screens still costs about 0.15–0.2 s.  Assignments persist
across a reset (verified in the boot log).

## 4. Countermeasures applied

1. **Never write SPIFFS from a touch event.**
   `action_assign_position()` schedules a save 1.5 s after the last change.
   The save runs in the snapshot task, guarded by `s_cfg_mux`; the main loop
   only mutates the config under the same mutex. This removed the stuck
   pressed state and the per-tap freeze.

2. **Update only the visible screen.**
   `ui_update()` is split into `s_screen == UI_SCREEN_*` blocks. Hidden
   screens keep their last content until selected. `ui_show_screen()` then
   calls `ui_update()` once for the new screen, so its first frame is correct
   without waiting for the 500 ms snapshot.

3. **Partial render mode.** `BOARD_WS7_FULL_FRAME=0`. Small changes flush only
   the changed bands; full-frame mode is reserved for a panel where one
   `draw_bitmap` is faster than many bands and the update is always the whole
   screen.

4. **Cache cell styles.** Grid and motor cells only call `lv_obj_set_style_*`
   when the background or border really changes. The old loop repainted all
   120 cells every 500 ms.

5. **Plain objects for the fallback grids.** If a canvas allocation fails,
   motor cells are `lv_obj` with a label and a click callback, not
   `lv_button`, so LVGL does not evaluate button state styles for 120 cells.

6. **Pin the snapshot task to the other core.** The Arduino loop and LVGL run
   on core 1; the snapshot task runs on core 0 so `build_snapshot()` cannot
   time-slice the render loop.

7. **Rebuild the nav rail only when the section changes.** Grid, Motor and
   Config all live in BUILD; switching among them keeps the rail and its
   icons intact.  This removed the rail invalidation and the 4 tab
   allocations from those navigations.

8. **Persist assignments immediately, but quietly.** The map is sent to the
   nodes at once (`commission_sync_posmaps()`), and the SPIFFS write is
   debounced. The board and position map survive a restart without SAVE.
   The write is an in-place `/config.bin` update; CRC still rejects a torn
   record at boot.

9. **Compare before setting label text.** `lv_label_set_text()` invalidates
   before checking the text.  `set_label_text()` / `set_label_text_fmt()`
   compare first, so the 500 ms snapshot no longer repaints every label.

10. **Make `set_hidden()` idempotent.** `lv_obj_add_flag(HIDDEN)` invalidates
    even when the flag is already set.  The Show screen called it on the large
    playlist/library panels every 500 ms, which repainted most of the display.

11. **Use one canvas for dense grids.** The Grid screen and the interactive
    Motor grid are one `lv_canvas` each.  Cells are drawn only when their
    colour or selection changes; navigating to the screen is one image blit
    instead of 120 widget renders.  Motor taps are mapped from the click
    coordinates.  The canvases are primed at boot so the first visit does not
    pay the full draw.

12. **Measure per-frame flush cost.** `lv_task N ms flush F/M ms` separates
    LVGL CPU from the panel copy.  This showed that the remaining Show stall
    was CPU (85 ms) and the panel copy 15–20 ms, which led to the label and
    hidden-flag fixes.

13. **Switch the UI language visible-only.** The EN/IT switch (`lang-06`/
    `lang-07`) re-applies the recorded labels of the visible screen through
    `lang_apply_visible()` and zeroes the snapshot-driven list hashes, then
    runs one `ui_update()`. No screen is deleted or rebuilt, and
    `set_label_text()` still compares first, so only the labels whose text
    actually changes are invalidated. This is a one-off interaction cost, not
    a change to the 500 ms snapshot path.

14. **Compare colours and bar values before setting them.**
    `lv_obj_set_style_*` and `lv_bar_set_value()` invalidate even when the
    value does not change. `set_bg_color()`, `set_border_color()`,
    `set_text_color()` and `set_bar_value()` return first. The Show screen
    was calling them on every 500 ms snapshot, so an idle panel kept flushing.

15. **Two PSRAM framebuffers and a 20-line bounce buffer.** The DMA scans
    internal bounce lines, not PSRAM. A navigation that stalls PSRAM then
    cannot leave the picture shifted: with the bounce removed, the FIFO
    underruns and stream mode never realigns, so each press stepped the
    image further sideways while the touch rail stayed put. The refill
    interrupt copies one bounce from the framebuffer the UI is not writing.
    `ws7_msync` writes the cache back in 256 B pieces. One writeback of a
    whole frame holds the cache across that refill; the refill misses, the
    driver restarts the scan, and the panel flashes. The last band selects
    the finished buffer and waits about two frames (~50 ms, capped at 80 ms)
    before copying the changed rectangle onto the buffer that just left the
    scanout. That wait is included in `flush F/M ms`. Pixel clock stays
    16 MHz. `CONFIG_LCD_RGB_RESTART_IN_VSYNC` stays off.

## 5. Remaining problems and next steps

- **Screen changes remain 130–190 ms.** This is the full-screen LVGL render,
  not the panel copy (flush 29–36 ms). Further gains need a different
  presentation model (for example a cached frame shown while the new screen is
  built) rather than more style caching.
- **The deferred save can still cause a short flash stall.** The in-place
  write is 33–91 ms, but the flash access produced a ~65 ms `lv_task` spike.
  Keep it off the touch path and do not save per tap.
- **Keep the press hook.** It is the only reliable way to separate action
  latency, LVGL CPU and panel copy time on the real hardware.
- **The two canvases use PSRAM** (Grid 512 KiB, Motor 278 KiB). They are
  allocated once at boot; check the PSRAM budget after future UI additions.

## 6. Rules for UI changes

- Never call `config_store_save()` or a long SPIFFS/SD operation from an event
  callback. Schedule it and run it outside the LVGL mutex.
- Do not update hidden screens in the 500 ms snapshot; gate by `s_screen` and
  refresh once on entry.
- Measure with `press` after any layout change. A screen that is fast on the
  host harness can be 0.5 s on the panel.
- Prefer one custom drawing over tens of widgets for dense grids.
- A language switch touches only the recorded labels of the visible screen and
  invalidates the snapshot-driven list hashes. Do not route it through
  `ui_show_screen()` or rebuild any screen.
- Treat full-frame rendering as a whole-screen operation: it is only a win
  when every refresh is a full screen and the panel's per-band cost is worse
  than one copy.

## 7. Novice UI layout measurement (2026-12-21)

The existing bench panel was queried with `press show`, `press grid`,
`press motor`, `press config`, and `press show`. Screen-entry times were
455/464 ms for SHOW, 374 ms for Grid, 384 ms for Motor, and 391 ms for Config;
action times were 4–22 ms. These are above the §3 baseline of 130–190 ms.
The panel reported `image=0 bytes` and `no fly image`, so this measurement is
the existing bench-image baseline, not verification of the final image with an
embedded Fly payload. The final image must be checked again after flashing.
