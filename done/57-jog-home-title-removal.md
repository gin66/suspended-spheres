# 56 — Remove the JOG / HOME title from the MOTOR screen jog panel

Status: host-verified 2026-12-30 — implemented: the title is removed and the
jog rows sit fully inside the 344×128 border (panel geometry kept, pad 6);
lang.jog_home is dropped from the struct and all tables (the DISENGAGE key
took its slot). Host PNG harness + layout audit clean in both languages,
./tests/run.sh green, esp32can_bench build clean. HW-verified 2026-12-31 on the bench
(v0.1.121). Closed. Note: the sibling DISENGAGE task rearranged the rows into a 3x2 grid plus
a full-height DISENGAGE column (v0.1.122) — three 100x46 rows never fit
inside the 128 px border.

Group: esp32gui-ui (ALIGN MOTORS / commissioning screen)

## Requirement

- Remove the `JOG / HOME` panel title from the MOTOR screen jog panel
  (`build_motor`, `esp32gui/ui/ui.cpp:2211`).
- Give the freed vertical space to the two button rows so that both rows
  sit fully inside the panel border. The lower row (UP / DOWN / STOP) is
  currently cut by the border.
- Keep the panel geometry (344×128 at (356, 80)): it must stay aligned
  with the axis panel beside it and keep the 8 px gap to the assign panel
  below, which starts at y=216.
- Button size (100×46) and the six actions (CLEAR, HOME, HOME x2, UP,
  DOWN, STOP) are unchanged.
- Verification is the host PNG harness plus its layout audit; no flashing
  without an explicit request.

## Current state

- Jog panel: `make_panel(s, 356, 80, 344, 128)`
  (`esp32gui/ui/ui.cpp:2211`). `make_panel` (`esp32gui/ui/ui.cpp:425`)
  sets border width 1 and `pad_all = 12`, so child coordinates are offset
  by 13 px from the panel origin.
- Title: `make_label(jog, lang.jog_home, &lv_font_ss_montserrat_14,
  C_MUTED)` at `esp32gui/ui/ui.cpp:2212` — the only use of `lang.jog_home`.
- Row 1 (CLEAR / HOME / HOME x2) at y=26, row 2 (UP / DOWN / STOP) at
  y=78, buttons 100×46 (`esp32gui/ui/ui.cpp:2219-2240`). Row 2 bottom =
  78 + 46 + 13 = 137 > 128, i.e. cut by the border by ~9 px. Visible in
  `esp32gui/host/png/output_motor.png`.
- The host layout audit (`esp32gui/host/src/main.cpp:446`) only flags
  widget overlap and display/rail overflow; a clip inside a panel passes
  it, so the rebuilt PNGs are the verification, not the audit alone.
- `lang.jog_home` is declared at `lib/lang_core/include/lang.h:120` and
  appears in four positional tables in `lib/lang_core/src/lang_core.cpp`:
  `lang_en` (:109), `lang_it` (:344), the global `lang` initializer
  (:579) and `lang_pairs` (:821). If the key is dropped, all four places
  must stay aligned; the `/* jog_home */` comments are the guard and
  `tests/test_lang.cpp` would not catch a misalignment.

## Work

1. **Remove the title.** Delete the `make_label(jog, lang.jog_home, ...)`
   line in `build_motor`.
2. **Reposition the rows** so both fit inside the border. Recommended:
   reduce the jog panel's own padding (`lv_obj_set_style_pad_all(jog, 6,
   0)`, child offset becomes 7) and place the rows at y=6 and y=62 —
   absolute margins 13 px top and bottom, 10 px between the rows.
   Alternative: keep `pad_all = 12` and place the rows at y=3 and y=53
   (margins 3/3, gap 4 inside the content area). Do not grow the panel
   beyond 136 tall or it collides with the assign panel at y=216.
3. **Drop the now-dead `lang.jog_home` key** from `lang.h` and from all
   four positional tables in `lang_core.cpp`, keeping field order aligned
   (verify by counting entries per table against the struct and by
   running `./tests/run.sh`). Leaving the key as dead text is acceptable
   only if the tables are not touched; removing it is preferred so the
   language tables carry no unused strings.
4. **Rebuild and review the screens:**
   ```sh
   cmake -S esp32gui/host -B esp32gui/host/build
   cmake --build esp32gui/host/build
   ./esp32gui/host/build/esp32gui_host esp32gui/host/png
   ```
   Review `output_motor.png` and `output_motor_it.png`: both button rows
   fully inside the border, no overlap, layout audit clean.
5. Run `./tests/run.sh` because `lib/lang_core` is shared code.