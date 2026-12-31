# Suspended Spheres — English/Italian GUI Language Support

Status: selection confirmed (O1 + O5(b)) and implemented. String struct
(lang-01), Italian strings (lang-02), widget routing (lang-03), the Latin-1
font (lang-04), boot-time persistence (lang-05), the Settings selector
(lang-06), the visible-only switch (lang-07), the host PNG snapshots in both
languages (lang-08) and the documentation updates (lang-09) are done; the
host + firmware rebuild is lang-10. The English is the default and the log
lines stay English.

## Context

The Waveshare 7" show controller (`esp32gui/`) renders every user-visible label in
hard-coded English literals (`ui/ui.cpp`, ~4,435 lines; 529 string literals,
340 distinct). `doc/esp32gui_whitepaper.md` states there is no language switch and
the log is English-only. The device is meant for a mixed-language install (IT/EN),
so the panel UI needs at least English (default) and Italian with a persisted
selector on the Settings screen.

Project rules (AGENTS.md): technical notes live in `doc/`; host layout audit must
stay clean; `ui_update()` must touch only the visible screen; a language switch
must not trigger a full screen rebuild per widget.

## String inventory (verified against the repo)

- **Titles/headers**: screen titles ("SYSTEM", "SERVICE", "BUILD", "LOG", ...) —
  set once at build time via `make_label`/`make_button`/`make_kv`; typically also
  re-set by `ui_update()` when the visible screen is re-entered.
- **Buttons**: uppercase commands ("HOME", "HOME ALL", "DISMISS", "SHOW"/"HIDE",
  "DONE", "CANCEL", "OFF"/"30 s"/"60 s"/"300 s"/"1 h", "0°"/"180°", "ATT", etc.) — build-time, some
  are state-dependent (`"HIDE"` vs `"SHOW"`), so some are updated in `ui_update()`.
- **Hints**: one-line muted descriptions ("build, runtime and display", hub card
  descriptions, display-timeout hints) — build-time.
- **Status strip** (build_status_strip, ~line 1455): "IDLE"/state text +
  title/subtitle updated by `ui_update()` from the snapshot.
- **Snapshot-refreshed labels** (ui_update, ~line 3030): firmware/build IDs,
  uptime, IP, board/position counts, SD/CAN, log lines — produced via
  `set_label_text`/`set_label_text_fmt` with `snprintf` formats; these are
  mostly language-**independent** (numbers, IDs, hex), except status/idle-like
  words and button state labels.
- **CAN-scope table headers** and **log lines** (LOG screen): English-only per
  whitepaper; CAN hex IDs and symbols are language-independent.
- **WiFi modal**: title, key labels (keyboard keys, "DONE"/"CANCEL"), show/hide
  button — mostly build-time, show/hide is state-dependent (updated in `ui_update()`).
- **Hub card titles/descriptions** (build_setup_hub / build_service_hub):
  build-time strings in `items[]` structs.
- **Settings screen** (build_settings, ~line 2717): "SYSTEM"/"BUILD"/"RUNTIME"/
  "DISPLAY" headers, kv keys ("Firmware", "Boot", "Uptime", "Capacity",
  "Last update", "CAN", "WiFi", "IP", "Boards", "Positions", "Node image", "SD"),
  "Backlight off after", "Rotation", preset texts ("OFF", "30 s", "60 s", "300 s",
  "1 h", "0°", "180°") and two long hint paragraphs — build-time; values
  (kv right side) are snapshot-driven.
- **Overlays**: "HOME REQUIRED"/"UPDATING PANEL"/"preparing", "DISMISS" — build-time.
- **Navigation**: icon labels/arrows (LV_SYMBOLs, no text).

Classification:
- (a) translatable: titles, button labels, hub card titles/descriptions, Settings
  BUILD/RUNTIME/DISPLAY keys and hints, hints, status-strip words, overlays,
  WiFi modal labels, hub/screen header hints.
- (b) language-independent: numbers, IDs, CAN hex, symbols, log lines (whitepaper: English-only), preset seconds text (could be adapted, but "OFF"/"30 s" etc. are numeric-ish and harmless to keep).

## Options

| Option | Pros | Cons |
|--------|------|------|
| O1 — static string struct (English/Italian coexist) | One `lang_strings_t` with a named `const char *` per string; `lang_en`/`lang_it` instances and a global `lang` copy. Call sites read `lang.home_required`; a switch is one struct copy — no scan, no allocation, no LVGL changes; partial render preserved (only touched labels are re-set) | Must sweep every string through the struct (~340 literals); per-widget state-dependent labels must re-apply on switch |
| O2 — LVGL translation API (`lv_translations` / `lv_lang`) | Native LVGL mechanism | **Dead end**: LVGL 9.2 removed the translation API (no `LV_USE_TRANSLATION`, no `lv_translation*` anywhere in the vendored sources); host `lv_conf.h` sets 0 |
| O3 — declarative UI description (.ui/.json) | Single source of truth | Massive rewrite of every build_* function; violates "small factories", incompatible with partial-render constraints and layout audit; days of churn |
| O4 — rebuild-on-switch | Simple code | Violates partial-render/visible-only rules; triggers full rebuild + repaint; violates UI-performance.md |
| O5 — font strategy | (a) ASCII-only Italian: zero cost but drops accents (è/à/ò/ù/â/î/ô/û/ñ) — poor Italian; (b) embed Latin-1 font (e.g. Montserrat with unicode range / DejaVu): correct accents, ~+size, one-time; (c) SPIFFS/SD font file: runtime flexibility, OTA/boot risk, font file governance | (a) is the path of least resistance but degrades the Italian UI; (b) best fit; (c) adds failure modes |

Where the selector lives: Settings screen (new "LANGUAGE" entry), persisted via
`s_ui_prefs.putString("lang","en"/"it")`, applied at boot (default English); a
language-switch copies the selected struct into `lang` and re-applies the
visible screen via set_label_text, refreshing only the current screen. Host
harness: PNG snapshot per language + layout audit; UI-performance preserved by
touching only visible-screen labels.

## String struct (implemented)

`lib/lang_core/include/lang.h` defines one large struct whose members are named
`const char *` fields, one per user-visible string:

```c
typedef struct {
    const char *system;
    const char *home_required;
    const char *dismiss;
    /* ... */
} lang_strings_t;

extern const lang_strings_t lang_en;   /* English reference */
extern const lang_strings_t lang_it;   /* Italian */
extern lang_strings_t lang;            /* active copy, defaults to English */
```

Call sites read the field directly, so there is no key map and no lookup scan:

```c
make_label(parent, lang.home_required, &lv_font_montserrat_28, C_TEXT);
```

`lang_set(LANG_IT)` copies `lang_it` into `lang`; that is the entire switch —
no allocation, no LVGL API, and every field stays a static string literal.
Language-independent values (numbers, IDs, CAN hex, log lines, keyboard rows,
SSIDs) are not fields.

## Persistence (implemented)

`esp32gui/src/main.cpp` owns the stored value under the existing `ssui`
Preferences namespace, key `lang`:

- **Boot**: `lang_set(lang_load_persisted())` runs in `setup()` before
  `ui_init()`, so every widget is built with the restored language. The key is
  read with `getString("lang", name, sizeof(name))` and mapped by
  `lang_from_name()`, which returns `LANG_IT` only for `"it"` and `LANG_EN`
  otherwise — a missing key, an empty value or an unknown language is English,
  which is also `lang_core`'s default.
- **Change**: `lang_save_persisted(which)` writes `lang_name(which)` and is
  called only from an explicit operator change (the lang-06 selector), never at
  boot and never from the bench console. Nothing else writes the key.
- **No write at boot**: `lang_load_persisted()` only reads, so a panel that has
  never been switched keeps the English default and issues no NVS write.

## Settings selector (implemented — lang-06)

The Settings header carries a `LANGUAGE` entry (`lang.language`: "LANGUAGE" /
"LINGUA") with two fixed-width buttons, `en` and `it`, built from
`lang_name()`. The active language gets the accent fill in `ui_update()`, the
same treatment as the display-timeout presets. Each button calls
`ui_actions_t::language_set(lang_t)`; on the panel that action
(`action_language_set`) persists via `lang_save_persisted()` and switches via
`lang_set()`, then `on_language_pick()` re-applies the visible screen with
`lang_apply_visible()` — no screen is rebuilt. The host harness
wires the same action to a bare `lang_set()` (it has no Preferences). The
`language` field is covered by `tests/test_lang.cpp`.

## Visible-only switch (implemented — lang-07)

`on_language_pick()` no longer re-enters the screen through
`ui_show_screen()`. Instead `lang_core` exposes `lang_other(text)`: it matches
a string against the EN/IT field table by content and returns the counterpart
in the other language (NULL for non-table text). During the initial `ui_init()`
build every label created through `make_label()`/`make_button()` — and the two
password placeholders — is recorded with its top-level root (screen, overlay,
rail or status strip). A switch then:

1. runs `lang_apply_visible()`, which re-sets only the recorded labels whose
   root is not hidden and whose text matches the table; dynamic text (numbers,
   IDs, names, SSIDs, symbols) never matches and is untouched;
2. zeroes the snapshot-driven list hashes (playlist/library, animations,
   nodes, upgrade, home tiles, WiFi scan) so `ui_update()` rebuilds those
   dynamic lists in the new language;
3. calls `ui_update()` once for the visible screen.

`set_label_text()` still compares before setting, so under the partial render
(`BOARD_WS7_FULL_FRAME=0`) only the bands of labels that actually change are
invalidated; no screen is deleted or rebuilt.

## Selection (confirmed by human)

Selected **O1 (static string struct) with O5(b) (embed a Latin-1-capable font
or a Montserrat-unicode variant)**.

Rationale: a struct of named pointers is the embedded-friendly form — direct
field access, constant static storage, and a language switch that is a single
struct copy. It keeps the partial-render and visible-only constraints, avoids
the dead LVGL translation API and the O3 rewrite, and avoids O4's full-rebuild
storm. (a) is rejected because unaccented Italian is poor; (c) is rejected as
added failure modes. Confirmed by the human — implementation may proceed.

## Todo list (≤ 12) — individual files under doc/todo/

1. lang-01: Add the language string struct (done)
2. lang-02: Add Italian strings (Latin-1 accents; see lang-04) (done)
3. lang-03: Route widget creation through the struct (done)
4. lang-04: Latin-1-capable font (done)
5. lang-05: Persist selection in Preferences ("ssui"/"lang"), default English (done)
6. lang-06: Settings screen LANGUAGE selector (done)
7. lang-07: Apply language switch visible-only (no full rebuild) (done)
8. lang-08: Host PNG snapshots + layout audit for both languages (done)
9. lang-09: Documentation updates (done)
10. lang-10: Host + firmware rebuild

Residual questions for the human:
- Scope of Italian: full UI (incl. Settings) vs EN/IT only for titles/labels.
  Implemented scope is the full UI including Settings; log lines stay English.
