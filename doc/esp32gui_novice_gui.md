# Panel GUI — novice-friendly proposal

Status: implemented; English and Italian host previews pass the layout audit.
Real-panel press measurements are recorded in `doc/UI-performance.md` §7.

## Goal

Make the Waveshare 7-inch `esp32gui/` panel easier for a first-time operator
without removing the commissioning, diagnostics, network, or firmware paths.
The motion core, CAN protocol, release contract, and persistence format are
unchanged.

## Proposed flow

1. The operator sees a labelled rail: **PLAY**, **BUILD**, **CONNECT**, and
   **SERVICE**. The labels use the existing English/Italian string table.
2. **PLAY** opens the novice SHOW screen: now playing, Play/Pause/Stop, the
   playlist, and a large safety STOP while a show runs.
3. **LIBRARY** opens the existing animation library screen instead of placing
   two lists side by side on SHOW. Invalid files remain excluded from the
   playlist and are still counted by the existing validation logic.
4. **BUILD** retains the numbered commissioning cards. **CONNECT** and
   **SERVICE** retain their existing expert workflows.
5. **NORMAL / EXPERT** is a visible UI-only toggle on SHOW. NORMAL hides the
   diagnostic line; EXPERT shows it. The expert BUILD, CONNECT, SERVICE, and
   LIBRARY screens remain available. The mode is not persisted and does not
   change motion or release behavior.
6. **LANGUAGE** and the EN/IT buttons are available directly on SHOW. The
   selector uses the existing `language_set` action and the existing persisted
   `ssui` / `lang` preference; no new storage or motion behavior is added.

## Layout and performance constraints

- The 800 × 480 panel, 28 px status strip, and 88 px rail stay fixed.
- The rail keeps four targets and adds translated text labels beneath the
  icons; it does not add another navigation destination.
- SHOW keeps one playlist and one transport row. The library is a separate
  screen, so the idle SHOW screen has fewer competing controls.
- The existing visible-only language switch remains: no screen rebuild and no
  hidden-screen updates. Dynamic labels, IDs, CAN values, and log lines remain
  language-independent.
- Host PNGs are generated for both English and Italian. The host layout audit
  must report clean before the proposal is considered complete.
- Real-panel performance must be measured with the bench `press` hook before
  flashing; the host harness does not model panel redraw cost.

## Preview artifacts

The host harness writes `output_*.png` in `esp32gui/host/png/`, including SHOW,
SHOW playing, SHOW expert, LIBRARY, BUILD, SERVICE, SYSTEM, and the network
screens. English and Italian previews use the existing filename suffix
convention. The small EN/IT buttons use explicitly centered labels.
