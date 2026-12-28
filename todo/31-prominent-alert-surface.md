# OT / missing board / DIAG missing must be a prominent alert (banner or tappable top-bar item)

Status: open (reported 28 Dec)
Group: panel-ui (esp32gui UI)

## Requested (28 Dec, Jochen)

- "over temperature or missing board … shall be prominently be present as a
  banner or tappable top bar item"
- "same DIAG missing" — the DIAG-missing/suspect condition joins the same
  alert.

## Current surfaces (measured 28 Dec — none prominent)

- BOARDS row: per-board health `N°C TMC OT|OTPW|OK|--` (ui.cpp:3790-3800);
  the selected-node detail appends `SUSPECT 0x%x` (ui.cpp:3895-3899,
  todo/15). Visible only on that screen, per board.
- LOG screen: the app_log ring (SS_LOG* lines; commission logs OT/OTPW mask
  transitions, commission.cpp:484-489).
- CAN scope screen: raw frames. Panel console (bench): status/query/can/press.
- An OT or a missing board is silent unless the operator is on the right
  screen looking at the right row.

## Conditions and severity (proposal)

| Condition | Source (snapshot field) | Severity |
|---|---|---|
| OT on any axis | `ot_mask != 0` | error (red) |
| OTPW | `otpw_mask != 0` | warn (amber) |
| Board missing/offline | assigned/seen board with `online == false`, `health_age_ms > 3000`, or `!status_seen` | error (red) |
| DIAG missing/suspect | `diag_suspect_mask != 0` (todo/15; gates motion per todo/30) | error (red) |

## Design (proposal — confirm before implementing)

- **Tappable top-bar item (recommended).** The status strip
  (`build_status_strip`, ui.cpp:1651; 800×28, title left, link label right)
  gains a centre alert chip, hidden while no condition is active. Text e.g.
  `OT b2 · OFFLINE b0,b3 · DIAG b1`, coloured by highest severity; tap →
  BOARDS screen with the first offending board selected.
- Alternative: full-width banner strip under the status bar when active —
  more prominent, but it shifts every screen's content (layout churn;
  todo/22 flicker territory) or eats strip space permanently.
- Data path: `build_snapshot` (main.cpp) computes the alert summary from the
  node table (fields already in the snapshot) into new snapshot fields;
  `ui_update` draws/clears the chip only when the summary text or severity
  changes (compare-before-set, UI-performance.md §4.9/§4.14). No new polling.
- Bilingual: alert strings in lang_core (EN/IT), applied via
  `lang_apply_visible` (UI-performance.md §4.13).

## Acceptance

- An OT, a missing board, or a DIAG suspect is visible from every screen
  without navigating.
- Tapping the alert opens BOARDS with the offending board selected (or the
  banner equivalent).
- The alert clears when the condition clears, without a screen rebuild.
- Host PNG audit clean in both states (alert + normal); `press` timing on the
  real panel after the change (UI-performance.md §6).
- Bilingual labels verified in both languages.

## Open

- Banner vs tappable top-bar item (recommendation: top-bar item; either was
  allowed).
- Exact alert text format and the per-board enumeration limit (a 28 px strip).
- Should OTPW alone raise the chip (warn), or stay silent until OT?