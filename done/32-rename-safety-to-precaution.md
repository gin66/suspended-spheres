# Rename "safety" → "precaution" (installation-protection terminology)

Status: open (reported 28 Dec)
Group: terminology (repo-wide)

## Rule (28 Dec, Jochen)

"Do not call it 'safety', call it 'precaution'. safety may be mixed with harm
to persons, while we deal only with protection of the installation."

- **precaution** = every mechanism that protects the installation (motion
  bounds, axis e-stop, DIAG gates, supply guards, thermal policy …).
- **safety** = reserved for harm to persons. The project claims no
  personal-safety function; the one candidate — the hardwired power removal,
  doc/bring_up_test_spec.md:35 "the only safety function" — is proposed to be
  reworded as installation protection too. Confirm.
- Memory-safety comments ("safe to write", "CAN and config are safe") are not
  installation terminology — keep.

## Scope (measured 28 Dec)

User-visible strings (exactly one):

- lib/fly_loop/src/fly_iterate.cpp:737
  `"safety: emergency stop kind=%s; …"` (todo/15 renamed it from "thermal:")
  → `"precaution: …"`.

Code identifiers:

- `lib/fly_precaution/` → `lib/fly_precaution/` (fly_precaution.h/.cpp,
  `namespace fly_precaution` → `fly_precaution`).
- Includes + target: fly_loop.h/.cpp, fly_iterate.cpp, motion_core.h,
  tmc2209.cpp, tests/CMakeLists.txt, tests/test_fly_precaution.cpp →
  test_fly_precaution.cpp, test_fly_iterate.cpp.
- Test-ID prefix FS* → PR* (check the prefix is free first).

esp32gui (per-hit judgement):

- "PRECAUTION HOLD" state (app_watchdog.cpp:37, main.cpp:143/806, ui.cpp:3451) →
  "PRECAUTION HOLD"? or keep as an internal panel state name — confirm.
- show_player.cpp:154 "remains the safety function"; ui.cpp:1752/3512
  "safety stop"/"safety target" → precaution.
- board_ws7.cpp:426, upgrade_manager.cpp:551: memory-safety comments — keep.

Docs and root:

- doc/: 78 hits — sweep installation-protection "safety" → "precaution"
  (system_requirements.md, bring_up_test_spec.md, RISK.md, whitepapers …).
  Keep any genuine personal-safety reference (flag each one).
- AGENTS.md:12 "remain safe when something fails" → reword (proposal:
  "remain protected when something fails" — confirm).
- todo/*.md sweep (e.g. todo/26 "safety-relevant").
- system_requirements.md is the requirement source of truth (AGENTS.md §3):
  update the text/IDs there first, then sync the citing docs.

## Staging

1. Strings + docs + todo sweep (no behaviour change; host tests must stay
   green — check first whether any test asserts the "safety:" string).
2. Identifier rename (mechanical; host tests + fly_micro4 + esp32can_bench
   builds + host PNG audit).
3. AGENTS.md/README wording + requirement sync.

Order note: land before todo/30 so the new gate strings start as
"precaution:".

## Acceptance

- `grep -rniE '\bsafety\b|\bsafe\b'` (excluding .pio/build) returns only the
  approved exceptions (memory-safety comments, confirmed personal-safety
  references).
- Host tests green; both firmware builds; PNG audit clean.
- system_requirements.md and the citing docs in sync.