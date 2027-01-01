# 83 — SETTINGS_IT: "Ultimo aggiornato" label truncated with hyphen

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_settings_it.png`: in the BUILD card the label
reads "Ultimo aggiornar-" — the it string "Ultimo aggiornamento"
(`lang.key_last_update`, `lib/lang_core/src/lang_core.cpp:416`) does not
fit the label column and is truncated mid-word with a hyphen.

## Suggested fix

Widen the label column on the SYSTEM/BUILD cards, or shorten the it string
(e.g. "Aggiornato il"), so the full label renders.

## Acceptance

`output_settings_it.png`: the label is complete and not hyphen-truncated;
host layout audit clean (lang=it).