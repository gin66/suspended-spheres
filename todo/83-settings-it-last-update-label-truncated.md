# 83 — SETTINGS_IT: "Ultimo aggiornato" label truncated with hyphen

Status: resolved 2027-01-01 — host-verified: the it string is shortened to
"Aggiornato il" (the todo's own suggestion), which fits the 100 px key
column without hyphen truncation in `output_settings_it.png`; layout audit
clean (lang=it, en).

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