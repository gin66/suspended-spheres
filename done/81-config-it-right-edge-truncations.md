# 81 — CONFIG_IT: unsaved-changes text and reset button truncated

Status: resolved 2027-01-01 — host-verified: reset button widened to 212 px,
CLEAR shifted to 416, and the status label moved beside RUN/STOP with a
360 px width; "MODIFICHE NON SALVATE" and "RIPRISTINA PREDEFINITI" render
fully readable in `output_config_it.png`; layout audit clean (lang=it, en).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_config_it.png`:

1. The amber "MODIFICHE NON SALVATE"
   (`lang.unsaved_changes`, `lib/lang_core/src/lang_core.cpp:448`; set at
   `esp32gui/ui/ui.cpp:4632`) is truncated to "MODIFICHE NON SA" at the
   right screen edge.
2. The "RIPRISTINA PREDEFINITI" button in the mapping card (fixed 170 px
   width, `esp32gui/ui/ui.cpp:2818`) cuts its label at the button edge.

## Suggested fix

Give the unsaved-changes label enough width (or place it on its own line)
so it is not clipped at the screen edge; size the reset button to the it
label.

## Acceptance

`output_config_it.png`: both strings fully readable, nothing on a screen
edge; host layout audit clean (lang=it).