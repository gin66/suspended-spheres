# 84 — WIFI CONNECTED_IT: hint text truncated at card right edge

Status: open. Host PNG audit 2027-01-01 (it render, harness at HEAD).

Group: panel UI / layout

## Observed

`esp32gui/host/png/output_wifi_connected_it.png`: under the SELEZIONATA
card the hint "COLLEGA per i download; AP per il caricamento via browser."
(`lang.hint_connect_ap`, `lib/lang_core/src/lang_core.cpp:409`) is cut at
the card right edge to "…via brows". Minor: the SSID list's last row is
sliced at the card bottom (scrollable list, no fade/scroll affordance).

## Suggested fix

Let the hint wrap to two lines inside the card or give it the full card
width; optionally add a scroll affordance to the SSID list.

## Acceptance

`output_wifi_connected_it.png`: hint fully readable inside the card; host
layout audit clean (lang=it).