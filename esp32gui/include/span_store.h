#pragma once

#include <stdint.h>

// Per-board, per-axis endstop-to-endstop span from the double-home test.
// Stored in NVS so a normal HOME after a reboot still gets a search cap that
// covers the full winding.  0 means "not measured".

void span_store_init();

// Spool turns × 100.  0 when the board/axis has no stored measurement.
uint16_t span_store_get(int board_id, uint8_t axis);

void span_store_set(int board_id, uint8_t axis, uint16_t turns_x100);

// Global mechanical geometry: one-way usable stroke L in mm, and the top
// margin below the endstop.  These define the homing search cap; the
// double-home measurement is optional/reference.
uint16_t span_store_span_mm(void);
void span_store_set_span_mm(uint16_t mm);
uint16_t span_store_margin_mm(void);
void span_store_set_margin_mm(uint16_t mm);
