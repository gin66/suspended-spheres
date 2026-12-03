#pragma once

#include <stdint.h>

// Per-board, per-axis endstop-to-endstop span from the double-home test.
// Stored in NVS so a normal HOME after a reboot still gets a search cap that
// covers the full winding.  0 means "not measured".

void span_store_init();

// Spool turns × 100.  0 when the board/axis has no stored measurement.
uint16_t span_store_get(int board_id, uint8_t axis);

void span_store_set(int board_id, uint8_t axis, uint16_t turns_x100);

// Global mechanical geometry: one-way usable stroke L in mm, the top margin
// below the endstop and the bottom margin above the bottom stop.  The
// physical range from the endstop is -top .. L+bottom; the animation uses
// 0..L.  These define the homing search cap; the double-home measurement is
// optional/reference.
uint16_t span_store_span_mm(void);
void span_store_set_span_mm(uint16_t mm);
uint16_t span_store_margin_mm(void);
void span_store_set_margin_mm(uint16_t mm);
uint16_t span_store_bottom_margin_mm(void);
void span_store_set_bottom_margin_mm(uint16_t mm);

// Per-motor usable stroke in 0.1 mm from the double-home turns and the drum
// circumference: L = turns × C / 2 − top margin − bottom margin.  Returns 0
// when the span or circumference is unknown (the caller falls back to the
// configured L_min).
int32_t span_store_usable_0p1mm(uint16_t turns_x100, uint16_t circ_0p1mm);
