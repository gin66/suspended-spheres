#include "span_store.h"

#include <Arduino.h>
#include <Preferences.h>

#include <cstring>

#include "app_log.h"

namespace {

constexpr int kBoards = 30;
constexpr int kAxes = 4;

uint16_t s_span[kBoards][kAxes];
uint16_t s_span_mm = 2000;
uint16_t s_margin_mm = 10;
uint16_t s_bottom_margin_mm = 20;
bool s_ready = false;

void write_geo() {
  if (!s_ready) return;
  Preferences prefs;
  if (prefs.begin("ssspan", false)) {
    const uint16_t geo[3] = {s_span_mm, s_margin_mm, s_bottom_margin_mm};
    prefs.putBytes("geo", geo, sizeof(geo));
    prefs.end();
  }
}

}  // namespace

void span_store_init(void) {
  std::memset(s_span, 0, sizeof(s_span));
  Preferences prefs;
  if (prefs.begin("ssspan", false)) {
    /* isKey() first: getBytesLength() logs an error for a missing key. */
    if (prefs.isKey("n")) {
      const size_t n = prefs.getBytesLength("n");
      if (n == sizeof(s_span)) {
        prefs.getBytes("n", s_span, sizeof(s_span));
      }
    }
    uint16_t geo[3] = {0, 0, 0};
    if (prefs.isKey("geo")) {
      const size_t gn = prefs.getBytesLength("geo");
      if (gn == sizeof(geo) || gn == 2 * sizeof(uint16_t)) {
        prefs.getBytes("geo", geo, gn);
        if (geo[0] >= 100 && geo[0] <= 4000) s_span_mm = geo[0];
        if (geo[1] <= 100) s_margin_mm = geo[1];
        if (gn == sizeof(geo) && geo[2] <= 1000) s_bottom_margin_mm = geo[2];
      }
    }
    prefs.end();
  }
  s_ready = true;
}

uint16_t span_store_get(int board_id, uint8_t axis) {
  if (!s_ready || board_id < 0 || board_id >= kBoards || axis >= kAxes) {
    return 0;
  }
  return s_span[board_id][axis];
}

uint16_t span_store_span_mm(void) { return s_span_mm; }
uint16_t span_store_margin_mm(void) { return s_margin_mm; }
uint16_t span_store_bottom_margin_mm(void) { return s_bottom_margin_mm; }

void span_store_set_span_mm(uint16_t mm) {
  if (mm < 100 || mm > 4000) return;
  s_span_mm = mm;
  write_geo();
}

void span_store_set_margin_mm(uint16_t mm) {
  if (mm > 100) return;
  s_margin_mm = mm;
  write_geo();
}

void span_store_set_bottom_margin_mm(uint16_t mm) {
  if (mm > 1000) return;
  s_bottom_margin_mm = mm;
  write_geo();
}

int32_t span_store_usable_0p1mm(uint16_t turns_x100, uint16_t circ_0p1mm) {
  if (turns_x100 == 0 || circ_0p1mm == 0) return 0;
  /* One-way full stroke from endstop to bottom: turns/100 · C / 2, in 0.1 mm:
   * turns_x100 · C_0p1 / 200.  The usable stroke is that minus both margins. */
  const int32_t h = (int32_t)turns_x100 * (int32_t)circ_0p1mm / 200;
  const int32_t margins =
      ((int32_t)s_margin_mm + (int32_t)s_bottom_margin_mm) * 10;
  return h - margins;
}

void span_store_set(int board_id, uint8_t axis, uint16_t turns_x100) {
  if (board_id < 0 || board_id >= kBoards || axis >= kAxes) return;
  if (s_span[board_id][axis] == turns_x100) return;
  s_span[board_id][axis] = turns_x100;
  if (!s_ready) return;
  Preferences prefs;
  if (!prefs.begin("ssspan", false)) {
    SS_LOGW("span", "NVS open failed; span not persisted");
    return;
  }
  prefs.putBytes("n", s_span, sizeof(s_span));
  prefs.end();
}
