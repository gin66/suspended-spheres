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
bool s_ready = false;

}  // namespace

void span_store_init(void) {
  std::memset(s_span, 0, sizeof(s_span));
  Preferences prefs;
  if (prefs.begin("ssspan", true)) {
    const size_t n = prefs.getBytesLength("n");
    if (n == sizeof(s_span)) {
      prefs.getBytes("n", s_span, sizeof(s_span));
    }
    uint16_t geo[2] = {0, 0};
    if (prefs.getBytes("geo", geo, sizeof(geo)) == sizeof(geo)) {
      if (geo[0] >= 100 && geo[0] <= 4000) s_span_mm = geo[0];
      if (geo[1] <= 100) s_margin_mm = geo[1];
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

void span_store_set_span_mm(uint16_t mm) {
  if (mm < 100 || mm > 4000) return;
  s_span_mm = mm;
  if (!s_ready) return;
  Preferences prefs;
  if (prefs.begin("ssspan", false)) {
    const uint16_t geo[2] = {s_span_mm, s_margin_mm};
    prefs.putBytes("geo", geo, sizeof(geo));
    prefs.end();
  }
}

void span_store_set_margin_mm(uint16_t mm) {
  if (mm > 100) return;
  s_margin_mm = mm;
  if (!s_ready) return;
  Preferences prefs;
  if (prefs.begin("ssspan", false)) {
    const uint16_t geo[2] = {s_span_mm, s_margin_mm};
    prefs.putBytes("geo", geo, sizeof(geo));
    prefs.end();
  }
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
