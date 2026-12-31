#ifndef UI_H
#define UI_H

#include "ui_model.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  UI_SCREEN_SHOW = 0,
  UI_SCREEN_GRID,
  UI_SCREEN_NODES,
  UI_SCREEN_MOTOR,
  UI_SCREEN_CONFIG,
  UI_SCREEN_MOTION,
  UI_SCREEN_LOG,
  UI_SCREEN_CAN,
  UI_SCREEN_UPGRADE,
  UI_SCREEN_SETTINGS,
  UI_SCREEN_WIFI,
  UI_SCREEN_SETUP,
  UI_SCREEN_SERVICE,
  UI_SCREEN_HOME_ALL,
  UI_SCREEN_POSE,
  UI_SCREEN_COUNT
} ui_screen_t;

void ui_init(const ui_actions_t *actions);
void ui_update(const ui_snapshot_t *snapshot);
void ui_show_screen(int index);
int ui_current_screen(void);
int ui_selected_axis(void);
int ui_assign_position(void);
void ui_prime_canvases(void);
void ui_debug_open_wifi_modal(int target);
void ui_debug_open_num_modal(int field);

#ifdef __cplusplus
}
#endif

#endif /* UI_H */
