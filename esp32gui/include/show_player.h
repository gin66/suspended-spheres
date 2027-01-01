/*
 * show_player — the panel's HBP3 playback task.
 *
 * Owns the SD file, the PSRAM body, the master timeline and the CAN burst.
 * It sends window W's type-0 frames about 1 s before T_W, then the type-2
 * sync at T_W - SHOW_SYNC_LEAD_US.  Each frame is addressed by
 * mc_position_field(position) and carries the rolling tag W & 7.  The Fly
 * maps the position to one of its four motors; the panel never touches that
 * map.
 *
 * The task is pinned to core 0 so the LVGL flush on core 1 cannot delay the
 * 121-frame window burst.  Pause is a controlled stop at the last sent
 * window; resume re-anchors the timeline at the next window.
 */

#ifndef SHOW_PLAYER_H
#define SHOW_PLAYER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  SS_SHOW_IDLE = 0,
  SS_SHOW_LOADING,
  SS_SHOW_PLAYING,
  SS_SHOW_PAUSED,
  SS_SHOW_FAULT
} ss_show_state_t;

typedef struct {
  ss_show_state_t state;
  char name[40];
  char error[64];
  uint32_t elapsed_ms;
  uint32_t duration_ms;
  int window;
  int window_count;
  bool cycle;
  int playlist_count;   /* queued items (todo/20 D3) */
  int playlist_pos;     /* 1-based position of the current item; 0 none */
} ss_show_status_t;

/* Create the task.  Valid before the CAN transport is started. */
void show_player_init(void);

/* Load one file and start it.  The path is /sdcard/animations/<name>.
 * Returns false only when the request could not be queued. */
bool show_player_start(const char *path, const char *name, bool cycle);

/* Start a take already encoded as HBP3 bytes (a baked pose).  Takes
 * ownership of `data` only when it returns true.  take_max_um > 0 overrides
 * the PARAM/TAKE extent sent to the boards (0 = use the file range). */
bool show_player_start_buffer(const uint8_t *data, size_t size,
                              const char *name, bool cycle,
                              uint32_t take_max_um);

/* Playlist (todo/20 D3).  The queue is an ordered list of animation-store
 * indexes owned by the show task.  PLAY starts the queue from the head when
 * it is non-empty; otherwise the single selected animation plays.  The queue
 * advances item by item as each stream completes; cycle mode wraps. */
bool show_player_playlist_add(int anim);
bool show_player_playlist_remove(int anim);
bool show_player_start_playlist(void);
bool show_player_playlist_empty(void);

/* Copy the queued animation indexes into out[] (at most cap); returns the
 * total count even when it exceeds cap. */
int show_player_playlist_items(int *out, int cap);

void show_player_pause(void);
bool show_player_resume(void);
void show_player_stop(void);
void show_player_set_cycle(bool on);

/* Bench console only. When set, play skips the stored-span check and the
 * homed-bit check. An unseen node still refuses. Does not write the span
 * store. The default is off, so an ordinary play is unchanged. */
void show_player_bench_open(bool on);

bool show_player_running(void);
bool show_player_playing(void);
void show_player_snapshot(ss_show_status_t *out);

/* Queue a node's rolling-tag miss report; the show task resends the clear
 * (window, position) frames that have not had their sync sent yet. */
void show_player_miss_report(int board_id, uint8_t group,
                             const uint16_t mask[4]);

#ifdef __cplusplus
}
#endif

#endif /* SHOW_PLAYER_H */
