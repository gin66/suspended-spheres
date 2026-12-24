/*
 * playlist — the panel's ordered animation queue (todo/20 Phase D).
 *
 * Pure data flow: no SD, no CAN, no FreeRTOS, no LVGL.  The show player
 * drives it with feed events and acts on its answers; the host tests exercise
 * the same code (tests/test_playlist.cpp).
 *
 * The queue is an ordered list of animation-store indexes.  The player plays
 * them in order; when the current item's data is fully sent and the Flays
 * report finished (D4), the player advances.  Cycle mode wraps to the first
 * item after the last (D5).  While the current item plays, next() names the
 * item to prefill.
 */

#ifndef PANEL_PLAYLIST_H
#define PANEL_PLAYLIST_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PANEL_PLAYLIST_MAX 32

typedef struct {
  int16_t items[PANEL_PLAYLIST_MAX];  /* animation indexes, in play order */
  int16_t count;                      /* number of items */
  int16_t cursor;                     /* index of the current item; -1 none */
} playlist_t;

void playlist_init(playlist_t *pl);

/* Append an animation index.  False when the queue is full or the index is
 * already queued (a ball may appear in the queue only once). */
bool playlist_add(playlist_t *pl, int anim);

/* Remove an animation index.  True when it was queued.  The cursor follows
 * the removed item (the queue closes over the gap). */
bool playlist_remove(playlist_t *pl, int anim);

int playlist_count(const playlist_t *pl);
bool playlist_empty(const playlist_t *pl);

/* The animation index at queue position i, or -1 when out of range. */
int playlist_at(const playlist_t *pl, int i);

/* Start from the head of the queue: cursor = 0.  False when empty. */
bool playlist_start(playlist_t *pl);

/* The animation index currently playing, or -1 when the queue is exhausted
 * or not started. */
int playlist_current(const playlist_t *pl);

/* The animation index after the current one (the prefill target), or -1 when
 * there is none (end of queue, or cycle will wrap — use playlist_next_or_wrap
 * for the wrap case). */
int playlist_next(const playlist_t *pl);

/* Like playlist_next, but in cycle mode the item after the last is the first
 * (D5).  -1 only when the queue is empty or not started. */
int playlist_next_or_wrap(const playlist_t *pl, bool cycle);

/* Advance past the current item — call only when the current item's data is
 * fully sent and the Flays report finished (D4).  Returns the new current
 * animation index, or -1 when the queue is exhausted (no cycle) or empty.
 * In cycle mode it wraps to the head after the last item. */
int playlist_advance(playlist_t *pl, bool cycle);

#ifdef __cplusplus
}
#endif

#endif /* PANEL_PLAYLIST_H */