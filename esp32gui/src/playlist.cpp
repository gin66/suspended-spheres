/* playlist.c — see playlist.h.  Pure data flow; no platform dependencies. */

#include "playlist.h"

void playlist_init(playlist_t *pl) {
  if (pl == nullptr) return;
  pl->count = 0;
  pl->cursor = -1;
}

bool playlist_add(playlist_t *pl, int anim) {
  if (pl == nullptr || anim < 0) return false;
  if (pl->count >= PANEL_PLAYLIST_MAX) return false;
  for (int i = 0; i < pl->count; ++i) {
    if (pl->items[i] == anim) return false;  /* already queued */
  }
  pl->items[pl->count++] = (int16_t)anim;
  return true;
}

bool playlist_remove(playlist_t *pl, int anim) {
  if (pl == nullptr) return false;
  int at = -1;
  for (int i = 0; i < pl->count; ++i) {
    if (pl->items[i] == anim) {
      at = i;
      break;
    }
  }
  if (at < 0) return false;
  for (int i = at; i + 1 < pl->count; ++i) pl->items[i] = pl->items[i + 1];
  --pl->count;
  /* Close the gap over the cursor so it still names the same logical item:
   * an item before the current one shifts the cursor left; removing the
   * current item leaves the cursor on the item that closes over the gap. */
  if (pl->count == 0) {
    pl->cursor = -1;
  } else if (at < pl->cursor) {
    --pl->cursor;
  } else if (pl->cursor >= pl->count) {
    pl->cursor = pl->count - 1;
  }
  return true;
}

int playlist_count(const playlist_t *pl) {
  return (pl == nullptr) ? 0 : pl->count;
}

bool playlist_empty(const playlist_t *pl) {
  return (pl == nullptr) || pl->count == 0;
}

int playlist_at(const playlist_t *pl, int i) {
  if (pl == nullptr || i < 0 || i >= pl->count) return -1;
  return pl->items[i];
}

bool playlist_start(playlist_t *pl) {
  if (pl == nullptr || pl->count == 0) return false;
  pl->cursor = 0;
  return true;
}

int playlist_current(const playlist_t *pl) {
  if (pl == nullptr || pl->cursor < 0 || pl->cursor >= pl->count) return -1;
  return pl->items[pl->cursor];
}

int playlist_next(const playlist_t *pl) {
  if (pl == nullptr || pl->cursor < 0 || pl->cursor + 1 >= pl->count) return -1;
  return pl->items[pl->cursor + 1];
}

int playlist_next_or_wrap(const playlist_t *pl, bool cycle) {
  if (pl == nullptr || pl->count == 0 || pl->cursor < 0) return -1;
  if (pl->cursor + 1 < pl->count) return pl->items[pl->cursor + 1];
  return cycle ? pl->items[0] : -1;
}

int playlist_advance(playlist_t *pl, bool cycle) {
  if (pl == nullptr || pl->count == 0) return -1;
  if (pl->cursor < 0) {
    pl->cursor = 0;
    return pl->items[0];
  }
  ++pl->cursor;
  if (pl->cursor >= pl->count) {
    if (!cycle) {
      pl->cursor = -1;  /* exhausted */
      return -1;
    }
    pl->cursor = 0;  /* D5: wrap to the head */
  }
  return pl->items[pl->cursor];
}