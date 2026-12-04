/* lang.h — panel UI language selection (doc/esp32gui_language_support.md).
 *
 * A small static string table, shared by the ESP32 firmware UI and the host
 * harness.  No LVGL, no allocation: every translation is a const char *
 * literal in a static table and tr() only picks a pointer.
 */

#ifndef LANG_H
#define LANG_H

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LANG_EN = 0,
    LANG_IT = 1,
    LANG_COUNT
} lang_t;

/* The active language.  Defaults to English. */
lang_t lang_current(void);

/* Set the active language.  Returns the language now active; an unknown
 * value is rejected and the previous language is kept. */
lang_t lang_set(lang_t lang);

/* Short stable name for Preferences ("en"/"it"). */
const char *lang_name(lang_t lang);

/* Translate a key.  Returns the Italian text for LANG_IT when the key has
 * an entry, otherwise the English source text (which also serves unknown
 * keys, so the UI never blanks a label).  Never returns NULL. */
const char *lang_tr(const char *key);

#ifdef __cplusplus
}
#endif

#endif /* LANG_H */