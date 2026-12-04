/* lang_core.cpp — the panel UI language table (doc/esp32gui_language_support.md).
 *
 * Static const tables only: tr() is a pointer pick, never an allocation.
 * English is the reference language; the Italian column is filled by the
 * translation task and falls back to English where a key has no entry yet.
 */

#include "lang.h"

#include <stddef.h>
#include <string.h>

namespace {

struct entry_t {
    const char *key;
    const char *en;
    const char *it;
};

/* Every translatable UI literal in esp32gui/ui/ui.cpp.  Keys are the English
 * source text itself, so call sites read tr("HOME REQUIRED") and an unlisted
 * string renders itself (safe fallback, no missing-glyph surprises). */
const entry_t kTable[] = {
    /* Screen titles */
    {"SYSTEM", "SYSTEM", "SYSTEM"},
    {"SERVICE", "SERVICE", "SERVICE"},
    {"BUILD", "BUILD", "BUILD"},
    {"LOG", "LOG", "LOG"},
    {"FIRMWARE", "FIRMWARE", "FIRMWARE"},
    {"CAN SCOPE", "CAN SCOPE", "CAN SCOPE"},
    {"NETWORK", "NETWORK", "NETWORK"},
    {"GRID", "GRID", "GRID"},
    {"GRID & LAYOUT", "GRID & LAYOUT", "GRID & LAYOUT"},
    {"BOARDS", "BOARDS", "BOARDS"},
    {"ALIGN MOTORS", "ALIGN MOTORS", "ALIGN MOTORS"},
    {"AXIS HOME", "AXIS HOME", "AXIS HOME"},
    {"TEST & CONFIG", "TEST & CONFIG", "TEST & CONFIG"},
    {"SUSPENDED SPHERES", "SUSPENDED SPHERES", "SUSPENDED SPHERES"},
    {"NOW PLAYING", "NOW PLAYING", "NOW PLAYING"},
    {"NO ANIMATION", "NO ANIMATION", "NO ANIMATION"},
    {"PLAYLIST", "PLAYLIST", "PLAYLIST"},
    {"LIBRARY", "LIBRARY", "LIBRARY"},
    {"HOME REQUIRED", "HOME REQUIRED", "HOME REQUIRED"},
    {"UPDATING PANEL", "UPDATING PANEL", "UPDATING PANEL"},
};

lang_t s_lang = LANG_EN;

const char *lookup(const entry_t *table, size_t count, lang_t lang,
                   const char *key) {
    for (size_t i = 0; i < count; ++i) {
        if (strcmp(table[i].key, key) == 0) {
            const char *text = (lang == LANG_IT) ? table[i].it : table[i].en;
            return (text != nullptr && text[0] != '\0') ? text : table[i].en;
        }
    }
    return nullptr;
}

}  // namespace

lang_t lang_current(void) { return s_lang; }

lang_t lang_set(lang_t lang) {
    if (lang >= LANG_COUNT) return s_lang;
    s_lang = lang;
    return s_lang;
}

const char *lang_name(lang_t lang) {
    return (lang == LANG_IT) ? "it" : "en";
}

const char *lang_tr(const char *key) {
    if (key == nullptr || key[0] == '\0') return "";
    const char *text = lookup(kTable, sizeof(kTable) / sizeof(kTable[0]),
                              s_lang, key);
    /* Unknown keys render themselves: the UI keeps its source literal for
     * anything not yet in the table, so a missing entry can never blank a
     * label. */
    return (text != nullptr) ? text : key;
}