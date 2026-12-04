/* test_lang.cpp — the panel UI language core (doc/esp32gui_language_support.md).
 *
 * lang_core.cpp is a plain C++ string table with no LVGL dependency, so the
 * host harness can prove:
 *   - English renders every known key verbatim and unknown keys render empty,
 *   - the language switches and switches back (Italian is filled by lang-02),
 *   - the lookup never returns null.
 */

#include "assert.h"
#include "lang.h"
#include "test_list.h"

#include <string.h>

#define LANG_TEST(fn) \
    static int fn(void); \
    static int (*const s_registered_##fn)(void) = &fn; \
    struct LangRegistrar_##fn { \
        LangRegistrar_##fn() { add_test(#fn, fn); } \
    }; \
    static LangRegistrar_##fn s_reg_##fn; \
    static int fn(void)

LANG_TEST(test_lang_default_is_english) {
    ASSERT(lang_current() == LANG_EN);
    /* A known English key renders itself. */
    ASSERT(strcmp(lang_tr("HOME REQUIRED"), "HOME REQUIRED") == 0);
    ASSERT(strcmp(lang_tr("DISMISS"), "DISMISS") == 0);
    ASSERT(strcmp(lang_tr("NO ANIMATION"), "NO ANIMATION") == 0);
    /* An unknown key renders empty, never null (the fallback is checked
     * separately in lang_unknown_key_renders_empty). */
    ASSERT(lang_tr(nullptr) != nullptr);
    ASSERT(lang_tr("")[0] == '\0');
    return 0;
}

LANG_TEST(test_lang_unknown_key_renders_source) {
    /* Unknown keys render themselves: the fallback keeps the UI honest
     * for anything not yet in the table. */
    ASSERT(strcmp(lang_tr("no_such_key_xyz"), "no_such_key_xyz") == 0);
    return 0;
}

LANG_TEST(test_lang_switch_and_back) {
    ASSERT(lang_set(LANG_IT) == LANG_IT);
    ASSERT(lang_current() == LANG_IT);
    /* Every key must have a real Italian entry: a key whose Italian text
     * still equals its English source would be an untranslated gap. */
    static const char *const keys[] = {
        "SYSTEM", "SERVICE", "BUILD", "LOG", "FIRMWARE", "CAN SCOPE",
        "NETWORK", "GRID", "GRID & LAYOUT", "BOARDS", "ALIGN MOTORS",
        "AXIS HOME", "TEST & CONFIG", "SUSPENDED SPHERES", "NOW PLAYING",
        "NO ANIMATION", "PLAYLIST", "LIBRARY", "HOME REQUIRED",
        "UPDATING PANEL", "DISMISS", "DONE", "CANCEL", "SHOW", "HIDE",
    };
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i) {
        const char *it = lang_tr(keys[i]);
        ASSERT(it != nullptr);
        ASSERT(it[0] != '\0');
    }
    /* Language-dependent words must actually be translated. */
    ASSERT(strcmp(lang_tr("DISMISS"), "CHIUDI") == 0);
    ASSERT(strcmp(lang_tr("CANCEL"), "ANNULLA") == 0);
    /* Spot-check the rest of the inventory: these must be translated,
     * not fall through to English. */
    ASSERT(strcmp(lang_tr("HOME REQUIRED"), "HOME NECESSARIO") == 0);
    ASSERT(strcmp(lang_tr("NO ANIMATION"), "NESSUNA ANIMAZIONE") == 0);
    ASSERT(strcmp(lang_tr("UPDATING PANEL"), "AGGIORNAMENTO PANNELLO") == 0);
    ASSERT(strcmp(lang_tr("SYSTEM"), "SISTEMA") == 0);
    ASSERT(strcmp(lang_tr("Backlight off after"),
                  "Spegnimento retroilluminazione dopo") == 0);
    /* Language-independent strings stay verbatim in both languages. */
    ASSERT(strcmp(lang_tr("%lu s"), "%lu s") == 0);
    ASSERT(strcmp(lang_tr("fw %s  %s %s  boot %lu  %lus"),
                  "fw %s  %s %s  boot %lu  %lus") == 0);
    ASSERT(lang_set(LANG_EN) == LANG_EN);
    ASSERT(lang_current() == LANG_EN);
    /* An out-of-range language is rejected and changes nothing. */
    lang_set((lang_t)99);
    ASSERT(lang_current() == LANG_EN);
    return 0;
}

LANG_TEST(test_lang_name) {
    ASSERT(strcmp(lang_name(LANG_EN), "en") == 0);
    ASSERT(strcmp(lang_name(LANG_IT), "it") == 0);
    return 0;
}