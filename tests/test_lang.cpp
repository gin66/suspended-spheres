/* test_lang.cpp — the panel UI language struct (doc/esp32gui_language_support.md).
 *
 * lang_core.cpp is a plain C++ struct of const char pointers with no LVGL
 * dependency, so the host harness can prove:
 *   - `lang` starts as the English strings,
 *   - lang_set() copies the Italian struct into it and back,
 *   - every field is a real, non-empty pointer,
 *   - an out-of-range language is rejected and changes nothing.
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
    ASSERT(strcmp(lang.home_required, "HOME REQUIRED") == 0);
    ASSERT(strcmp(lang.dismiss, "DISMISS") == 0);
    ASSERT(strcmp(lang.no_animation, "NO ANIMATION") == 0);
    ASSERT(strcmp(lang.system, "SYSTEM") == 0);
    return 0;
}

LANG_TEST(test_lang_switch_and_back) {
    ASSERT(lang_set(LANG_IT) == LANG_IT);
    ASSERT(lang_current() == LANG_IT);
    /* The switch is a struct copy: the fields now read Italian. */
    ASSERT(strcmp(lang.dismiss, "CHIUDI") == 0);
    ASSERT(strcmp(lang.cancel, "ANNULLA") == 0);
    ASSERT(strcmp(lang.home_required, "HOME NECESSARIO") == 0);
    ASSERT(strcmp(lang.no_animation, "NESSUNA ANIMAZIONE") == 0);
    ASSERT(strcmp(lang.updating_panel, "AGGIORNAMENTO PANNELLO") == 0);
    ASSERT(strcmp(lang.system, "SISTEMA") == 0);
    ASSERT(strcmp(lang.key_backlight_off_after,
                  "Spegnimento retroilluminazione dopo") == 0);
    /* Language-independent strings stay verbatim in both languages. */
    ASSERT(strcmp(lang.fmt_seconds, "%lu s") == 0);
    ASSERT(strcmp(lang.fmt_fw_info, "fw %s  %s %s  boot %lu  %lus") == 0);
    ASSERT(lang_set(LANG_EN) == LANG_EN);
    ASSERT(lang_current() == LANG_EN);
    ASSERT(strcmp(lang.home_required, "HOME REQUIRED") == 0);
    /* An out-of-range language is rejected and changes nothing. */
    lang_set((lang_t)99);
    ASSERT(lang_current() == LANG_EN);
    ASSERT(strcmp(lang.home_required, "HOME REQUIRED") == 0);
    return 0;
}

LANG_TEST(test_lang_fields_present) {
    /* The struct is a fixed layout; every named field must point at text.
     * A null or empty field would blank a label on the panel. */
    const char *const fields[] = {
        lang.system, lang.service, lang.build, lang.log, lang.network,
        lang.grid, lang.boards_title, lang.home_all, lang.show, lang.hide,
        lang.done, lang.cancel, lang.play, lang.pause, lang.stop,
        lang.home_required, lang.updating_panel, lang.dismiss,
        lang.key_firmware, lang.key_backlight_off_after, lang.fmt_can_status,
        lang.fmt_fw_info, lang.fmt_time,
    };
    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i) {
        ASSERT(fields[i] != nullptr);
        ASSERT(fields[i][0] != '\0');
    }
    return 0;
}

LANG_TEST(test_lang_name) {
    ASSERT(strcmp(lang_name(LANG_EN), "en") == 0);
    ASSERT(strcmp(lang_name(LANG_IT), "it") == 0);
    return 0;
}
