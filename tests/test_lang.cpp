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
    ASSERT(strcmp(lang.key_rotation, "Rotazione") == 0);
    /* Language-independent strings stay verbatim in both languages. */
    ASSERT(strcmp(lang.fmt_seconds, "%lu s") == 0);
    ASSERT(strcmp(lang.fmt_fw_info, "fw %s  %s %s  boot %lu  %lus") == 0);
    ASSERT(lang_set(LANG_EN) == LANG_EN);
    ASSERT(lang_current() == LANG_EN);
    ASSERT(strcmp(lang.home_required, "HOME REQUIRED") == 0);
    ASSERT(strcmp(lang.key_rotation, "Rotation") == 0);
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

LANG_TEST(test_lang_it_accents) {
    /* lang-04: the Italian table uses real Latin-1 accents, not "e'".
     * The embedded font carries these glyphs (esp32gui/fonts). */
    ASSERT(strstr(lang_it.motor_not_homed, "è") != nullptr);
    ASSERT(strstr(lang_it.motor_not_homed, "e'") == nullptr);
    ASSERT(strstr(lang_it.fmt_board_not_homed, "è") != nullptr);
    ASSERT(strstr(lang_it.speed_mm_s, "ità") != nullptr);
    ASSERT(strstr(lang_it.hint_test_config, "velocità") != nullptr);
    ASSERT(strstr(lang_it.hint_wifi_off, "finché") != nullptr);
    ASSERT(strstr(lang_it.hint_ap_upload, "modalità") != nullptr);
    ASSERT(strcmp(lang_it.key_capacity, "Capacità") == 0);
    ASSERT(strcmp(lang_it.mode, "MODALITÀ") == 0);
    /* The apostrophe in "l'alimentazione" stays a real apostrophe. */
    ASSERT(strstr(lang_it.hint_no_power_off, "l'alimentazione") != nullptr);
    return 0;
}

LANG_TEST(test_lang_name) {
    ASSERT(strcmp(lang_name(LANG_EN), "en") == 0);
    ASSERT(strcmp(lang_name(LANG_IT), "it") == 0);
    return 0;
}

LANG_TEST(test_lang_language_field) {
    /* lang-06: the Settings selector label exists in both languages. */
    ASSERT(strcmp(lang_en.language, "LANGUAGE") == 0);
    ASSERT(strcmp(lang_it.language, "LINGUA") == 0);
    ASSERT(lang.language != nullptr);
    ASSERT(lang.language[0] != '\0');
    return 0;
}

LANG_TEST(test_lang_disengage) {
    /* The ALIGN MOTORS DISENGAGE button label exists in both languages and
     * resolves as a table pair, so the visible-only switch re-applies it. */
    ASSERT(strcmp(lang_en.disengage, "DISENGAGE") == 0);
    ASSERT(strcmp(lang_it.disengage, "DISATTIVA") == 0);
    ASSERT(strcmp(lang.disengage, "DISENGAGE") == 0);
    const int idx = lang_pair_index("DISENGAGE");
    ASSERT(idx >= 0);
    ASSERT(strcmp(lang_pair_text(idx, LANG_EN), "DISENGAGE") == 0);
    ASSERT(strcmp(lang_pair_text(idx, LANG_IT), "DISATTIVA") == 0);
    lang_set(LANG_IT);
    ASSERT(strcmp(lang.disengage, "DISATTIVA") == 0);
    lang_set(LANG_EN);
    ASSERT(strcmp(lang.disengage, "DISENGAGE") == 0);
    return 0;
}

LANG_TEST(test_lang_pair_table_covers_every_field) {
    /* lang_pairs must carry exactly one (en, it) entry per struct field: a
     * field added to lang_strings_t without its pair leaves the
     * visible-only switch unable to re-apply labels built from it, and a
     * pair without a field is dead text.  The positional en/it tables keep
     * their field order (the trailing name comments are the guard); this
     * count is the mechanical check that no table grew out of step. */
    int count = 0;
    while (lang_pair_text(count, LANG_EN) != nullptr) ++count;
    const size_t fields = sizeof(lang_strings_t) / sizeof(lang.system);
    ASSERT((size_t)count == fields);
    return 0;
}

LANG_TEST(test_lang_other) {
    /* lang-07: the visible-only switch matches a label's text against the
     * table and re-applies the other language's string. */
    ASSERT(lang_other("HOME REQUIRED") != nullptr);
    ASSERT(strcmp(lang_other("HOME REQUIRED"), "HOME NECESSARIO") == 0);
    ASSERT(strcmp(lang_other("DISMISS"), "CHIUDI") == 0);
    ASSERT(strcmp(lang_other("CHIUDI"), "DISMISS") == 0);
    ASSERT(strcmp(lang_other("NORMAL"), "NORMALE") == 0);
    /* The withdrawn NORMAL/EXPERT mode pair is no longer a table string. */
    ASSERT(lang_other("ESPERTO") == nullptr);
    /* Dynamic text, symbols and numbers are not table strings. */
    ASSERT(lang_other(nullptr) == nullptr);
    ASSERT(lang_other("") == nullptr);
    ASSERT(lang_other("10") == nullptr);
    ASSERT(lang_other("▶") == nullptr);
    ASSERT(lang_other("my-animation.hbp") == nullptr);
    /* A field with identical text in both languages stays itself. */
    const char *same = lang_other(lang_it.fmt_seconds);
    ASSERT(same != nullptr);
    ASSERT(strcmp(same, lang_it.fmt_seconds) == 0);
    return 0;
}

LANG_TEST(test_lang_pair_index_roundtrip) {
    /* The visible-only switch resolves a recorded label by pair index in the
     * CURRENT language.  Resolving must be direction-independent: a label built
     * in English, switched to Italian and back again (and the reverse boot),
     * must give each language's string on every pass.  A toggle-relative
     * lookup against creation-time text returned Italian both times, which is
     * why switching back to English only worked after a reset. */
    ASSERT(lang_pair_index(nullptr) == -1);
    int idx = lang_pair_index("HOME REQUIRED"); /* built in English */
    ASSERT(idx >= 0);
    lang_set(LANG_IT);
    const char *it = lang_pair_text(idx, LANG_IT);
    ASSERT(it != nullptr && strcmp(it, "HOME NECESSARIO") == 0);
    lang_set(LANG_EN); /* back again, without rebuilding */
    const char *en = lang_pair_text(idx, LANG_EN);
    ASSERT(en != nullptr && strcmp(en, "HOME REQUIRED") == 0);
    /* Same pair resolved from its Italian side (booting in Italian). */
    int idx_it = lang_pair_index("HOME NECESSARIO");
    ASSERT(idx_it == idx);
    ASSERT(strcmp(lang_pair_text(idx_it, LANG_EN), "HOME REQUIRED") == 0);
    ASSERT(strcmp(lang_pair_text(idx_it, LANG_IT), "HOME NECESSARIO") == 0);
    /* Non-table text and out-of-range indices do not resolve. */
    ASSERT(lang_pair_index("10") == -1);
    ASSERT(lang_pair_text(-1, LANG_EN) == nullptr);
    lang_set(LANG_EN); /* restore default for subsequent tests */
    return 0;
}

LANG_TEST(test_lang_from_name) {
    /* lang-05: the persisted "ssui"/"lang" value is the lang_name() string.
     * Reading it back must round-trip, and anything else is English. */
    ASSERT(lang_from_name(lang_name(LANG_EN)) == LANG_EN);
    ASSERT(lang_from_name(lang_name(LANG_IT)) == LANG_IT);
    ASSERT(lang_from_name("en") == LANG_EN);
    ASSERT(lang_from_name("it") == LANG_IT);
    ASSERT(lang_from_name(nullptr) == LANG_EN);
    ASSERT(lang_from_name("") == LANG_EN);
    ASSERT(lang_from_name("de") == LANG_EN);
    ASSERT(lang_from_name("IT") == LANG_EN);
    return 0;
}
