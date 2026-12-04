/* lang_core.cpp — the panel UI language table (doc/esp32gui_language_support.md).
 *
 * Static const tables only: tr() is a pointer pick, never an allocation.
 * English is the reference language; every translatable UI literal in
 * esp32gui/ui/ui.cpp has an entry, and the Italian column is filled by the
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
 * string renders itself (safe fallback, no missing-glyph surprises).
 *
 * Language-independent text (numbers, IDs, CAN hex, log lines, preset
 * seconds, keyboard rows, SSIDs, URLs) is deliberately not listed: those
 * strings stay in their source language by design (whitepaper). */
const entry_t kTable[] = {
    /* ── Screen titles / headers ─────────────────────────────────────── */
    {"SYSTEM", "SYSTEM", "SISTEMA"},
    {"SERVICE", "SERVICE", "SERVIZIO"},
    {"BUILD", "BUILD", "COSTRUZIONE"},
    {"LOG", "LOG", "LOG"},
    {"FIRMWARE", "FIRMWARE", "FIRMWARE"},
    {"CAN SCOPE", "CAN SCOPE", "ANALISI CAN"},
    {"NETWORK", "NETWORK", "RETE"},
    {"GRID", "GRID", "GRIGLIA"},
    {"GRID & LAYOUT", "GRID & LAYOUT", "GRIGLIA E LAYOUT"},
    {"BOARDS", "BOARDS", "SCHEDA"},
    {"ALIGN MOTORS", "ALIGN MOTORS", "ALLINEA MOTORI"},
    {"AXIS HOME", "AXIS HOME", "HOME ASSI"},
    {"TEST & CONFIG", "TEST & CONFIG", "TEST E CONFIG"},
    {"SUSPENDED SPHERES", "SUSPENDED SPHERES", "SFERE SOSPESI"},

    /* ── Show screen ─────────────────────────────────────────────────── */
    {"NOW PLAYING", "NOW PLAYING", "IN RIPRODUZIONE"},
    {"NO ANIMATION", "NO ANIMATION", "NESSUNA ANIMAZIONE"},
    {"PLAYLIST", "PLAYLIST", "PLAYLIST"},
    {"LIBRARY", "LIBRARY", "LIBRERIA"},
    {"PLAY", "PLAY", "AVVIA"},
    {"PAUSE", "PAUSE", "PAUSA"},
    {"STOP", "STOP", "STOP"},
    {"LOADING", "LOADING", "CARICAMENTO"},
    {"IMMEDIATE STOP", "IMMEDIATE STOP", "ARRESTO IMMEDIATO"},
    {"IDLE", "IDLE", "INATTIVO"},
    {"PLAYING", "PLAYING", "IN RIPRODUZIONE"},
    {"PAUSED", "PAUSED", "IN PAUSA"},
    {"TEST RUN", "TEST RUN", "TEST DI COMMISSIONAMENTO"},
    {"SAFE HOLD", "SAFE HOLD", "STOP DI SICUREZZA"},
    {"FAULT", "FAULT", "GUASTO"},
    {"LOAD SELECTED", "LOAD SELECTED", "CARICAMENTO SCELTO"},
    {"REFRESH", "REFRESH", "AGGIORNA"},
    {"Playlist empty. Add from Library.",
     "Playlist empty. Add from Library.",
     "Playlist vuota. Aggiungi dalla Libreria."},
    {"All animations are in the playlist.",
     "All animations are in the playlist.",
     "Tutte le animazioni sono nella playlist."},
    {"No animations found. Insert an SD card with .hbp files.",
     "No animations found. Insert an SD card with .hbp files.",
     "Nessuna animazione trovata. Inserisci una scheda SD con file .hbp."},

    /* ── Overlays ────────────────────────────────────────────────────── */
    {"HOME REQUIRED", "HOME REQUIRED", "HOME NECESSARIO"},
    {"UPDATING PANEL", "UPDATING PANEL", "AGGIORNAMENTO PANNELLO"},
    {"UPDATE COMPLETE", "UPDATE COMPLETE", "AGGIORNAMENTO COMPLETATO"},
    {"UPDATE FAILED", "UPDATE FAILED", "AGGIORNAMENTO FALLITO"},
    {"preparing", "preparing", "preparazione"},
    {"see the log", "see the log", "vedi il log"},
    {"DISMISS", "DISMISS", "CHIUDI"},
    {"Do not remove power. The screen may go blank while the image is written.",
     "Do not remove power. The screen may go blank while the image is "
     "written.",
     "Non rimuovere l'alimentazione. Lo schermo potrebbe spegnersi mentre "
     "l'immagine viene scritta."},
    {"A motor is not homed.", "A motor is not homed.",
     "Un motore non è riferito."},

    /* ── Buttons / commands ──────────────────────────────────────────── */
    {"DONE", "DONE", "FATTO"},
    {"CANCEL", "CANCEL", "ANNULLA"},
    {"SHOW", "SHOW", "MOSTRA"},
    {"HIDE", "HIDE", "NASCONDI"},
    {"HOME", "HOME", "HOME"},
    {"HOME x2", "HOME x2", "HOME x2"},
    {"HOME ALL", "HOME ALL", "HOME TUTTI"},
    {"HOME ALL x2", "HOME ALL x2", "HOME TUTTI x2"},
    {"FWD", "FWD", "AVANTI"},
    {"BACK", "BACK", "INDIETRO"},
    {"ASSIGN", "ASSIGN", "ASSEGNA"},
    {"UNASSIGN", "UNASSIGN", "RIMUOVI"},
    {"ASSIGN TO GRID POSITION", "ASSIGN TO GRID POSITION",
     "ASSEGNA A POSIZIONE GRIGLIA"},
    {"POSITION", "POSITION", "POSIZIONE"},
    {"QUERY ALL", "QUERY ALL", "CHIEDI TUTTI"},
    {"UPGRADE ALL OUTDATED", "UPGRADE ALL OUTDATED",
     "AGGIORNA TUTTI OBSOLETI"},
    {"UPGRADE SELECTED", "UPGRADE SELECTED", "AGGIORNA SCELTO"},
    {"CHECK", "CHECK", "VERIFICA"},
    {"INSTALL", "INSTALL", "INSTALLA"},
    {"FROM SD", "FROM SD", "DA SD"},
    {"CLEAR", "CLEAR", "PULISCI"},
    {"SAVE TO SPIFFS", "SAVE TO SPIFFS", "SALVA IN SPIFFS"},
    {"RESET DEFAULTS", "RESET DEFAULTS", "RIPRISTINA PREDEFINITI"},
    {"CLEAR MAPPING", "CLEAR MAPPING", "RIMUOVI MAPPA"},
    {"RUN TEST", "RUN TEST", "AVVIA TEST"},
    {"STOP TEST", "STOP TEST", "FERMA TEST"},
    {"SERPENTINE ON", "SERPENTINE ON", "SERPENTINE ON"},
    {"SERPENTINE OFF", "SERPENTINE OFF", "SERPENTINE OFF"},
    {"SCAN", "SCAN", "SCANSIONE"},
    {"SCANNING", "SCANNING", "SCANSIONE..."},
    {"CONNECT", "CONNECT", "COLLEGA"},
    {"CONNECTING", "CONNECTING", "COLLEGAMENTO..."},
    {"CONNECTED", "CONNECTED", "COLLEGATO"},
    {"OFF", "OFF", "OFF"},
    {"AP", "AP", "AP"},
    {"SRV", "SRV", "SRV"},
    {"FORGET", "FORGET", "DIMENTICA"},
    {"ADMIN", "ADMIN", "ADMIN"},
    {"NEW KEY", "NEW KEY", "NUOVA CHIAVE"},
    {"SET KEY", "SET KEY", "IMPOSTA CHIAVE"},
    {"KEY", "KEY", "TASTIERA"},
    {"PWR ON", "PWR ON", "PWR ON"},
    {"PWR OFF", "PWR OFF", "PWR OFF"},
    {"COMMISSIONING TEST RUN", "COMMISSIONING TEST RUN",
     "TEST DI COMMISSIONAMENTO"},
    {"COMMISSIONING TEST", "COMMISSIONING TEST", "TEST DI COMMISSIONAMENTO"},
    {"JOG / HOME", "JOG / HOME", "JOG / HOME"},

    /* ── Hints and descriptions ──────────────────────────────────────── */
    {"read-only; row 0 = back, column 0 = left",
     "read-only; row 0 = back, column 0 = left",
     "sola lettura; riga 0 = indietro, colonna 0 = a sinistra"},
    {"green = assigned; ring = selected",
     "green = assigned; ring = selected",
     "verde = assegnato; anello = selezionato"},
    {"saved to SPIFFS", "saved to SPIFFS", "salvato in SPIFFS"},
    {"Boards, then grid, then motors, then test.  Tap BUILD again to return.",
     "Boards, then grid, then motors, then test.  Tap BUILD again to return.",
     "Schede, poi griglia, poi motori, poi test.  Tocca di nuovo "
     "COSTRUZIONE per tornare."},
    {"grid, boards, motors and test", "grid, boards, motors and test",
     "griglia, schede, motori e test"},
    {"firmware, diagnostics and system", "firmware, diagnostics and system",
     "firmware, diagnostica e sistema"},
    {"build, runtime and display", "build, runtime and display",
     "build, runtime e display"},
    {"Node images, GitHub release and fleet upgrade.",
     "Node images, GitHub release and fleet upgrade.",
     "Immagini nodo, release GitHub e aggiornamento flotta."},
    {"Live traffic by identifier.", "Live traffic by identifier.",
     "Traffico live per identificativo."},
    {"Boot, CAN and commissioning events.",
     "Boot, CAN and commissioning events.",
     "Eventi di boot, CAN e commissionamento."},
    {"Build, display timeout and panel update.",
     "Build, display timeout and panel update.",
     "Build, timeout display e aggiornamento pannello."},
    {"Set columns and rows; inspect every position.",
     "Set columns and rows; inspect every position.",
     "Imposta colonne e righe; ispeziona ogni posizione."},
    {"Discover boards, IDs and health.",
     "Discover boards, IDs and health.",
     "Individua schede, ID e salute."},
    {"Jog an axis and assign it to a position.",
     "Jog an axis and assign it to a position.",
     "Sposta un asse e assegnalo a una posizione."},
    {"All boards; four per-axis home flags.",
     "All boards; four per-axis home flags.",
     "Tutte le schede; quattro flag di home per asse."},
    {"Drop, speed, gap; save or clear the map.",
     "Drop, speed, gap; save or clear the map.",
     "Discesa, velocità, intervallo; salva o rimuovi la mappa."},
    {"OFF at reset; CONNECT retries; AP uploads.",
     "OFF at reset; CONNECT retries; AP uploads.",
     "OFF al reset; COLLEGA ritenta; AP carica."},
    {"No selection uses the stored pair.",
     "No selection uses the stored pair.",
     "Nessuna selezione usa la coppia salvata."},
    {"Connecting... retrying automatically.",
     "Connecting... retrying automatically.",
     "Collegamento... nuovo tentativo automatico."},
    {"Connected.", "Connected.", "Collegato."},
    {"WiFi is off. Nothing starts until you choose a mode.",
     "WiFi is off. Nothing starts until you choose a mode.",
     "WiFi disattivato. Nulla parte finché non scegli una modalità."},
    {"The first touch only wakes the display; it is consumed and does not "
     "press the control underneath.",
     "The first touch only wakes the display; it is consumed and does not "
     "press the control underneath.",
     "Il primo tocco sveglia solo il display; viene assorbito e non preme il "
     "controllo sottostante."},
    {"A running test or firmware queue keeps the screen on.",
     "A running test or firmware queue keeps the screen on.",
     "Un test in esecuzione o una coda firmware tiene lo schermo acceso."},
    {"SCAN left to join; scan right to open the browser.",
     "Scan left to join; scan right to open the browser.",
     "Scansiona a sinistra per collegarti; a destra per aprire il browser."},

    /* ── Settings keys ───────────────────────────────────────────────── */
    {"Firmware", "Firmware", "Firmware"},
    {"Boot", "Boot", "Boot"},
    {"Uptime", "Uptime", "Uptime"},
    {"Capacity", "Capacity", "Capacità"},
    {"Last update", "Last update", "Ultimo aggiornamento"},
    {"WiFi", "WiFi", "WiFi"},
    {"IP", "IP", "IP"},
    {"Boards", "Boards", "Schede"},
    {"Positions", "Positions", "Posizioni"},
    {"Node image", "Node image", "Immagine nodo"},
    {"SD", "SD", "SD"},
    {"Backlight off after", "Backlight off after",
     "Spegnimento retroilluminazione dopo"},

    /* ── WiFi modal / network ────────────────────────────────────────── */
    {"WiFi password", "WiFi password", "Password WiFi"},
    {"Admin password", "Admin password", "Password admin"},
    {"AP password", "AP password", "Password AP"},
    {"Enter password", "Enter password", "Inserisci password"},
    {"SELECTED", "SELECTED", "SELEZIONATA"},
    {"PASSWORD", "PASSWORD", "PASSWORD"},
    {"NETWORKS", "NETWORKS", "RETI"},
    {"MODE", "MODE", "MODALITÀ"},
    {"SERVICE / UPLOAD", "SERVICE / UPLOAD", "SERVIZIO / CARICAMENTO"},
    {"JOIN WIFI", "JOIN WIFI", "COLLEGATI WIFI"},
    {"AP UPLOAD", "AP UPLOAD", "CARICAMENTO AP"},
    {"OPEN BROWSER", "OPEN BROWSER", "APRI BROWSER"},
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