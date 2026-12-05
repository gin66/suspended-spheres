/* lang_core.cpp — the panel UI language strings (doc/esp32gui_language_support.md).
 *
 * Plain structs of const char pointers: selecting a language copies one
 * struct into the global `lang`, so there is no lookup scan and no
 * allocation at run time.
 */

#include "lang.h"

/* English is the reference language; `lang` starts as a copy of it. */
const lang_strings_t lang_en = {
    "SYSTEM",  /* system */
    "SERVICE",  /* service */
    "BUILD",  /* build */
    "LOG",  /* log */
    "FIRMWARE",  /* firmware_title */
    "CAN SCOPE",  /* can_scope */
    "NETWORK",  /* network */
    "GRID",  /* grid */
    "GRID & LAYOUT",  /* grid_layout */
    "BOARDS",  /* boards_title */
    "ALIGN MOTORS",  /* align_motors */
    "AXIS HOME",  /* axis_home */
    "TEST & CONFIG",  /* test_config */
    "SUSPENDED SPHERES",  /* suspended_spheres */
    "DISPLAY",  /* display */
    "RUNTIME",  /* runtime */
    "NOW PLAYING",  /* now_playing */
    "NO ANIMATION",  /* no_animation */
    "PLAYLIST",  /* playlist */
    "LIBRARY",  /* library */
    "PLAY",  /* play */
    "PAUSE",  /* pause */
    "STOP",  /* stop */
    "LOADING",  /* status_loading */
    "IMMEDIATE STOP",  /* immediate_stop */
    "IDLE",  /* status_idle */
    "PLAYING",  /* status_playing */
    "PAUSED",  /* paused */
    "TEST RUN",  /* test_run */
    "SAFE HOLD",  /* safe_hold */
    "FAULT",  /* status_fault */
    "LOAD SELECTED",  /* load_selected */
    "REFRESH",  /* refresh */
    "COMMISSIONING TEST RUN",  /* commissioning_test_run */
    "COMMISSIONING TEST",  /* commissioning_test */
    "Playlist empty. Add from Library.",  /* playlist_empty */
    "All animations are in the playlist.",  /* playlist_all_added */
    "No animations found. Insert an SD card with .hbp files.",  /* library_none */
    "No boards discovered yet.",  /* boards_none */
    "Discover boards on the Nodes screen first.",  /* boards_discover_first */
    "no CAN frames yet",  /* can_no_frames */
    "HOME REQUIRED",  /* home_required */
    "UPDATING PANEL",  /* updating_panel */
    "UPDATE COMPLETE",  /* update_complete */
    "UPDATE FAILED",  /* update_failed */
    "preparing",  /* preparing */
    "see the log",  /* see_the_log */
    "DISMISS",  /* dismiss */
    "Do not remove power. The screen may go blank while the image is written.",  /* hint_no_power_off */
    "A motor is not homed.",  /* motor_not_homed */
    "Rebooting into the new image.",  /* rebooting_image */
    "Board %d axis %u is not homed.\nHome it in ALIGN MOTORS.",  /* fmt_board_not_homed */
    "DONE",  /* done */
    "CANCEL",  /* cancel */
    "SHOW",  /* show */
    "HIDE",  /* hide */
    "HOME",  /* home */
    "HOME x2",  /* home_x2 */
    "HOME ALL",  /* home_all */
    "HOME ALL x2",  /* home_all_x2 */
    "FWD",  /* fwd */
    "BACK",  /* back */
    "ASSIGN",  /* assign */
    "UNASSIGN",  /* unassign */
    "ASSIGN TO GRID POSITION",  /* assign_to_grid_position */
    "POSITION",  /* position */
    "QUERY ALL",  /* query_all */
    "UPGRADE ALL OUTDATED",  /* upgrade_all_outdated */
    "UPGRADE SELECTED",  /* upgrade_selected */
    "CHECK",  /* check */
    "INSTALL",  /* install */
    "FROM SD",  /* from_sd */
    "CLEAR",  /* clear */
    "SAVE TO SPIFFS",  /* save_to_spiffs */
    "RESET DEFAULTS",  /* reset_defaults */
    "CLEAR MAPPING",  /* clear_mapping */
    "RUN TEST",  /* run_test */
    "STOP TEST",  /* stop_test */
    "SERPENTINE ON",  /* serpentine_on */
    "SERPENTINE OFF",  /* serpentine_off */
    "SCAN",  /* scan */
    "SCANNING",  /* scanning */
    "CONNECT",  /* connect */
    "CONNECTING",  /* connecting */
    "CONNECTED",  /* wifi_connected */
    "OFF",  /* off */
    "LANGUAGE",  /* language */
    "AP",  /* ap */
    "SRV",  /* srv */
    "FORGET",  /* forget */
    "ADMIN",  /* admin */
    "NEW KEY",  /* new_key */
    "SET KEY",  /* set_key */
    "KEY",  /* key */
    "PWR ON",  /* pwr_on */
    "PWR OFF",  /* pwr_off */
    "JOG / HOME",  /* jog_home */
    "PRESETS",  /* presets */
    "GRID SIZE",  /* grid_size */
    "columns",  /* columns */
    "rows",  /* rows */
    "drop mm",  /* drop_mm */
    "speed mm/s",  /* speed_mm_s */
    "gap ms",  /* gap_ms */
    "drum circ. mm",  /* drum_circ_mm */
    "default",  /* default_value */
    "read-only; row 0 = back, column 0 = left",  /* hint_grid_readonly */
    "green = assigned; ring = selected",  /* hint_motor_colors */
    "saved to SPIFFS",  /* hint_saved_spiffs */
    "Boards, then grid, then motors, then test.  Tap BUILD again to return.",  /* hint_build_flow */
    "grid, boards, motors and test",  /* hint_build */
    "firmware, diagnostics and system",  /* hint_service */
    "build, runtime and display",  /* hint_settings */
    "Node images, GitHub release and fleet upgrade.",  /* hint_upgrade */
    "Live traffic by identifier.",  /* hint_can */
    "Boot, CAN and commissioning events.",  /* hint_log */
    "Build, display timeout and panel update.",  /* hint_display */
    "Set columns and rows; inspect every position.",  /* hint_grid_size */
    "Discover boards, IDs and health.",  /* hint_boards */
    "Jog an axis and assign it to a position.",  /* hint_motor */
    "All boards; four per-axis home flags.",  /* hint_axis_home */
    "Drop, speed, gap; save or clear the map.",  /* hint_test_config */
    "OFF at reset; CONNECT retries; AP uploads.",  /* hint_wifi_mode */
    "No selection uses the stored pair.",  /* hint_wifi_no_selection */
    "Connecting... retrying automatically.",  /* hint_connecting */
    "Connected.",  /* msg_connected */
    "WiFi is off. Nothing starts until you choose a mode.",  /* hint_wifi_off */
    "The first touch only wakes the display; it is consumed and does not press the control underneath.",  /* hint_wake_touch */
    "A running test or firmware queue keeps the screen on.",  /* hint_screen_on */
    "Scan left to join; scan right to open the browser.",  /* hint_scan */
    "CONNECT for downloads; AP for browser upload.",  /* hint_connect_ap */
    "WiFi off. Connect for downloads or start AP to upload.",  /* hint_wifi_off_2 */
    "AP mode uploads through the browser.",  /* hint_ap_upload */
    "Firmware",  /* key_firmware */
    "Boot",  /* key_boot */
    "Uptime",  /* key_uptime */
    "Capacity",  /* key_capacity */
    "Last update",  /* key_last_update */
    "WiFi",  /* key_wifi */
    "IP",  /* key_ip */
    "Boards",  /* key_boards */
    "Positions",  /* key_positions */
    "Node image",  /* key_node_image */
    "SD",  /* key_sd */
    "Backlight off after",  /* key_backlight_off_after */
    "WiFi password",  /* key_wifi_password */
    "Admin password",  /* key_admin_password */
    "AP password",  /* key_ap_password */
    "Enter password",  /* key_enter_password */
    "SELECTED",  /* selected */
    "PASSWORD",  /* password */
    "NETWORKS",  /* networks */
    "MODE",  /* mode */
    "SERVICE / UPLOAD",  /* service_upload */
    "JOIN WIFI",  /* join_wifi */
    "AP UPLOAD",  /* ap_upload */
    "OPEN BROWSER",  /* open_browser */
    "online",  /* online */
    "offline",  /* offline */
    "running",  /* state_running */
    "stopped",  /* state_stopped */
    "STOPPED",  /* status_stopped */
    "BUS OK",  /* bus_ok */
    "BUS OFF",  /* bus_off */
    "BUS --",  /* bus_dash */
    "CAN OFF",  /* can_off */
    "ok",  /* ok */
    "invalid",  /* invalid */
    "saved",  /* saved */
    "UNSAVED CHANGES",  /* unsaved_changes */
    "not compiled",  /* not_compiled */
    "not queried",  /* not_queried */
    "connect to check",  /* connect_to_check */
    "no card",  /* no_card */
    "no image on SD",  /* no_image_on_sd */
    "ready to load",  /* ready_to_load */
    "idle",  /* state_idle */
    "loading",  /* state_loading */
    "queued",  /* queued */
    "outdated",  /* outdated */
    "not queued",  /* not_queued */
    "no version",  /* no_version */
    "homing",  /* state_homing */
    "primed",  /* state_primed */
    "playing",  /* state_playing */
    "holding",  /* state_holding */
    "fault",  /* state_fault */
    "wait driver",  /* wait_driver */
    "unassigned",  /* unassigned */
    "no board",  /* no_board */
    "no board selected",  /* no_board_selected */
    "board unassigned",  /* board_unassigned */
    "board %d",  /* fmt_board_d */
    "no health frame",  /* no_health_frame */
    "health stale",  /* health_stale */
    "no image selected",  /* no_image_selected */
    "thermal --",  /* thermal_none */
    "max %dC all boards",  /* fmt_max_dc_all_boards */
    "%lu s",  /* fmt_seconds */
    "%lu KB",  /* fmt_kb */
    "%lu positions",  /* fmt_positions */
    "%lu/%lu online",  /* fmt_online */
    "%lu/%lu assigned",  /* fmt_assigned */
    "%d in playlist",  /* fmt_playlist_count */
    "%d available  %d skipped",  /* fmt_available_skipped */
    "%d files  %s",  /* fmt_files */
    "%d boards",  /* fmt_board_count */
    "%d x %d, %lu assigned, %lu free",  /* fmt_grid_summary */
    "%d pos",  /* fmt_pos_short */
    "%d fly / %d panel / %lu GB",  /* fmt_storage */
    "%lu discovered, %lu online, %lu assigned",  /* fmt_fleet_summary */
    "CAN %s  |  %lu/%lu boards  |  %lu/%lu positions  |  %s",  /* fmt_can_status */
    "CAN %s %s  |  %lu/%lu boards  |  %lu/%lu positions",  /* fmt_can_status_2 */
    "boot #%lu  last watchpoint %u  %s",  /* fmt_boot_info */
    "fw %s  %s %s  boot %lu  %lus",  /* fmt_fw_info */
    "WiFi %s  %s  |  panel %s",  /* fmt_wifi_panel */
    "Fly image --",  /* fmt_fly_image_none */
    "Fly image %s  build %lu  %s",  /* fmt_fly_image */
    "%s: axis %u/4  (power %s)",  /* fmt_axis_power */
    "idle  power all boards",  /* fmt_idle_power_all */
    "idle  power board %d (tap tile = all)",  /* fmt_idle_power_board */
    "normal",  /* level_normal */
    "double",  /* level_double */
    "all",  /* scope_all */
    "board",  /* scope_board */
    "%lu:%02lu",  /* fmt_time */
};

const lang_strings_t lang_it = {
    "SISTEMA",  /* system */
    "SERVIZIO",  /* service */
    "COSTRUZIONE",  /* build */
    "LOG",  /* log */
    "FIRMWARE",  /* firmware_title */
    "ANALISI CAN",  /* can_scope */
    "RETE",  /* network */
    "GRIGLIA",  /* grid */
    "GRIGLIA E LAYOUT",  /* grid_layout */
    "SCHEDE",  /* boards_title */
    "ALLINEA MOTORI",  /* align_motors */
    "HOME ASSI",  /* axis_home */
    "TEST E CONFIG",  /* test_config */
    "SFERE SOSPESI",  /* suspended_spheres */
    "DISPLAY",  /* display */
    "RUNTIME",  /* runtime */
    "IN RIPRODUZIONE",  /* now_playing */
    "NESSUNA ANIMAZIONE",  /* no_animation */
    "PLAYLIST",  /* playlist */
    "LIBRERIA",  /* library */
    "AVVIA",  /* play */
    "PAUSA",  /* pause */
    "STOP",  /* stop */
    "CARICAMENTO",  /* status_loading */
    "ARRESTO IMMEDIATO",  /* immediate_stop */
    "INATTIVO",  /* status_idle */
    "IN RIPRODUZIONE",  /* status_playing */
    "IN PAUSA",  /* paused */
    "TEST DI COMMISSIONAMENTO",  /* test_run */
    "STOP DI SICUREZZA",  /* safe_hold */
    "GUASTO",  /* status_fault */
    "CARICAMENTO SCELTO",  /* load_selected */
    "AGGIORNA",  /* refresh */
    "TEST DI COMMISSIONAMENTO",  /* commissioning_test_run */
    "TEST DI COMMISSIONAMENTO",  /* commissioning_test */
    "Playlist vuota. Aggiungi dalla Libreria.",  /* playlist_empty */
    "Tutte le animazioni sono nella playlist.",  /* playlist_all_added */
    "Nessuna animazione trovata. Inserisci una scheda SD con file .hbp.",  /* library_none */
    "Nessuna scheda individuata.",  /* boards_none */
    "Individua prima le schede nella schermata SCHEDE.",  /* boards_discover_first */
    "nessun frame CAN",  /* can_no_frames */
    "HOME NECESSARIO",  /* home_required */
    "AGGIORNAMENTO PANNELLO",  /* updating_panel */
    "AGGIORNAMENTO COMPLETATO",  /* update_complete */
    "AGGIORNAMENTO FALLITO",  /* update_failed */
    "preparazione",  /* preparing */
    "vedi il log",  /* see_the_log */
    "CHIUDI",  /* dismiss */
    "Non rimuovere l'alimentazione. Lo schermo potrebbe spegnersi mentre l'immagine viene scritta.",  /* hint_no_power_off */
    "Un motore non è riferito.",  /* motor_not_homed */
    "Riavvio nella nuova immagine.",  /* rebooting_image */
    "La scheda %d asse %u non è riferita.\nRiferiscila in ALLINEA MOTORI.",  /* fmt_board_not_homed */
    "FATTO",  /* done */
    "ANNULLA",  /* cancel */
    "MOSTRA",  /* show */
    "NASCONDI",  /* hide */
    "HOME",  /* home */
    "HOME x2",  /* home_x2 */
    "HOME TUTTI",  /* home_all */
    "HOME TUTTI x2",  /* home_all_x2 */
    "AVANTI",  /* fwd */
    "INDIETRO",  /* back */
    "ASSEGNA",  /* assign */
    "RIMUOVI",  /* unassign */
    "ASSEGNA A POSIZIONE GRIGLIA",  /* assign_to_grid_position */
    "POSIZIONE",  /* position */
    "CHIEDI TUTTI",  /* query_all */
    "AGGIORNA TUTTI OBSOLETI",  /* upgrade_all_outdated */
    "AGGIORNA SCELTO",  /* upgrade_selected */
    "VERIFICA",  /* check */
    "INSTALLA",  /* install */
    "DA SD",  /* from_sd */
    "PULISCI",  /* clear */
    "SALVA IN SPIFFS",  /* save_to_spiffs */
    "RIPRISTINA PREDEFINITI",  /* reset_defaults */
    "RIMUOVI MAPPA",  /* clear_mapping */
    "AVVIA TEST",  /* run_test */
    "FERMA TEST",  /* stop_test */
    "SERPENTINE ON",  /* serpentine_on */
    "SERPENTINE OFF",  /* serpentine_off */
    "SCANSIONE",  /* scan */
    "SCANSIONE...",  /* scanning */
    "COLLEGA",  /* connect */
    "COLLEGAMENTO...",  /* connecting */
    "COLLEGATO",  /* wifi_connected */
    "OFF",  /* off */
    "LINGUA",  /* language */
    "AP",  /* ap */
    "SRV",  /* srv */
    "DIMENTICA",  /* forget */
    "ADMIN",  /* admin */
    "NUOVA CHIAVE",  /* new_key */
    "IMPOSTA CHIAVE",  /* set_key */
    "TASTIERA",  /* key */
    "PWR ON",  /* pwr_on */
    "PWR OFF",  /* pwr_off */
    "JOG / HOME",  /* jog_home */
    "PREDEFINITI",  /* presets */
    "DIMENSIONE GRIGLIA",  /* grid_size */
    "colonne",  /* columns */
    "righe",  /* rows */
    "discesa mm",  /* drop_mm */
    "velocità mm/s",  /* speed_mm_s */
    "intervallo ms",  /* gap_ms */
    "circ. tamburo mm",  /* drum_circ_mm */
    "predefinito",  /* default_value */
    "sola lettura; riga 0 = indietro, colonna 0 = a sinistra",  /* hint_grid_readonly */
    "verde = assegnato; anello = selezionato",  /* hint_motor_colors */
    "salvato in SPIFFS",  /* hint_saved_spiffs */
    "Schede, poi griglia, poi motori, poi test.  Tocca di nuovo COSTRUZIONE per tornare.",  /* hint_build_flow */
    "griglia, schede, motori e test",  /* hint_build */
    "firmware, diagnostica e sistema",  /* hint_service */
    "build, runtime e display",  /* hint_settings */
    "Immagini nodo, release GitHub e aggiornamento flotta.",  /* hint_upgrade */
    "Traffico live per identificativo.",  /* hint_can */
    "Eventi di boot, CAN e commissionamento.",  /* hint_log */
    "Build, timeout display e aggiornamento pannello.",  /* hint_display */
    "Imposta colonne e righe; ispeziona ogni posizione.",  /* hint_grid_size */
    "Individua schede, ID e salute.",  /* hint_boards */
    "Sposta un asse e assegnalo a una posizione.",  /* hint_motor */
    "Tutte le schede; quattro flag di home per asse.",  /* hint_axis_home */
    "Discesa, velocità, intervallo; salva o rimuovi la mappa.",  /* hint_test_config */
    "OFF al reset; COLLEGA ritenta; AP carica.",  /* hint_wifi_mode */
    "Nessuna selezione usa la coppia salvata.",  /* hint_wifi_no_selection */
    "Collegamento... nuovo tentativo automatico.",  /* hint_connecting */
    "Collegato.",  /* msg_connected */
    "WiFi disattivato. Nulla parte finché non scegli una modalità.",  /* hint_wifi_off */
    "Il primo tocco sveglia solo il display; viene assorbito e non preme il controllo sottostante.",  /* hint_wake_touch */
    "Un test in esecuzione o una coda firmware tiene lo schermo acceso.",  /* hint_screen_on */
    "Scansiona a sinistra per collegarti; a destra per aprire il browser.",  /* hint_scan */
    "COLLEGA per i download; AP per il caricamento via browser.",  /* hint_connect_ap */
    "WiFi spento. Collega per i download o avvia AP per caricare.",  /* hint_wifi_off_2 */
    "La modalità AP carica tramite browser.",  /* hint_ap_upload */
    "Firmware",  /* key_firmware */
    "Boot",  /* key_boot */
    "Uptime",  /* key_uptime */
    "Capacità",  /* key_capacity */
    "Ultimo aggiornamento",  /* key_last_update */
    "WiFi",  /* key_wifi */
    "IP",  /* key_ip */
    "Schede",  /* key_boards */
    "Posizioni",  /* key_positions */
    "Immagine nodo",  /* key_node_image */
    "SD",  /* key_sd */
    "Spegnimento retroilluminazione dopo",  /* key_backlight_off_after */
    "Password WiFi",  /* key_wifi_password */
    "Password admin",  /* key_admin_password */
    "Password AP",  /* key_ap_password */
    "Inserisci password",  /* key_enter_password */
    "SELEZIONATA",  /* selected */
    "PASSWORD",  /* password */
    "RETI",  /* networks */
    "MODALITÀ",  /* mode */
    "SERVIZIO / CARICAMENTO",  /* service_upload */
    "COLLEGATI WIFI",  /* join_wifi */
    "CARICAMENTO AP",  /* ap_upload */
    "APRI BROWSER",  /* open_browser */
    "online",  /* online */
    "offline",  /* offline */
    "in esecuzione",  /* state_running */
    "fermato",  /* state_stopped */
    "FERMATO",  /* status_stopped */
    "BUS OK",  /* bus_ok */
    "BUS OFF",  /* bus_off */
    "BUS --",  /* bus_dash */
    "CAN OFF",  /* can_off */
    "ok",  /* ok */
    "non valida",  /* invalid */
    "salvato",  /* saved */
    "MODIFICHE NON SALVATE",  /* unsaved_changes */
    "non compilato",  /* not_compiled */
    "non interrogato",  /* not_queried */
    "collegati per verificare",  /* connect_to_check */
    "nessuna scheda",  /* no_card */
    "nessuna immagine su SD",  /* no_image_on_sd */
    "pronto da caricare",  /* ready_to_load */
    "inattivo",  /* state_idle */
    "caricamento",  /* state_loading */
    "in coda",  /* queued */
    "obsoleto",  /* outdated */
    "non in coda",  /* not_queued */
    "nessuna versione",  /* no_version */
    "riferimento",  /* state_homing */
    "pronto",  /* state_primed */
    "in riproduzione",  /* state_playing */
    "in attesa",  /* state_holding */
    "guasto",  /* state_fault */
    "attendi driver",  /* wait_driver */
    "non assegnata",  /* unassigned */
    "nessuna scheda",  /* no_board */
    "nessuna scheda selezionata",  /* no_board_selected */
    "scheda non assegnata",  /* board_unassigned */
    "scheda %d",  /* fmt_board_d */
    "nessun frame di salute",  /* no_health_frame */
    "salute obsoleta",  /* health_stale */
    "nessuna immagine selezionata",  /* no_image_selected */
    "termico --",  /* thermal_none */
    "max %dC tutte le schede",  /* fmt_max_dc_all_boards */
    "%lu s",  /* fmt_seconds */
    "%lu KB",  /* fmt_kb */
    "%lu posizioni",  /* fmt_positions */
    "%lu/%lu online",  /* fmt_online */
    "%lu/%lu assegnate",  /* fmt_assigned */
    "%d nella playlist",  /* fmt_playlist_count */
    "%d disponibili  %d saltate",  /* fmt_available_skipped */
    "%d file  %s",  /* fmt_files */
    "%d schede",  /* fmt_board_count */
    "%d x %d, %lu assegnate, %lu libere",  /* fmt_grid_summary */
    "%d pos",  /* fmt_pos_short */
    "%d fly / %d panel / %lu GB",  /* fmt_storage */
    "%lu individuate, %lu online, %lu assegnate",  /* fmt_fleet_summary */
    "CAN %s  |  %lu/%lu schede  |  %lu/%lu posizioni  |  %s",  /* fmt_can_status */
    "CAN %s %s  |  %lu/%lu schede  |  %lu/%lu posizioni",  /* fmt_can_status_2 */
    "boot #%lu  ultimo watchpoint %u  %s",  /* fmt_boot_info */
    "fw %s  %s %s  boot %lu  %lus",  /* fmt_fw_info */
    "WiFi %s  %s  |  pannello %s",  /* fmt_wifi_panel */
    "Immagine Fly --",  /* fmt_fly_image_none */
    "Immagine Fly %s  build %lu  %s",  /* fmt_fly_image */
    "%s: asse %u/4  (power %s)",  /* fmt_axis_power */
    "inattivo  alimenta tutte le schede",  /* fmt_idle_power_all */
    "inattivo  alimenta scheda %d (tocca la tessera = tutte)",  /* fmt_idle_power_board */
    "normale",  /* level_normal */
    "doppio",  /* level_double */
    "tutte",  /* scope_all */
    "scheda",  /* scope_board */
    "%lu:%02lu",  /* fmt_time */
};

lang_strings_t lang = {
    "SYSTEM",  /* system */
    "SERVICE",  /* service */
    "BUILD",  /* build */
    "LOG",  /* log */
    "FIRMWARE",  /* firmware_title */
    "CAN SCOPE",  /* can_scope */
    "NETWORK",  /* network */
    "GRID",  /* grid */
    "GRID & LAYOUT",  /* grid_layout */
    "BOARDS",  /* boards_title */
    "ALIGN MOTORS",  /* align_motors */
    "AXIS HOME",  /* axis_home */
    "TEST & CONFIG",  /* test_config */
    "SUSPENDED SPHERES",  /* suspended_spheres */
    "DISPLAY",  /* display */
    "RUNTIME",  /* runtime */
    "NOW PLAYING",  /* now_playing */
    "NO ANIMATION",  /* no_animation */
    "PLAYLIST",  /* playlist */
    "LIBRARY",  /* library */
    "PLAY",  /* play */
    "PAUSE",  /* pause */
    "STOP",  /* stop */
    "LOADING",  /* status_loading */
    "IMMEDIATE STOP",  /* immediate_stop */
    "IDLE",  /* status_idle */
    "PLAYING",  /* status_playing */
    "PAUSED",  /* paused */
    "TEST RUN",  /* test_run */
    "SAFE HOLD",  /* safe_hold */
    "FAULT",  /* status_fault */
    "LOAD SELECTED",  /* load_selected */
    "REFRESH",  /* refresh */
    "COMMISSIONING TEST RUN",  /* commissioning_test_run */
    "COMMISSIONING TEST",  /* commissioning_test */
    "Playlist empty. Add from Library.",  /* playlist_empty */
    "All animations are in the playlist.",  /* playlist_all_added */
    "No animations found. Insert an SD card with .hbp files.",  /* library_none */
    "No boards discovered yet.",  /* boards_none */
    "Discover boards on the Nodes screen first.",  /* boards_discover_first */
    "no CAN frames yet",  /* can_no_frames */
    "HOME REQUIRED",  /* home_required */
    "UPDATING PANEL",  /* updating_panel */
    "UPDATE COMPLETE",  /* update_complete */
    "UPDATE FAILED",  /* update_failed */
    "preparing",  /* preparing */
    "see the log",  /* see_the_log */
    "DISMISS",  /* dismiss */
    "Do not remove power. The screen may go blank while the image is written.",  /* hint_no_power_off */
    "A motor is not homed.",  /* motor_not_homed */
    "Rebooting into the new image.",  /* rebooting_image */
    "Board %d axis %u is not homed.\nHome it in ALIGN MOTORS.",  /* fmt_board_not_homed */
    "DONE",  /* done */
    "CANCEL",  /* cancel */
    "SHOW",  /* show */
    "HIDE",  /* hide */
    "HOME",  /* home */
    "HOME x2",  /* home_x2 */
    "HOME ALL",  /* home_all */
    "HOME ALL x2",  /* home_all_x2 */
    "FWD",  /* fwd */
    "BACK",  /* back */
    "ASSIGN",  /* assign */
    "UNASSIGN",  /* unassign */
    "ASSIGN TO GRID POSITION",  /* assign_to_grid_position */
    "POSITION",  /* position */
    "QUERY ALL",  /* query_all */
    "UPGRADE ALL OUTDATED",  /* upgrade_all_outdated */
    "UPGRADE SELECTED",  /* upgrade_selected */
    "CHECK",  /* check */
    "INSTALL",  /* install */
    "FROM SD",  /* from_sd */
    "CLEAR",  /* clear */
    "SAVE TO SPIFFS",  /* save_to_spiffs */
    "RESET DEFAULTS",  /* reset_defaults */
    "CLEAR MAPPING",  /* clear_mapping */
    "RUN TEST",  /* run_test */
    "STOP TEST",  /* stop_test */
    "SERPENTINE ON",  /* serpentine_on */
    "SERPENTINE OFF",  /* serpentine_off */
    "SCAN",  /* scan */
    "SCANNING",  /* scanning */
    "CONNECT",  /* connect */
    "CONNECTING",  /* connecting */
    "CONNECTED",  /* wifi_connected */
    "OFF",  /* off */
    "LANGUAGE",  /* language */
    "AP",  /* ap */
    "SRV",  /* srv */
    "FORGET",  /* forget */
    "ADMIN",  /* admin */
    "NEW KEY",  /* new_key */
    "SET KEY",  /* set_key */
    "KEY",  /* key */
    "PWR ON",  /* pwr_on */
    "PWR OFF",  /* pwr_off */
    "JOG / HOME",  /* jog_home */
    "PRESETS",  /* presets */
    "GRID SIZE",  /* grid_size */
    "columns",  /* columns */
    "rows",  /* rows */
    "drop mm",  /* drop_mm */
    "speed mm/s",  /* speed_mm_s */
    "gap ms",  /* gap_ms */
    "drum circ. mm",  /* drum_circ_mm */
    "default",  /* default_value */
    "read-only; row 0 = back, column 0 = left",  /* hint_grid_readonly */
    "green = assigned; ring = selected",  /* hint_motor_colors */
    "saved to SPIFFS",  /* hint_saved_spiffs */
    "Boards, then grid, then motors, then test.  Tap BUILD again to return.",  /* hint_build_flow */
    "grid, boards, motors and test",  /* hint_build */
    "firmware, diagnostics and system",  /* hint_service */
    "build, runtime and display",  /* hint_settings */
    "Node images, GitHub release and fleet upgrade.",  /* hint_upgrade */
    "Live traffic by identifier.",  /* hint_can */
    "Boot, CAN and commissioning events.",  /* hint_log */
    "Build, display timeout and panel update.",  /* hint_display */
    "Set columns and rows; inspect every position.",  /* hint_grid_size */
    "Discover boards, IDs and health.",  /* hint_boards */
    "Jog an axis and assign it to a position.",  /* hint_motor */
    "All boards; four per-axis home flags.",  /* hint_axis_home */
    "Drop, speed, gap; save or clear the map.",  /* hint_test_config */
    "OFF at reset; CONNECT retries; AP uploads.",  /* hint_wifi_mode */
    "No selection uses the stored pair.",  /* hint_wifi_no_selection */
    "Connecting... retrying automatically.",  /* hint_connecting */
    "Connected.",  /* msg_connected */
    "WiFi is off. Nothing starts until you choose a mode.",  /* hint_wifi_off */
    "The first touch only wakes the display; it is consumed and does not press the control underneath.",  /* hint_wake_touch */
    "A running test or firmware queue keeps the screen on.",  /* hint_screen_on */
    "Scan left to join; scan right to open the browser.",  /* hint_scan */
    "CONNECT for downloads; AP for browser upload.",  /* hint_connect_ap */
    "WiFi off. Connect for downloads or start AP to upload.",  /* hint_wifi_off_2 */
    "AP mode uploads through the browser.",  /* hint_ap_upload */
    "Firmware",  /* key_firmware */
    "Boot",  /* key_boot */
    "Uptime",  /* key_uptime */
    "Capacity",  /* key_capacity */
    "Last update",  /* key_last_update */
    "WiFi",  /* key_wifi */
    "IP",  /* key_ip */
    "Boards",  /* key_boards */
    "Positions",  /* key_positions */
    "Node image",  /* key_node_image */
    "SD",  /* key_sd */
    "Backlight off after",  /* key_backlight_off_after */
    "WiFi password",  /* key_wifi_password */
    "Admin password",  /* key_admin_password */
    "AP password",  /* key_ap_password */
    "Enter password",  /* key_enter_password */
    "SELECTED",  /* selected */
    "PASSWORD",  /* password */
    "NETWORKS",  /* networks */
    "MODE",  /* mode */
    "SERVICE / UPLOAD",  /* service_upload */
    "JOIN WIFI",  /* join_wifi */
    "AP UPLOAD",  /* ap_upload */
    "OPEN BROWSER",  /* open_browser */
    "online",  /* online */
    "offline",  /* offline */
    "running",  /* state_running */
    "stopped",  /* state_stopped */
    "STOPPED",  /* status_stopped */
    "BUS OK",  /* bus_ok */
    "BUS OFF",  /* bus_off */
    "BUS --",  /* bus_dash */
    "CAN OFF",  /* can_off */
    "ok",  /* ok */
    "invalid",  /* invalid */
    "saved",  /* saved */
    "UNSAVED CHANGES",  /* unsaved_changes */
    "not compiled",  /* not_compiled */
    "not queried",  /* not_queried */
    "connect to check",  /* connect_to_check */
    "no card",  /* no_card */
    "no image on SD",  /* no_image_on_sd */
    "ready to load",  /* ready_to_load */
    "idle",  /* state_idle */
    "loading",  /* state_loading */
    "queued",  /* queued */
    "outdated",  /* outdated */
    "not queued",  /* not_queued */
    "no version",  /* no_version */
    "homing",  /* state_homing */
    "primed",  /* state_primed */
    "playing",  /* state_playing */
    "holding",  /* state_holding */
    "fault",  /* state_fault */
    "wait driver",  /* wait_driver */
    "unassigned",  /* unassigned */
    "no board",  /* no_board */
    "no board selected",  /* no_board_selected */
    "board unassigned",  /* board_unassigned */
    "board %d",  /* fmt_board_d */
    "no health frame",  /* no_health_frame */
    "health stale",  /* health_stale */
    "no image selected",  /* no_image_selected */
    "thermal --",  /* thermal_none */
    "max %dC all boards",  /* fmt_max_dc_all_boards */
    "%lu s",  /* fmt_seconds */
    "%lu KB",  /* fmt_kb */
    "%lu positions",  /* fmt_positions */
    "%lu/%lu online",  /* fmt_online */
    "%lu/%lu assigned",  /* fmt_assigned */
    "%d in playlist",  /* fmt_playlist_count */
    "%d available  %d skipped",  /* fmt_available_skipped */
    "%d files  %s",  /* fmt_files */
    "%d boards",  /* fmt_board_count */
    "%d x %d, %lu assigned, %lu free",  /* fmt_grid_summary */
    "%d pos",  /* fmt_pos_short */
    "%d fly / %d panel / %lu GB",  /* fmt_storage */
    "%lu discovered, %lu online, %lu assigned",  /* fmt_fleet_summary */
    "CAN %s  |  %lu/%lu boards  |  %lu/%lu positions  |  %s",  /* fmt_can_status */
    "CAN %s %s  |  %lu/%lu boards  |  %lu/%lu positions",  /* fmt_can_status_2 */
    "boot #%lu  last watchpoint %u  %s",  /* fmt_boot_info */
    "fw %s  %s %s  boot %lu  %lus",  /* fmt_fw_info */
    "WiFi %s  %s  |  panel %s",  /* fmt_wifi_panel */
    "Fly image --",  /* fmt_fly_image_none */
    "Fly image %s  build %lu  %s",  /* fmt_fly_image */
    "%s: axis %u/4  (power %s)",  /* fmt_axis_power */
    "idle  power all boards",  /* fmt_idle_power_all */
    "idle  power board %d (tap tile = all)",  /* fmt_idle_power_board */
    "normal",  /* level_normal */
    "double",  /* level_double */
    "all",  /* scope_all */
    "board",  /* scope_board */
    "%lu:%02lu",  /* fmt_time */
};

static lang_t s_lang = LANG_EN;

lang_t lang_current(void) { return s_lang; }

lang_t lang_set(lang_t which) {
    if (which >= LANG_COUNT) return s_lang;
    s_lang = which;
    lang = (which == LANG_IT) ? lang_it : lang_en;
    return s_lang;
}

const char *lang_name(lang_t which) {
    return (which == LANG_IT) ? "it" : "en";
}

lang_t lang_from_name(const char *name) {
    if (name == nullptr) return LANG_EN;
    if (name[0] == 'i' && name[1] == 't' && name[2] == '\0') return LANG_IT;
    return LANG_EN;
}
