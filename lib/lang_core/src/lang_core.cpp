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
    "CLEAR",  /* clear_span */
    "UP",  /* up */
    "DOWN",  /* down */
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
    "Rotation",  /* key_rotation */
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
    "NORMAL",  /* mode_normal */
    "EXPERT",  /* mode_expert */
    "NORMAL",  /* dir_normal */
    "REVERT",  /* dir_revert */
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
    "AZZERA",  /* clear_span */
    "SU",  /* up */
    "GIÙ",  /* down */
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
    "Rotazione",  /* key_rotation */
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
    "NORMA",  /* mode_normal */
    "ESPERTO",  /* mode_expert */
    "NORMALE",  /* dir_normal */
    "INVERTITO",  /* dir_revert */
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
    "CLEAR",  /* clear_span */
    "UP",  /* up */
    "DOWN",  /* down */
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
    "Rotation",  /* key_rotation */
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
    "NORMAL",  /* mode_normal */
    "EXPERT",  /* mode_expert */
    "NORMAL",  /* dir_normal */
    "REVERT",  /* dir_revert */
};

/* lang-07: (English, Italian) pairs in field order.  lang_other() matches a
 * label's text against these to find the string of the other language; the
 * match is by content because snapshot words (run state, status) are separate
 * literals that happen to carry the same text. */
static const struct {
    const char *en;
    const char *it;
} lang_pairs[] = {
    {lang_en.system, lang_it.system},
    {lang_en.service, lang_it.service},
    {lang_en.build, lang_it.build},
    {lang_en.log, lang_it.log},
    {lang_en.firmware_title, lang_it.firmware_title},
    {lang_en.can_scope, lang_it.can_scope},
    {lang_en.network, lang_it.network},
    {lang_en.grid, lang_it.grid},
    {lang_en.grid_layout, lang_it.grid_layout},
    {lang_en.boards_title, lang_it.boards_title},
    {lang_en.align_motors, lang_it.align_motors},
    {lang_en.axis_home, lang_it.axis_home},
    {lang_en.test_config, lang_it.test_config},
    {lang_en.suspended_spheres, lang_it.suspended_spheres},
    {lang_en.display, lang_it.display},
    {lang_en.runtime, lang_it.runtime},
    {lang_en.now_playing, lang_it.now_playing},
    {lang_en.no_animation, lang_it.no_animation},
    {lang_en.playlist, lang_it.playlist},
    {lang_en.library, lang_it.library},
    {lang_en.play, lang_it.play},
    {lang_en.pause, lang_it.pause},
    {lang_en.stop, lang_it.stop},
    {lang_en.status_loading, lang_it.status_loading},
    {lang_en.immediate_stop, lang_it.immediate_stop},
    {lang_en.status_idle, lang_it.status_idle},
    {lang_en.status_playing, lang_it.status_playing},
    {lang_en.paused, lang_it.paused},
    {lang_en.test_run, lang_it.test_run},
    {lang_en.safe_hold, lang_it.safe_hold},
    {lang_en.status_fault, lang_it.status_fault},
    {lang_en.load_selected, lang_it.load_selected},
    {lang_en.refresh, lang_it.refresh},
    {lang_en.commissioning_test_run, lang_it.commissioning_test_run},
    {lang_en.commissioning_test, lang_it.commissioning_test},
    {lang_en.playlist_empty, lang_it.playlist_empty},
    {lang_en.playlist_all_added, lang_it.playlist_all_added},
    {lang_en.library_none, lang_it.library_none},
    {lang_en.boards_none, lang_it.boards_none},
    {lang_en.boards_discover_first, lang_it.boards_discover_first},
    {lang_en.can_no_frames, lang_it.can_no_frames},
    {lang_en.home_required, lang_it.home_required},
    {lang_en.updating_panel, lang_it.updating_panel},
    {lang_en.update_complete, lang_it.update_complete},
    {lang_en.update_failed, lang_it.update_failed},
    {lang_en.preparing, lang_it.preparing},
    {lang_en.see_the_log, lang_it.see_the_log},
    {lang_en.dismiss, lang_it.dismiss},
    {lang_en.hint_no_power_off, lang_it.hint_no_power_off},
    {lang_en.motor_not_homed, lang_it.motor_not_homed},
    {lang_en.rebooting_image, lang_it.rebooting_image},
    {lang_en.fmt_board_not_homed, lang_it.fmt_board_not_homed},
    {lang_en.done, lang_it.done},
    {lang_en.cancel, lang_it.cancel},
    {lang_en.show, lang_it.show},
    {lang_en.hide, lang_it.hide},
    {lang_en.home, lang_it.home},
    {lang_en.home_x2, lang_it.home_x2},
    {lang_en.home_all, lang_it.home_all},
    {lang_en.home_all_x2, lang_it.home_all_x2},
    {lang_en.clear_span, lang_it.clear_span},
    {lang_en.up, lang_it.up},
    {lang_en.down, lang_it.down},
    {lang_en.assign, lang_it.assign},
    {lang_en.unassign, lang_it.unassign},
    {lang_en.assign_to_grid_position, lang_it.assign_to_grid_position},
    {lang_en.position, lang_it.position},
    {lang_en.query_all, lang_it.query_all},
    {lang_en.upgrade_all_outdated, lang_it.upgrade_all_outdated},
    {lang_en.upgrade_selected, lang_it.upgrade_selected},
    {lang_en.check, lang_it.check},
    {lang_en.install, lang_it.install},
    {lang_en.from_sd, lang_it.from_sd},
    {lang_en.clear, lang_it.clear},
    {lang_en.save_to_spiffs, lang_it.save_to_spiffs},
    {lang_en.reset_defaults, lang_it.reset_defaults},
    {lang_en.clear_mapping, lang_it.clear_mapping},
    {lang_en.run_test, lang_it.run_test},
    {lang_en.stop_test, lang_it.stop_test},
    {lang_en.serpentine_on, lang_it.serpentine_on},
    {lang_en.serpentine_off, lang_it.serpentine_off},
    {lang_en.scan, lang_it.scan},
    {lang_en.scanning, lang_it.scanning},
    {lang_en.connect, lang_it.connect},
    {lang_en.connecting, lang_it.connecting},
    {lang_en.wifi_connected, lang_it.wifi_connected},
    {lang_en.off, lang_it.off},
    {lang_en.language, lang_it.language},
    {lang_en.ap, lang_it.ap},
    {lang_en.srv, lang_it.srv},
    {lang_en.forget, lang_it.forget},
    {lang_en.admin, lang_it.admin},
    {lang_en.new_key, lang_it.new_key},
    {lang_en.set_key, lang_it.set_key},
    {lang_en.key, lang_it.key},
    {lang_en.pwr_on, lang_it.pwr_on},
    {lang_en.pwr_off, lang_it.pwr_off},
    {lang_en.jog_home, lang_it.jog_home},
    {lang_en.presets, lang_it.presets},
    {lang_en.grid_size, lang_it.grid_size},
    {lang_en.columns, lang_it.columns},
    {lang_en.rows, lang_it.rows},
    {lang_en.drop_mm, lang_it.drop_mm},
    {lang_en.speed_mm_s, lang_it.speed_mm_s},
    {lang_en.gap_ms, lang_it.gap_ms},
    {lang_en.drum_circ_mm, lang_it.drum_circ_mm},
    {lang_en.default_value, lang_it.default_value},
    {lang_en.hint_grid_readonly, lang_it.hint_grid_readonly},
    {lang_en.hint_motor_colors, lang_it.hint_motor_colors},
    {lang_en.hint_saved_spiffs, lang_it.hint_saved_spiffs},
    {lang_en.hint_build_flow, lang_it.hint_build_flow},
    {lang_en.hint_build, lang_it.hint_build},
    {lang_en.hint_service, lang_it.hint_service},
    {lang_en.hint_settings, lang_it.hint_settings},
    {lang_en.hint_upgrade, lang_it.hint_upgrade},
    {lang_en.hint_can, lang_it.hint_can},
    {lang_en.hint_log, lang_it.hint_log},
    {lang_en.hint_display, lang_it.hint_display},
    {lang_en.hint_grid_size, lang_it.hint_grid_size},
    {lang_en.hint_boards, lang_it.hint_boards},
    {lang_en.hint_motor, lang_it.hint_motor},
    {lang_en.hint_axis_home, lang_it.hint_axis_home},
    {lang_en.hint_test_config, lang_it.hint_test_config},
    {lang_en.hint_wifi_mode, lang_it.hint_wifi_mode},
    {lang_en.hint_wifi_no_selection, lang_it.hint_wifi_no_selection},
    {lang_en.hint_connecting, lang_it.hint_connecting},
    {lang_en.msg_connected, lang_it.msg_connected},
    {lang_en.hint_wifi_off, lang_it.hint_wifi_off},
    {lang_en.hint_wake_touch, lang_it.hint_wake_touch},
    {lang_en.hint_screen_on, lang_it.hint_screen_on},
    {lang_en.hint_scan, lang_it.hint_scan},
    {lang_en.hint_connect_ap, lang_it.hint_connect_ap},
    {lang_en.hint_wifi_off_2, lang_it.hint_wifi_off_2},
    {lang_en.hint_ap_upload, lang_it.hint_ap_upload},
    {lang_en.key_firmware, lang_it.key_firmware},
    {lang_en.key_boot, lang_it.key_boot},
    {lang_en.key_uptime, lang_it.key_uptime},
    {lang_en.key_capacity, lang_it.key_capacity},
    {lang_en.key_last_update, lang_it.key_last_update},
    {lang_en.key_wifi, lang_it.key_wifi},
    {lang_en.key_ip, lang_it.key_ip},
    {lang_en.key_boards, lang_it.key_boards},
    {lang_en.key_positions, lang_it.key_positions},
    {lang_en.key_node_image, lang_it.key_node_image},
    {lang_en.key_sd, lang_it.key_sd},
    {lang_en.key_backlight_off_after, lang_it.key_backlight_off_after},
    {lang_en.key_rotation, lang_it.key_rotation},
    {lang_en.key_wifi_password, lang_it.key_wifi_password},
    {lang_en.key_admin_password, lang_it.key_admin_password},
    {lang_en.key_ap_password, lang_it.key_ap_password},
    {lang_en.key_enter_password, lang_it.key_enter_password},
    {lang_en.selected, lang_it.selected},
    {lang_en.password, lang_it.password},
    {lang_en.networks, lang_it.networks},
    {lang_en.mode, lang_it.mode},
    {lang_en.service_upload, lang_it.service_upload},
    {lang_en.join_wifi, lang_it.join_wifi},
    {lang_en.ap_upload, lang_it.ap_upload},
    {lang_en.open_browser, lang_it.open_browser},
    {lang_en.online, lang_it.online},
    {lang_en.offline, lang_it.offline},
    {lang_en.state_running, lang_it.state_running},
    {lang_en.state_stopped, lang_it.state_stopped},
    {lang_en.status_stopped, lang_it.status_stopped},
    {lang_en.bus_ok, lang_it.bus_ok},
    {lang_en.bus_off, lang_it.bus_off},
    {lang_en.bus_dash, lang_it.bus_dash},
    {lang_en.can_off, lang_it.can_off},
    {lang_en.ok, lang_it.ok},
    {lang_en.invalid, lang_it.invalid},
    {lang_en.saved, lang_it.saved},
    {lang_en.unsaved_changes, lang_it.unsaved_changes},
    {lang_en.not_compiled, lang_it.not_compiled},
    {lang_en.not_queried, lang_it.not_queried},
    {lang_en.connect_to_check, lang_it.connect_to_check},
    {lang_en.no_card, lang_it.no_card},
    {lang_en.no_image_on_sd, lang_it.no_image_on_sd},
    {lang_en.ready_to_load, lang_it.ready_to_load},
    {lang_en.state_idle, lang_it.state_idle},
    {lang_en.state_loading, lang_it.state_loading},
    {lang_en.queued, lang_it.queued},
    {lang_en.outdated, lang_it.outdated},
    {lang_en.not_queued, lang_it.not_queued},
    {lang_en.no_version, lang_it.no_version},
    {lang_en.state_homing, lang_it.state_homing},
    {lang_en.state_primed, lang_it.state_primed},
    {lang_en.state_playing, lang_it.state_playing},
    {lang_en.state_holding, lang_it.state_holding},
    {lang_en.state_fault, lang_it.state_fault},
    {lang_en.wait_driver, lang_it.wait_driver},
    {lang_en.unassigned, lang_it.unassigned},
    {lang_en.no_board, lang_it.no_board},
    {lang_en.no_board_selected, lang_it.no_board_selected},
    {lang_en.board_unassigned, lang_it.board_unassigned},
    {lang_en.fmt_board_d, lang_it.fmt_board_d},
    {lang_en.no_health_frame, lang_it.no_health_frame},
    {lang_en.health_stale, lang_it.health_stale},
    {lang_en.no_image_selected, lang_it.no_image_selected},
    {lang_en.thermal_none, lang_it.thermal_none},
    {lang_en.fmt_max_dc_all_boards, lang_it.fmt_max_dc_all_boards},
    {lang_en.fmt_seconds, lang_it.fmt_seconds},
    {lang_en.fmt_kb, lang_it.fmt_kb},
    {lang_en.fmt_positions, lang_it.fmt_positions},
    {lang_en.fmt_online, lang_it.fmt_online},
    {lang_en.fmt_assigned, lang_it.fmt_assigned},
    {lang_en.fmt_playlist_count, lang_it.fmt_playlist_count},
    {lang_en.fmt_available_skipped, lang_it.fmt_available_skipped},
    {lang_en.fmt_files, lang_it.fmt_files},
    {lang_en.fmt_board_count, lang_it.fmt_board_count},
    {lang_en.fmt_grid_summary, lang_it.fmt_grid_summary},
    {lang_en.fmt_pos_short, lang_it.fmt_pos_short},
    {lang_en.fmt_storage, lang_it.fmt_storage},
    {lang_en.fmt_fleet_summary, lang_it.fmt_fleet_summary},
    {lang_en.fmt_can_status, lang_it.fmt_can_status},
    {lang_en.fmt_can_status_2, lang_it.fmt_can_status_2},
    {lang_en.fmt_boot_info, lang_it.fmt_boot_info},
    {lang_en.fmt_fw_info, lang_it.fmt_fw_info},
    {lang_en.fmt_wifi_panel, lang_it.fmt_wifi_panel},
    {lang_en.fmt_fly_image_none, lang_it.fmt_fly_image_none},
    {lang_en.fmt_fly_image, lang_it.fmt_fly_image},
    {lang_en.fmt_axis_power, lang_it.fmt_axis_power},
    {lang_en.fmt_idle_power_all, lang_it.fmt_idle_power_all},
    {lang_en.fmt_idle_power_board, lang_it.fmt_idle_power_board},
    {lang_en.level_normal, lang_it.level_normal},
    {lang_en.level_double, lang_it.level_double},
    {lang_en.scope_all, lang_it.scope_all},
    {lang_en.scope_board, lang_it.scope_board},
    {lang_en.fmt_time, lang_it.fmt_time},
    {lang_en.mode_normal, lang_it.mode_normal},
    {lang_en.mode_expert, lang_it.mode_expert},
    {lang_en.dir_normal, lang_it.dir_normal},
    {lang_en.dir_revert, lang_it.dir_revert},
};

static int lang_eq(const char *a, const char *b) {
    while (*a == *b) {
        if (*a == '\0') return 1;
        ++a;
        ++b;
    }
    return 0;
}

const char *lang_other(const char *text) {
    if (text == nullptr) return nullptr;
    const unsigned n = (unsigned)(sizeof(lang_pairs) / sizeof(lang_pairs[0]));
    for (unsigned i = 0; i < n; ++i) {
        if (lang_eq(lang_pairs[i].en, text)) return lang_pairs[i].it;
        if (lang_eq(lang_pairs[i].it, text)) return lang_pairs[i].en;
    }
    return nullptr;
}

int lang_pair_index(const char *text) {
    if (text == nullptr) return -1;
    const unsigned n = (unsigned)(sizeof(lang_pairs) / sizeof(lang_pairs[0]));
    for (unsigned i = 0; i < n; ++i) {
        if (lang_eq(lang_pairs[i].en, text)) return (int)i;
        if (lang_eq(lang_pairs[i].it, text)) return (int)i;
    }
    return -1;
}

const char *lang_pair_text(int index, lang_t which) {
    if (index < 0 || (unsigned)index >=
            sizeof(lang_pairs) / sizeof(lang_pairs[0])) return nullptr;
    if (which == LANG_IT) return lang_pairs[index].it;
    return lang_pairs[index].en;  /* any non-Italian value reads English */
}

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
