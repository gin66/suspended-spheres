#include "panel_console.h"

#include <Arduino.h>
#include <WiFi.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board_ws7.h"
#include "can_transport.h"
#include "commission.h"
#include "config_store.h"
#include "firmware_image.h"
#include "github_client.h"
#include "katapult_client.h"
#include "motion_core.h"
#include "panel_core.h"
#include "net_manager.h"
#include "panel_ota.h"
#include "show_player.h"
#include "upgrade_manager.h"

#ifdef SS_BENCH_CONSOLE

extern "C" void bench_ui_press(const char *name);
extern "C" void bench_ui_touch_cmd(const pc_touch_cmd_t *cmd);

namespace {

char s_line[1400];
unsigned s_len = 0;
/* Console gate: compiled in for the shipping build, but inert until armed
 * by an explicit serial line ("enable", or a bare Enter).  While disarmed,
 * panel_console_poll() only scans for that arming line and never runs a
 * command.  The console stays armed until an explicit "disconnect"
 * closes the gate; there is no idle timeout. */
bool s_armed = false;

/* The bench console's loop-mode intent.  `cycle on|off` records it and pushes
 * it to the show player; a `play` with no cycle argument uses it.  It lives
 * here — not read back from the show player — so a `cycle` line and the
 * `play` line that follows cannot race the show task. */
bool s_bench_cycle = false;

/* `replay` runs each script line through execute(); execute() dispatches the
 * `replay` verb back into the runner, so both are declared up front. */
void execute(char *line);
void command_replay(char *arg);

/* `put <name>` receives a script from the host over serial: every following
 * line is appended to /sdcard/scripts/<name> until a lone '.' line ends the
 * transfer.  This is the host-provided transfer the replay path needs when
 * the SD card cannot be opened; the checked-in script under tools/
 * bench_scripts/ is pushed verbatim and then replayed, so one file drives
 * the session. */
bool s_put_active = false;
FILE *s_put_file = nullptr;
char s_put_name[64];
size_t s_put_bytes = 0;

int node_index_for_board(int board_id) {
  ss_node_t n;
  for (int i = 0; i < commission_node_count(); ++i) {
    if (commission_get_node(i, &n) && n.used && n.board_id == board_id)
      return i;
  }
  return -1;
}

void web_get(const char *path) {
  WiFiClient c;
  if (!c.connect(IPAddress(127, 0, 0, 1), 80)) {
    Serial.println("loopback connect failed (service off?)");
    return;
  }
  c.printf("GET %s HTTP/1.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
           path);
  const uint32_t start = millis();
  while ((uint32_t)(millis() - start) < 3000u &&
         (c.connected() || c.available())) {
    while (c.available()) Serial.write(c.read());
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  c.stop();
  Serial.println();
}

/* Queue a GitHub command on the net task and follow its status without
 * blocking the UI loop: the deadline is checked from panel_console_poll(). */
uint32_t s_gh_wait_until = 0;
char s_gh_last[96] = "";

void wait_github(unsigned ms) {
  s_gh_wait_until = millis() + ms;
  s_gh_last[0] = '\0';
}

void wait_github_poll(void) {
  if (s_gh_wait_until == 0) return;
  if ((int32_t)(millis() - s_gh_wait_until) >= 0) {
    s_gh_wait_until = 0;
    return;
  }
  char now[96];
  github_client_status(now, sizeof(now));
  if (strcmp(now, s_gh_last) != 0) {
    snprintf(s_gh_last, sizeof(s_gh_last), "%s", now);
    Serial.printf("  github: %s\n", now);
  }
}

void print_help(void) {
  Serial.println("panel commands (console starts inert: type 'enable' or press Enter to arm; 'disconnect' closes it):");
  Serial.println("  status                      nodes, build and image size");
  Serial.println("  query                       VERSION_REQ to every board");
  Serial.println("  jump <board>                ENTER_BOOTLOADER through the shared encoder");
  Serial.println("  flash <board>               Katapult the selected image through the upgrade queue");
  Serial.println("  upgrade all|sel             Run the fleet queue from the embedded image");
  Serial.println("  upstatus                    Queue state and last result");
  Serial.println("  panelota                    Write the SD panel image and reboot");
  Serial.println("  wifi ap|newkey|off|forget|scan|retry|status  explicit WiFi mode (no credentials printed)");
  Serial.println("  wifi key                    setup AP key (bench only)");
  Serial.println("  wifi list                   last scan results");
  Serial.println("  webget <path>               loopback HTTP GET for the bench");
  Serial.println("  github check|install|status GitHub release client, queued on the net task");
  Serial.println("  service on|off              HTTP service for this power cycle");
  Serial.println("  image                       embedded Fly image size");
  Serial.println("  can                         USB_SEL/CAN state and counters");
  Serial.println("  canstop                     stop TWAI and route USB_SEL to USB");
  Serial.println("  cantiming [tseg1 tseg2 sjw triple]  show/set 1 Mbit TWAI timing");
  Serial.println("  press <name>                simulate a UI press and time it");
  Serial.println("  touch <x> <y> <ms>|release|cancel  simulate a pointer press at (x,y) in 800x480");
  Serial.println("  play <file> [cycle|on|off]  start an animation from /sdcard/animations");
  Serial.println("  playopen <file> [cycle|on|off]  play with the homing and span gates skipped");
  Serial.println("  stop                        stop the running animation");
  Serial.println("  cycle on|off                set the loop (CYCLE) mode");
  Serial.println("  put <name>                  receive a script over serial, end with a lone '.'");
  Serial.println("  replay <file>               run a script of console commands from the SD");
}

void print_status(void) {
  const ss_fw_image_t *img = firmware_image_fly();
  Serial.printf("nodes=%d image=%u bytes can=%s\n", commission_node_count(),
                img ? (unsigned)img->size : 0u,
                can_transport_running() ? "on" : "off");
  ss_node_t n;
  for (int i = 0; i < commission_node_count(); ++i) {
    if (!commission_get_node(i, &n) || !n.used) continue;
    char uuid[16];
    snprintf(uuid, sizeof(uuid), "%02x%02x%02x%02x%02x%02x",
             n.uuid[0], n.uuid[1], n.uuid[2], n.uuid[3], n.uuid[4],
             n.uuid[5]);
    Serial.printf("  board=%d uuid=%s online=%d version=%s build=%lu dirty=%d\n",
                  n.board_id, uuid,
                  (uint32_t)(millis() - n.last_seen_ms) <= 10000u ? 1 : 0,
                  n.version_seen ? n.sw_version : "--",
                  (unsigned long)n.current_build, (n.version_flags & 1) ? 1 : 0);
  }
  const ss_config_t *cfg = config_store_get();
  for (int i = 0; i < SS_MAX_BOARDS; ++i) {
    if (cfg->boards[i].board_id < 0) continue;
    char uuid[16];
    snprintf(uuid, sizeof(uuid), "%02x%02x%02x%02x%02x%02x",
             cfg->boards[i].uuid[0], cfg->boards[i].uuid[1],
             cfg->boards[i].uuid[2], cfg->boards[i].uuid[3],
             cfg->boards[i].uuid[4], cfg->boards[i].uuid[5]);
    Serial.printf("  config board=%d uuid=%s build=%lu result=%s\n",
                  cfg->boards[i].board_id, uuid,
                  (unsigned long)cfg->boards[i].last_build,
                  cfg->boards[i].last_result);
  }
}

void command_flash(char *args) {
  if (upgrade_manager_active()) {
    Serial.println("upgrade queue is running; wait or stop it");
    return;
  }
  char *board_s = strtok(args, " ");
  if (board_s == nullptr) {
    Serial.println("usage: flash <board>");
    return;
  }
  const int board = atoi(board_s);
  const int idx = node_index_for_board(board);
  if (idx < 0) {
    Serial.println("board not discovered; use `status` first");
    return;
  }
  /* Same selection and queue the UI uses: stop test run, flash, wait for
   * ASSIGN, query the version, persist the result. */
  commission_select(idx);
  Serial.printf("flashing board %d through the upgrade queue...\n", board);
  if (!upgrade_manager_start_selected()) {
    char text[96];
    upgrade_manager_status(text, sizeof(text));
    Serial.printf("flash refused: %s\n", text);
  }
}

/* Bench script replay: `replay <file>` reads a script of console commands
 * (one per line; blank lines and '#' comments ignored) from the SD card and
 * runs each line through the same execute() path a typed command takes,
 * echoing the line first so one log reconstructs the session.  There is no
 * delay here: the script is setup, and the host supplies the timing — it
 * waits, then sends `stop`.  A `replay` line inside a script is refused, so
 * scripts cannot nest. */
bool s_replaying = false;

void command_replay(char *arg) {
  if (s_replaying) {
    Serial.println("replay already active");
    return;
  }
  if (arg == nullptr) {
    Serial.println("usage: replay <file>  (a /sdcard/scripts name, or a path)");
    return;
  }
  char path[160];
  if (arg[0] == '/') {
    snprintf(path, sizeof(path), "%s", arg);
  } else {
    snprintf(path, sizeof(path), "/sdcard/scripts/%s", arg);
  }
  FILE *f = fopen(path, "r");
  if (f == nullptr) {
    Serial.printf("replay: cannot open %s\n", path);
    return;
  }
  s_replaying = true;
  Serial.printf("replay %s\n", path);
  char line[200];
  while (fgets(line, sizeof(line), f) != nullptr) {
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = '\0';
    if (n == 0 || line[0] == '#') continue;
    Serial.printf("> %s\n", line);
    execute(line);
  }
  fclose(f);
  s_replaying = false;
  Serial.println("replay done");
}

void execute(char *line) {
  char *cmd = strtok(line, " ");
  if (cmd == nullptr) return;
  /* Explicit disarm: the gate closes until re-armed with "enable" / Enter. */
  if (strcmp(cmd, "disconnect") == 0) {
    s_armed = false;
    Serial.println("panel console disconnected");
  } else if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
    print_help();
  } else if (strcmp(cmd, "status") == 0) {
    print_status();
  } else if (strcmp(cmd, "query") == 0) {
    commission_query_versions();
    Serial.println("version query sent");
  } else if (strcmp(cmd, "can") == 0) {
    bool can = false;
    const esp_err_t e = board_ws7_read_can_available(&can);
    ss_can_stats_t st;
    can_transport_get_stats(&st);
    Serial.printf("can_mux=%d (read %s) shadow=%d running=%d st=%d tec=%lu rec=%lu rx=%lu tx=%lu err=%lu\n",
                  can ? 1 : 0, esp_err_to_name(e),
                  board_ws7_can_available() ? 1 : 0, can_transport_running() ? 1 : 0,
                  st.state, (unsigned long)st.tec, (unsigned long)st.rec,
                  (unsigned long)st.rx_frames, (unsigned long)st.tx_frames,
                  (unsigned long)st.bus_errors);
  } else if (strcmp(cmd, "press") == 0) {
    /* Pass the whole remainder so `press play sine_30s.hbp` works. */
    char *name = strtok(nullptr, "");
    if (name == nullptr) {
      Serial.println("press grid|motor|setup|show|config|assign|unassign|home|span|up|down|stop|disengage|play [file]");
    } else {
      bench_ui_press(name);
    }
  } else if (strcmp(cmd, "touch") == 0) {
    char *args = strtok(nullptr, "");
    pc_touch_cmd_t tc;
    if (!pc_touch_parse(args != nullptr ? args : "", &tc)) {
      Serial.println("usage: touch <x> <y> <ms>|release|cancel  (800x480, 1..60000 ms)");
    } else {
      bench_ui_touch_cmd(&tc);
      if (tc.kind == PC_TOUCH_CMD_PRESS)
        Serial.printf("touch %d %d %lu ms queued\n", tc.x, tc.y,
                      (unsigned long)tc.duration_ms);
      else
        Serial.println(tc.kind == PC_TOUCH_CMD_RELEASE ? "touch release"
                                                      : "touch cancel");
    }
  } else if (strcmp(cmd, "canstop") == 0) {
    can_transport_stop();
    Serial.println("CAN stopped");
  } else if (strcmp(cmd, "cantiming") == 0) {
    char *a1 = strtok(nullptr, " ");
    ss_twai_timing_t cur;
    can_transport_get_timing(&cur);
    if (a1 == nullptr) {
      Serial.printf("twai timing tseg1=%lu tseg2=%lu sjw=%lu triple=%d quanta=%lu brp=%lu sp=%lu%%\n",
                    (unsigned long)cur.tseg1, (unsigned long)cur.tseg2,
                    (unsigned long)cur.sjw, cur.triple ? 1 : 0,
                    (unsigned long)cur.quanta_hz, (unsigned long)cur.brp,
                    (unsigned long)(((1u + cur.tseg1) * 100u) /
                                    (1u + cur.tseg1 + cur.tseg2)));
    } else {
      char *a2 = strtok(nullptr, " ");
      char *a3 = strtok(nullptr, " ");
      char *a4 = strtok(nullptr, " ");
      if (a2 == nullptr || a3 == nullptr || a4 == nullptr) {
        Serial.println("usage: cantiming [tseg1 tseg2 sjw triple]");
      } else {
        ss_show_status_t sh;
        show_player_snapshot(&sh);
        if (sh.state != SS_SHOW_IDLE) {
          Serial.println("cantiming refused: stop the show first");
        } else {
          const uint32_t t1 = (uint32_t)atoi(a1);
          const uint32_t t2 = (uint32_t)atoi(a2);
          const uint32_t sj = (uint32_t)atoi(a3);
          const bool tr = atoi(a4) != 0;
          if (!can_transport_set_timing(t1, t2, sj, tr)) {
            Serial.printf("cantiming refused: invalid timing %lu/%lu sjw=%lu\n",
                          (unsigned long)t1, (unsigned long)t2,
                          (unsigned long)sj);
          } else {
            can_transport_get_timing(&cur);
            Serial.printf("cantiming set tseg1=%lu tseg2=%lu sjw=%lu triple=%d quanta=%lu brp=%lu sp=%lu%%\n",
                          (unsigned long)cur.tseg1, (unsigned long)cur.tseg2,
                          (unsigned long)cur.sjw, cur.triple ? 1 : 0,
                          (unsigned long)cur.quanta_hz, (unsigned long)cur.brp,
                          (unsigned long)(((1u + cur.tseg1) * 100u) /
                                          (1u + cur.tseg1 + cur.tseg2)));
          }
        }
      }
    }
  } else if (strcmp(cmd, "upgrade") == 0) {
    char *args = strtok(nullptr, " ");
    if (args != nullptr && strcmp(args, "all") == 0) {
      Serial.println(upgrade_manager_start_all() ? "upgrade started"
                                                 : "upgrade refused");
    } else if (args != nullptr && (strcmp(args, "sel") == 0 ||
                                   strcmp(args, "selected") == 0)) {
      Serial.println(upgrade_manager_start_selected() ? "upgrade started"
                                                      : "upgrade refused");
    } else {
      Serial.println("usage: upgrade all|sel");
    }
  } else if (strcmp(cmd, "wifi") == 0) {
    char *arg = strtok(nullptr, " ");
    if (arg != nullptr && strcmp(arg, "setup") == 0) {
      net_manager_setup();
      Serial.println("wifi AP requested");
    } else if (arg != nullptr && strcmp(arg, "ap") == 0) {
      net_manager_ap();
      Serial.println("wifi AP requested");
    } else if (arg != nullptr && strcmp(arg, "newkey") == 0) {
      net_manager_ap_new_key();
      Serial.println("AP key rotation requested");
    } else if (arg != nullptr && strcmp(arg, "off") == 0) {
      net_manager_off();
      Serial.println("wifi off requested");
    } else if (arg != nullptr && strcmp(arg, "forget") == 0) {
      net_manager_forget();
      Serial.println("wifi forget requested");
    } else if (arg != nullptr && strcmp(arg, "retry") == 0) {
      net_manager_retry();
      Serial.println("wifi retry requested");
    } else if (arg != nullptr && strcmp(arg, "scan") == 0) {
      net_manager_scan();
      Serial.println("wifi scan requested");
    } else if (arg != nullptr && strcmp(arg, "list") == 0) {
      for (int i = 0; i < net_manager_scan_count(); ++i)
        Serial.printf("  %d: %s\n", i, net_manager_scan_ssid(i));
    } else if (arg != nullptr && strcmp(arg, "key") == 0) {
      char key[24];
      net_manager_ap_key(key, sizeof(key));
      Serial.println(key[0] ? key : "no setup AP");
    } else {
      char text[128];
      net_manager_status(text, sizeof(text));
      Serial.println(text);
    }
  } else if (strcmp(cmd, "github") == 0) {
    char *arg = strtok(nullptr, " ");
    if (arg != nullptr && strcmp(arg, "check") == 0) {
      net_manager_github_check();
      wait_github(30000u);
    } else if (arg != nullptr && strcmp(arg, "install") == 0) {
      net_manager_github_install();
      wait_github(60000u);
    }
    char text[96];
    github_client_status(text, sizeof(text));
    Serial.println(text);
  } else if (strcmp(cmd, "webget") == 0) {
    char *arg = strtok(nullptr, " ");
    web_get(arg != nullptr ? arg : "/api/status");
  } else if (strcmp(cmd, "service") == 0) {
    char *arg = strtok(nullptr, " ");
    if (arg != nullptr) {
      net_manager_service(strcmp(arg, "on") == 0);
      Serial.printf("service %s requested\n", arg);
    } else {
      Serial.println("usage: service on|off");
    }
  } else if (strcmp(cmd, "panelota") == 0) {
    char text[80] = "idle";
    if (!panel_ota_start(text, sizeof(text))) Serial.println(text);
  } else if (strcmp(cmd, "upstatus") == 0) {
    char text[96];
    upgrade_manager_status(text, sizeof(text));
    Serial.println(text);
  } else if (strcmp(cmd, "image") == 0) {
    char *sub = strtok(nullptr, " ");
    if (sub != nullptr && strcmp(sub, "clear") == 0) {
      const bool removed = firmware_image_clear_fly_store();
      const ss_fw_image_t *img = firmware_image_fly();
      Serial.printf("stored Fly %s; selected %s %s build %lu, %u bytes\n",
                    removed ? "cleared" : "already empty",
                    img ? img->source : "none",
                    img ? img->version : "--",
                    img ? (unsigned long)img->build : 0ul,
                    img ? (unsigned)img->size : 0u);
      return;
    }
    const ss_fw_image_t *img = firmware_image_fly();
    if (img != nullptr)
      Serial.printf("fly image: %s %s build %lu, %u bytes\n", img->source,
                    img->version, (unsigned long)img->build,
                    (unsigned)img->size);
    else
      Serial.println("no fly image");
  } else if (strcmp(cmd, "flash") == 0) {
    char *args = strtok(nullptr, "");
    command_flash(args ? args : (char *)"");
  } else if (strcmp(cmd, "jump") == 0) {
    char *board_s = strtok(nullptr, " ");
    if (board_s == nullptr) {
      Serial.println("usage: jump <board>");
      return;
    }
    Serial.println(katapult_enter_bootloader(atoi(board_s)) ? "enter sent"
                                                           : "enter failed");
  } else if (strcmp(cmd, "play") == 0 || strcmp(cmd, "playopen") == 0) {
    const bool open = strcmp(cmd, "playopen") == 0;
    char *file = strtok(nullptr, " ");
    if (file == nullptr) {
      Serial.printf("usage: %s <file> [cycle|on|off]\n",
                    open ? "playopen" : "play");
    } else {
      char *cyc = strtok(nullptr, " ");
      bool cycle = s_bench_cycle;  /* bench loop intent unless overridden */
      if (cyc != nullptr) {
        if (strcmp(cyc, "on") == 0 || strcmp(cyc, "cycle") == 0) cycle = true;
        else if (strcmp(cyc, "off") == 0) cycle = false;
      }
      char path[160];
      snprintf(path, sizeof(path), "/sdcard/animations/%s", file);
      show_player_bench_open(open);
      if (show_player_start(path, file, cycle)) {
        Serial.printf("%s %s requested (cycle %s)\n", open ? "playopen" : "play",
                      file, cycle ? "on" : "off");
        if (open)
          Serial.println("span store unchanged; homing and span gates skipped");
      } else {
        Serial.println("play refused: CAN not running");
      }
    }
  } else if (strcmp(cmd, "stop") == 0) {
    /* Serial stop for the running animation.  `press stop` only stops a single
     * motor; this is the bench's way to halt the whole show. */
    show_player_stop();
    Serial.println("show stop requested");
  } else if (strcmp(cmd, "cycle") == 0) {
    char *arg = strtok(nullptr, " ");
    if (arg != nullptr && (strcmp(arg, "on") == 0 || strcmp(arg, "off") == 0)) {
      const bool on = strcmp(arg, "on") == 0;
      s_bench_cycle = on;
      show_player_set_cycle(on);
      Serial.printf("cycle %s\n", on ? "on" : "off");
    } else {
      Serial.printf("cycle is %s; usage: cycle on|off\n",
                    s_bench_cycle ? "on" : "off");
    }
  } else if (strcmp(cmd, "put") == 0) {
    char *name = strtok(nullptr, " ");
    if (name == nullptr || name[0] == '\0' || strlen(name) >= sizeof(s_put_name)) {
      Serial.println("usage: put <name>   (then the script lines; end with a lone '.' line)");
    } else {
      bool ok = true;
      for (size_t i = 0; name[i] != '\0'; ++i) {
        const char c = name[i];
        const bool good = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                          (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!good) ok = false;
      }
      if (!ok) {
        Serial.println("put: bad name (letters, digits, . _ - only)");
      } else {
        mkdir("/sdcard/scripts", 0777);
        char path[160];
        snprintf(path, sizeof(path), "/sdcard/scripts/%s", name);
        s_put_file = fopen(path, "w");
        if (s_put_file == nullptr) {
          Serial.printf("put: cannot open %s\n", path);
        } else {
          snprintf(s_put_name, sizeof(s_put_name), "%s", name);
          s_put_bytes = 0;
          s_put_active = true;
          Serial.printf("receiving %s; end with a lone '.' line\n", path);
        }
      }
    }
  } else if (strcmp(cmd, "replay") == 0) {
    char *arg = strtok(nullptr, " ");
    command_replay(arg);
  } else {
    Serial.println("unknown command; try help");
  }
}

}  // namespace

extern "C" void panel_console_begin(void) {
  s_len = 0;
  s_armed = false;
}

extern "C" void panel_console_poll(void) {
  if (s_armed) wait_github_poll();
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;
    /* A stray '\r' before the gate is just part of CRLF input. */
    if (c == '\r') continue;
    /* Disarmed, only the exact arming line is honoured; other lines are
     * buffered and dropped without executing. */
    if (c == '\n') {
      s_line[s_len] = '\0';
      if (s_put_active) {
        /* Receive mode: the line is file content, not a command.  A lone '.'
         * line ends the transfer; anything else is appended and echoed so the
         * serial log reconstructs what landed on the SD. */
        if (s_len == 1 && s_line[0] == '.') {
          fflush(s_put_file);
          fclose(s_put_file);
          s_put_file = nullptr;
          s_put_active = false;
          Serial.printf("put %s done (%u bytes)\n", s_put_name,
                        (unsigned)s_put_bytes);
        } else {
          fwrite(s_line, 1, s_len, s_put_file);
          fputc('\n', s_put_file);
          s_put_bytes += s_len + 1;
          Serial.printf("> %s\n", s_line);
        }
        s_len = 0;
      } else if (!s_armed) {
        /* "enable" or a bare Enter arms the console. */
        if (s_len == 0 || strcmp(s_line, "enable") == 0) {
          s_armed = true;
          Serial.println("panel console enabled");
        } else if (strcmp(s_line, "stop") == 0) {
          /* Precaution: halting a running show is honoured even while the console
           * is unarmed, so a bench session never traps a motion behind the
           * arming gate.  Stopping is the protecting direction. */
          show_player_stop();
          Serial.println("show stop requested");
        }
      } else if (s_len > 0) {
        execute(s_line);
      }
      s_len = 0;
    } else if (s_len + 1 < sizeof(s_line)) {
      s_line[s_len++] = static_cast<char>(c);
    }
  }
}

#else

extern "C" void panel_console_begin(void) {}
extern "C" void panel_console_poll(void) {}

#endif /* SS_BENCH_CONSOLE */
