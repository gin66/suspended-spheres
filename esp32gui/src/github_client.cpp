#include "github_client.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <WiFi.h>
#include <esp_crt_bundle.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_system.h>
#include <time.h>

#include <cstdio>
#include <cstring>
#include <strings.h>

#include "app_log.h"
#include "firmware_image.h"
#include "net_core.h"
#include "panel_ota.h"
#include "panel_update.h"
#include "release_core.h"

#ifndef SS_GITHUB_OWNER
#define SS_GITHUB_OWNER ""
#endif
#ifndef SS_GITHUB_REPO
#define SS_GITHUB_REPO ""
#endif
#ifndef SS_FW_VERSION
#define SS_FW_VERSION "dev"
#endif
#ifndef SS_BUILD_ID
#define SS_BUILD_ID 0
#endif

namespace {

char s_status[96] = "not queried";
/* release.json and its parse are ~7 KiB.  Keep them in PSRAM: the TLS
 * handshake needs the internal heap for the certificate verify, and the
 * precompiled mbedTLS library allocates there. */
constexpr size_t kReleaseCap = 4096;
char *s_release = nullptr;
rc_release_t *s_release_meta = nullptr;
net_github_result_t s_result;
bool s_have_release = false;
bool s_fly_update = false;

bool ensure_buffers(void) {
  if (s_release == nullptr)
    s_release = (char *)heap_caps_malloc(kReleaseCap, MALLOC_CAP_SPIRAM);
  if (s_release_meta == nullptr)
    s_release_meta =
        (rc_release_t *)heap_caps_malloc(sizeof(rc_release_t), MALLOC_CAP_SPIRAM);
  if (s_release == nullptr)
    s_release = (char *)heap_caps_malloc(kReleaseCap, MALLOC_CAP_INTERNAL);
  if (s_release_meta == nullptr)
    s_release_meta =
        (rc_release_t *)heap_caps_malloc(sizeof(rc_release_t), MALLOC_CAP_INTERNAL);
  return s_release != nullptr && s_release_meta != nullptr;
}

bool sntp_valid(void) { return time(nullptr) > 1700000000; }

/* esp_http_client keeps the response header list private; the Location of a
 * redirect has to be taken from the header event. */
struct hop_location_t {
  char location[1200];
};

esp_err_t hop_event(esp_http_client_event_t *e) {
  if (e->event_id == HTTP_EVENT_ON_HEADER && e->header_key != nullptr &&
      e->header_value != nullptr && e->user_data != nullptr &&
      strcasecmp(e->header_key, "Location") == 0) {
    auto *h = (hop_location_t *)e->user_data;
    std::snprintf(h->location, sizeof(h->location), "%s", e->header_value);
  }
  return ESP_OK;
}

bool fetch(const char *url, size_t max, uint8_t **out, size_t *out_len) {
  /* GitHub answers /releases/... with a 302 to release-assets.  Resolve the
   * redirects here (each hop is checked against the pinned hosts) and use
   * ESP-IDF's client.  Arduino's NetworkClientSecure polls with
   * mbedtls_ssl_read(NULL, 0); a TLS 1.3 post-handshake message arriving in a
   * long download makes that poll fail with MBEDTLS_ERR_SSL_BAD_INPUT_DATA
   * (seen at ~64 KB of a 124 KB asset).  Small JSON responses finish first,
   * which is why only install failed.  Pin TLS 1.2 only if a future bundle
   * verifies GitHub's TLS 1.2 chain; forcing it made the bundle reject it. */
  String target(url);
  for (int hop = 0; hop < 6; ++hop) {
    hop_location_t loc;
    loc.location[0] = '\0';
    SS_LOGI("github", "hop %d free=%u largest=%u", hop,
            (unsigned)ESP.getFreeHeap(),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    esp_http_client_config_t cfg = {};
    cfg.url = target.c_str();
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.disable_auto_redirect = true;
    cfg.addr_type = HTTP_ADDR_TYPE_INET;
    cfg.timeout_ms = 20000;
    cfg.buffer_size = 4096;
    cfg.buffer_size_tx = 2048;
    cfg.user_agent = "suspended-spheres";
    cfg.event_handler = hop_event;
    cfg.user_data = &loc;
    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (cli == nullptr) {
      std::snprintf(s_status, sizeof(s_status), "error: client init");
      SS_LOGW("github", "%s", s_status);
      return false;
    }
    esp_err_t err = esp_http_client_open(cli, 0);
    if (err != ESP_OK) {
      std::snprintf(s_status, sizeof(s_status), "error: connect %s",
                    esp_err_to_name(err));
      SS_LOGW("github", "%s", s_status);
      esp_http_client_cleanup(cli);
      return false;
    }
    const int64_t size = esp_http_client_fetch_headers(cli);
    const int code = esp_http_client_get_status_code(cli);
    if (code == 301 || code == 302 || code == 303 || code == 307 ||
        code == 308) {
      String location(loc.location);
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
      if (location.length() == 0) {
        std::snprintf(s_status, sizeof(s_status), "error: bad redirect");
        SS_LOGW("github", "%s", s_status);
        return false;
      }
      if (!net_github_url_ok(location.c_str(), SS_GITHUB_OWNER,
                            SS_GITHUB_REPO)) {
        std::snprintf(s_status, sizeof(s_status), "error: redirect host");
        SS_LOGW("github", "%s", s_status);
        return false;
      }
      target = location;
      continue;
    }
    if (code != 200) {
      std::snprintf(s_status, sizeof(s_status), "error: HTTP %d", code);
      SS_LOGW("github", "%s", s_status);
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
      return false;
    }
    if (size <= 0 || (size_t)size > max) {
      std::snprintf(s_status, sizeof(s_status), "error: bad size %d",
                    (int)size);
      SS_LOGW("github", "%s", s_status);
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
      return false;
    }
    SS_LOGI("github", "hop %d HTTP %d size %d", hop, code, (int)size);
    /* One spare byte: fetch_manifest parses the buffer as a C string. */
    uint8_t *buf =
        (uint8_t *)heap_caps_malloc((size_t)size + 1u, MALLOC_CAP_SPIRAM);
    if (buf == nullptr)
      buf = (uint8_t *)heap_caps_malloc((size_t)size + 1u, MALLOC_CAP_INTERNAL);
    if (buf == nullptr) {
      std::snprintf(s_status, sizeof(s_status), "error: no memory");
      SS_LOGW("github", "%s", s_status);
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
      return false;
    }
    size_t off = 0;
    const uint32_t start = millis();
    panel_update_progress(0);
    if ((size_t)size > 32768u) {
      /* GitHub's edge can close a long TLS response on this panel after a few
       * records. Pull the body in 64 KiB ranges, but keep the partial bytes:
       * a short read or socket EAGAIN retries from the exact offset in a fresh
       * connection. */
      constexpr size_t kRange = 512u * 1024u;
      constexpr int kRangeTries = 20;
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
      while (off < (size_t)size && (uint32_t)(millis() - start) < 600000u) {
        const size_t chunk_end =
            (size_t)size - off > kRange ? off + kRange : (size_t)size;
        int tries = 0;
        while (off < chunk_end && tries < kRangeTries &&
               (uint32_t)(millis() - start) < 600000u) {
          char range[48];
          std::snprintf(range, sizeof(range), "bytes=%u-%u", (unsigned)off,
                        (unsigned)(chunk_end - 1u));
          esp_http_client_config_t rcfg = {};
          rcfg.url = target.c_str();
          rcfg.crt_bundle_attach = esp_crt_bundle_attach;
          rcfg.disable_auto_redirect = true;
          rcfg.addr_type = HTTP_ADDR_TYPE_INET;
          rcfg.timeout_ms = 30000;
          rcfg.buffer_size = 4096;
          rcfg.buffer_size_tx = 2048;
          rcfg.user_agent = "suspended-spheres";
          esp_http_client_handle_t rc = esp_http_client_init(&rcfg);
          if (rc == nullptr) {
            std::snprintf(s_status, sizeof(s_status), "error: range init");
            break;
          }
          esp_http_client_set_header(rc, "Range", range);
          esp_err_t rerr = esp_http_client_open(rc, 0);
          if (rerr == ESP_OK) esp_http_client_fetch_headers(rc);
          const int rcode =
              rerr == ESP_OK ? esp_http_client_get_status_code(rc) : 0;
          if (rcode == 206) {
            while (off < chunk_end) {
              size_t part = chunk_end - off;
              if (part > 16384u) part = 16384u;
              const int r = esp_http_client_read(rc, (char *)buf + off,
                                                (int)part);
              if (r <= 0) break;
              off += (size_t)r;
              panel_update_progress((int)((off * 100u) / (size_t)size));
            }
          } else {
            std::snprintf(s_status, sizeof(s_status), "error: range %d",
                          rcode);
          }
          esp_http_client_close(rc);
          esp_http_client_cleanup(rc);
          if (off < chunk_end) {
            ++tries;
            SS_LOGW("github", "range retry %d at %u/%u", tries,
                    (unsigned)off, (unsigned)size);
            vTaskDelay(pdMS_TO_TICKS(500));
          }
        }
        if (off < chunk_end) {
          if (std::strncmp(s_status, "error", 5) != 0)
            std::snprintf(s_status, sizeof(s_status),
                          "error: range read %u/%u", (unsigned)off,
                          (unsigned)size);
          break;
        }
      }
    } else {
      while (off < (size_t)size && (uint32_t)(millis() - start) < 120000u) {
        size_t want = (size_t)size - off;
        if (want > 16384u) want = 16384u;
        const int got = esp_http_client_read(cli, (char *)buf + off, (int)want);
        if (got <= 0) {
          if (esp_http_client_is_complete_data_received(cli)) break;
          if (got < 0) break;
          vTaskDelay(pdMS_TO_TICKS(10));
          continue;
        }
        off += (size_t)got;
        panel_update_progress((int)((off * 100u) / (size_t)size));
      }
      esp_http_client_close(cli);
      esp_http_client_cleanup(cli);
    }
    buf[off] = '\0';
    if (off != (size_t)size) {
      heap_caps_free(buf);
      if (std::strncmp(s_status, "error", 5) != 0)
        std::snprintf(s_status, sizeof(s_status), "error: short read %u/%d",
                      (unsigned)off, (int)size);
      SS_LOGW("github", "%s", s_status);
      return false;
    }
    *out = buf;
    *out_len = off;
    return true;
  }
  std::snprintf(s_status, sizeof(s_status), "error: redirect loop");
  SS_LOGW("github", "%s", s_status);
  return false;
}

bool fetch_text(const char *url, char *out, size_t cap) {
  uint8_t *data = nullptr;
  size_t len = 0;
  if (!fetch(url, cap - 1, &data, &len)) return false;
  std::memcpy(out, data, len);
  out[len] = '\0';
  heap_caps_free(data);
  return true;
}

bool is_json_asset(const char *asset) {
  const size_t n = std::strlen(asset);
  return n >= 5 && std::strcmp(asset + n - 5, ".json") == 0;
}

bool fetch_manifest(const rc_release_t *rel, const char *asset,
                    const char *target, rc_manifest_t *m) {
  char url[512];
  std::snprintf(url, sizeof(url),
                "https://github.com/%s/%s/releases/download/%s/%s",
                SS_GITHUB_OWNER, SS_GITHUB_REPO, rel->tag, asset);
  if (!net_github_url_ok(url, SS_GITHUB_OWNER, SS_GITHUB_REPO)) {
    std::snprintf(s_status, sizeof(s_status), "error: asset host");
    SS_LOGW("github", "%s", s_status);
    return false;
  }
  /* Parse straight from the fetched buffer: a 4 KiB local here was what
   * pushed the install path over the net task stack while TLS was running. */
  uint8_t *data = nullptr;
  size_t len = 0;
  if (!fetch(url, 4095u, &data, &len)) return false;
  const int parsed = rc_manifest_parse((const char *)data, m);
  heap_caps_free(data);
  if (parsed != 0) {
    std::snprintf(s_status, sizeof(s_status), "error: bad manifest");
    SS_LOGW("github", "%s", s_status);
    return false;
  }
  if (std::strcmp(m->target, target) != 0 || std::strcmp(m->kind, "app") != 0) {
    std::snprintf(s_status, sizeof(s_status), "error: wrong target/kind");
    SS_LOGW("github", "%s", s_status);
    return false;
  }
  return true;
}

bool fetch_bin(const rc_release_t *rel, const rc_manifest_t *m, size_t max,
               uint8_t **data, size_t *len) {
  char url[512];
  std::snprintf(url, sizeof(url),
                "https://github.com/%s/%s/releases/download/%s/%s",
                SS_GITHUB_OWNER, SS_GITHUB_REPO, rel->tag, m->file);
  if (!net_github_url_ok(url, SS_GITHUB_OWNER, SS_GITHUB_REPO)) {
    std::snprintf(s_status, sizeof(s_status), "error: asset host");
    return false;
  }
  return fetch(url, max, data, len);
}

bool fly_needs_update(const rc_release_t *rel) {
  if (rel == nullptr || !rel->fly.present) return false;
  const ss_fw_image_t *local = firmware_image_fly();
  return local == nullptr || rel->fly.build > local->build;
}

void install_release(const rc_release_t *rel) {
  const bool need_fly = fly_needs_update(rel);
  const bool need_panel = rel->panel.present && rel->panel.build > SS_BUILD_ID;
  bool fly_stored = false;
  rc_manifest_t fly_m;
  uint8_t *fly_bin = nullptr;
  size_t fly_len = 0;
  bool fly_ok = false;
  if (need_fly) {
    for (int i = 0; i < rel->fly.asset_count; ++i) {
      if (!is_json_asset(rel->fly.assets[i])) continue;
      if (fetch_manifest(rel, rel->fly.assets[i], RC_TARGET_FLY, &fly_m)) {
        fly_ok = true;
        break;
      }
    }
  }
  if (need_fly) panel_update_stage("node image");
  if (fly_ok &&
      fetch_bin(rel, &fly_m, 2u * 1024u * 1024u, &fly_bin, &fly_len)) {
    char text[80];
    fly_stored = firmware_image_store_fly(&fly_m, fly_bin, fly_len, text,
                                          sizeof(text));
    if (fly_stored)
      SS_LOGI("github", "Fly stored: %s", text);
    else
      SS_LOGW("github", "Fly store failed: %s", text);
    heap_caps_free(fly_bin);
  }

  if (!need_panel) {
    char version[16] = "--";
    if (rel->fly.present) rc_semver_format(&rel->fly.version, version);
    if (need_fly && !fly_stored) {
      std::snprintf(s_status, sizeof(s_status), "node store failed");
    } else if (need_fly) {
      s_fly_update = false;
      panel_update_clear();
      panel_ota_set_note(fly_stored ? "node stored; panel current"
                                    : "node store failed");
      std::snprintf(s_status, sizeof(s_status), "node %s stored", version);
    } else {
      std::snprintf(s_status, sizeof(s_status), "nothing to apply");
    }
    SS_LOGI("github", "%s", s_status);
    return;
  }

  rc_manifest_t panel_m;
  bool panel_ok = false;
  if (rel->panel.present) {
    for (int i = 0; i < rel->panel.asset_count; ++i) {
      if (!is_json_asset(rel->panel.assets[i])) continue;
      if (fetch_manifest(rel, rel->panel.assets[i], RC_TARGET_PANEL,
                         &panel_m)) {
        panel_ok = true;
        break;
      }
    }
  }
  if (!panel_ok) {
    std::snprintf(s_status, sizeof(s_status), "panel asset unavailable");
    SS_LOGW("github", "%s", s_status);
    return;
  }
  panel_update_begin("panel image");
  uint8_t *panel_bin = nullptr;
  size_t panel_len = 0;
  if (!fetch_bin(rel, &panel_m, 6u * 1024u * 1024u, &panel_bin, &panel_len)) {
    panel_update_error(s_status);
    return;
  }
  panel_update_begin_write();
  /* The main loop blanks the backlight after the overlay has been visible;
   * write only then, so a cache stall cannot draw a garbled frame. */
  for (int i = 0; i < 40 && !panel_update_blanked(); ++i)
    vTaskDelay(pdMS_TO_TICKS(100));
  char text[80];
  const bool ok = panel_ota_apply(&panel_m, panel_bin, panel_len, text,
                                  sizeof(text));
  heap_caps_free(panel_bin);
  if (!ok) {
    std::snprintf(s_status, sizeof(s_status), "panel: %s", text);
    SS_LOGE("github", "panel install failed: %s", text);
    panel_update_error(text);
    return;
  }
  panel_update_done("rebooting");
  std::snprintf(s_status, sizeof(s_status), "installed; rebooting");
  vTaskDelay(pdMS_TO_TICKS(500));
  esp_restart();
}

}  // namespace

extern "C" void github_client_check(void) {
  if (SS_GITHUB_OWNER[0] == '\0' || SS_GITHUB_REPO[0] == '\0') {
    std::snprintf(s_status, sizeof(s_status), "error: repo not configured");
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    std::snprintf(s_status, sizeof(s_status), "error: WiFi off");
    return;
  }
  if (!ensure_buffers()) {
    std::snprintf(s_status, sizeof(s_status), "error: no memory");
    SS_LOGW("github", "%s", s_status);
    return;
  }
  char reason[80];
  if (!net_github_enabled(sntp_valid(), reason, sizeof(reason))) {
    std::snprintf(s_status, sizeof(s_status), "error: %s", reason);
    return;
  }
  char url[288];
  /* The timestamp busts the edge cache on releases/latest; the tag-specific
   * asset URL is immutable and does not need it. */
  std::snprintf(url, sizeof(url),
                "https://github.com/%s/%s/releases/latest/download/release.json?ts=%lu",
                SS_GITHUB_OWNER, SS_GITHUB_REPO,
                (unsigned long)time(nullptr));
  std::snprintf(s_status, sizeof(s_status), "checking...");
  if (!fetch_text(url, s_release, kReleaseCap)) return;

  rc_release_t &rel = *s_release_meta;
  if (rc_release_parse(s_release, s_release_meta) != 0) {
    std::snprintf(s_status, sizeof(s_status), "error: invalid release.json");
    s_have_release = false;
    return;
  }
  const bool panel_ok = net_github_check(s_release, SS_BUILD_ID, &s_result) == 0;
  if (!panel_ok && !rel.fly.present) {
    std::snprintf(s_status, sizeof(s_status), "error: %s", s_result.reason);
    s_have_release = false;
    s_fly_update = false;
    return;
  }
  s_fly_update = fly_needs_update(&rel);
  s_have_release = true;

  if (s_result.update_available) {
    std::snprintf(s_status, sizeof(s_status), "newer %s  you %s",
                  s_result.version, SS_FW_VERSION);
  } else if (s_fly_update) {
    char version[16] = "--";
    if (rel.fly.present) rc_semver_format(&rel.fly.version, version);
    std::snprintf(s_status, sizeof(s_status), "node %s  you %s", version,
                  SS_FW_VERSION);
  } else if (s_result.build == SS_BUILD_ID) {
    std::snprintf(s_status, sizeof(s_status), "same %s", s_result.version);
  } else {
    std::snprintf(s_status, sizeof(s_status), "older %s", s_result.version);
  }
  SS_LOGI("github", "%s", s_status);
}

extern "C" void github_client_install(void) {
  if (!s_have_release || (!s_result.update_available && !s_fly_update)) {
    std::snprintf(s_status, sizeof(s_status), "no update checked");
    SS_LOGW("github", "%s", s_status);
    return;
  }
  panel_update_clear();
  rc_release_t &rel = *s_release_meta;
  if (rc_release_parse(s_release, s_release_meta) != 0) {
    std::snprintf(s_status, sizeof(s_status), "bad release.json");
    SS_LOGW("github", "%s", s_status);
    return;
  }
  install_release(&rel);
}

extern "C" void github_client_status(char *out, unsigned len) {
  if (out == nullptr || len == 0) return;
  std::snprintf(out, len, "%s", s_status);
}

extern "C" bool github_client_update_available(void) {
  return s_have_release && (s_result.update_available || s_fly_update);
}
