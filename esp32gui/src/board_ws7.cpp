#include "board_ws7.h"

#include "app_log.h"


#ifdef ARDUINO_WAVESHARE_ESP32_S3_TOUCH_LCD_7

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <Wire.h>
#include <driver/spi_master.h>
#include <esp_cache.h>
#include <esp_heap_caps.h>
#include <esp_idf_version.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_rgb.h>
#include <esp_lcd_types.h>
#include <esp_log.h>
#include <lvgl.h>

#include <cstring>

static const char* TAG __attribute__((unused)) = "board_ws7";

/* RGB timing defaults. A project can override any of these in platformio.ini,
 * e.g. -DBOARD_WS7_HSYNC_BACK_PORCH=20, but these are the proven Waveshare 7"
 * values; wider porches (10/20/16) made the OTA stripes worse on this panel. */
#ifndef BOARD_WS7_HSYNC_PULSE_WIDTH
#define BOARD_WS7_HSYNC_PULSE_WIDTH 4
#endif
#ifndef BOARD_WS7_HSYNC_BACK_PORCH
#define BOARD_WS7_HSYNC_BACK_PORCH 8
#endif
#ifndef BOARD_WS7_HSYNC_FRONT_PORCH
#define BOARD_WS7_HSYNC_FRONT_PORCH 8
#endif
#ifndef BOARD_WS7_VSYNC_PULSE_WIDTH
#define BOARD_WS7_VSYNC_PULSE_WIDTH 4
#endif
#ifndef BOARD_WS7_VSYNC_BACK_PORCH
#define BOARD_WS7_VSYNC_BACK_PORCH 8
#endif
#ifndef BOARD_WS7_VSYNC_FRONT_PORCH
#define BOARD_WS7_VSYNC_FRONT_PORCH 8
#endif
#ifndef BOARD_WS7_PCLK_IDLE_HIGH
#define BOARD_WS7_PCLK_IDLE_HIGH 1
#endif
#ifndef BOARD_WS7_PCLK_ACTIVE_NEG
/* Waveshare's reference config for this panel samples on the falling edge. */
#define BOARD_WS7_PCLK_ACTIVE_NEG 1
#endif
#ifndef BOARD_WS7_PCLK_HZ
#define BOARD_WS7_PCLK_HZ (16 * 1000 * 1000)
#endif
#ifndef BOARD_WS7_FULL_FRAME
#define BOARD_WS7_FULL_FRAME 0
#endif

static uint16_t s_output_shadow = 0;  // 12-bit shadow of CH422G output

/*
 * CH422G uses four different I2C addresses (8-bit):
 *   0x48 = WR-SET  (configuration register)
 *   0x46 = WR-OC   (open-collector settings)
 *   0x70 = WR-IO   (output data for IO0-IO7)
 *   0x4D = RD-IO   (read input data for IO0-IO7)
 *
 * For Arduino Wire (7-bit addresses), shift right by 1:
 *   0x24, 0x23, 0x38, 0x26
 */

static esp_err_t ws7_write_set(uint8_t data) {
  Wire.beginTransmission(0x24);  // 7-bit: 0x48 >> 1
  Wire.write(data);
  esp_err_t err = (Wire.endTransmission() == 0) ? ESP_OK : ESP_FAIL;
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Write WR-SET (0x48) failed");
  }
  return err;
}

static esp_err_t ws7_write_oc(uint8_t data) {
  Wire.beginTransmission(0x23);  // 7-bit: 0x46 >> 1
  Wire.write(data);
  esp_err_t err = (Wire.endTransmission() == 0) ? ESP_OK : ESP_FAIL;
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Write WR-OC (0x46) failed");
  }
  return err;
}

static esp_err_t ws7_write_io(uint8_t data) {
  Wire.beginTransmission(0x38);  // 7-bit: 0x70 >> 1
  Wire.write(data);
  esp_err_t err = (Wire.endTransmission() == 0) ? ESP_OK : ESP_FAIL;
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Write WR-IO (0x70) failed");
  }
  return err;
}

static esp_err_t ws7_read_io(uint8_t* data) {
  /* RD-IO is a pure read from 0x4D (7-bit 0x26). A preceding write probes
   * 0x4C, which is not a CH422G command. On Arduino 3 that probe is
   * i2c_master_probe, and a NACK fails the read before the data byte. */
  int bytes = Wire.requestFrom((uint8_t)0x26, (size_t)1);
  if (bytes > 0) {
    *data = (uint8_t)Wire.read();
    return ESP_OK;
  }
  return ESP_FAIL;
}

static esp_err_t ws7_init_ch422g(void) {
  // Write the three initialization registers (matching power-on defaults)
  esp_err_t err = ws7_write_set(0x01);  // WR-SET: IO_OE=1 (output mode)
  if (err != ESP_OK) return err;

  err = ws7_write_oc(0x0F);  // WR-OC: default
  if (err != ESP_OK) return err;

  return ws7_write_io(0xFF);  // WR-IO: all outputs high
}

static esp_err_t ws7_update_bit(uint8_t bit, bool value) {
  /* Touch, the SHT45 and this expander share Wire. The shadow has to move
   * together with the bytes on the bus, or a concurrent setter publishes a
   * USB_SEL level the chip never received. */
  if (board_ws7_i2c_lock(100) != ESP_OK) return ESP_ERR_TIMEOUT;

  uint16_t reg = s_output_shadow;
  if (value) {
    reg |= (1u << bit);
  } else {
    reg &= ~(1u << bit);
  }

  esp_err_t err = ws7_write_io((uint8_t)(reg & 0xFF));
  if (err == ESP_OK) {
    uint8_t wr_oc = (uint8_t)((reg >> 8) & 0xFF);
    if (wr_oc) err = ws7_write_oc(wr_oc);
  }
  /* Publish the level only after the chip ACKs. A failed write must leave
   * the shadow at the last level the CH422G actually took. */
  if (err == ESP_OK) s_output_shadow = reg;

  board_ws7_i2c_unlock();
  return err;
}

esp_err_t board_ws7_expander_init(void) {
  ESP_LOGI(TAG, "Initializing CH422G expander (SDA=%d, SCL=%d)",
           BOARD_WS7_I2C_SDA, BOARD_WS7_I2C_SCL);

  Wire.begin(BOARD_WS7_I2C_SDA, BOARD_WS7_I2C_SCL, 400000);

  // Verify communication: read RD-IO register
  uint8_t readback = 0;
  esp_err_t err = ws7_read_io(&readback);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "I2C read from CH422G failed");
    return err;
  }

  ESP_LOGI(TAG, "CH422G ACK, readback=0x%02X", readback);

  // Initialize shadow with all outputs high (default power-on state)
  s_output_shadow = 0xFFF;

  // Initialize CH422G with power-on defaults
  err = ws7_init_ch422g();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "CH422G init failed");
    return err;
  }

  // Turn backlight OFF immediately (IO2 = 0)
  err = ws7_update_bit(BOARD_WS7_IO_LCD_BL, false);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Could not turn off backlight immediately");
  }

  ESP_LOGI(TAG, "CH422G expander initialized successfully");
  return ESP_OK;
}

esp_err_t board_ws7_backlight(bool on) {
  return ws7_update_bit(BOARD_WS7_IO_LCD_BL, on);
}

esp_err_t board_ws7_touch_reset_assert(void) {
  return ws7_update_bit(BOARD_WS7_IO_TP_RST, false);  // LOW = assert reset
}

esp_err_t board_ws7_touch_reset_release(void) {
  esp_err_t err = ws7_update_bit(BOARD_WS7_IO_TP_RST, true);  // HIGH = release
  if (err == ESP_OK) {
    vTaskDelay(pdMS_TO_TICKS(50));  // Wait for GT911 to stabilize
  }
  return err;
}

esp_err_t board_ws7_panel_reset(void) {
  /* Rev 1.2 (ST7262): idle high, then >= 10 ms low and >= 120 ms after
   * release. Use the conservative 20/200 ms figures: they cost nothing on
   * boot and cover a panel that was left in an odd state by a previous run
   * (the reset line is shared through the CH422G, so an MCU-only reset does
   * not otherwise recover it). */
  esp_err_t err = ws7_update_bit(BOARD_WS7_IO_LCD_RST, true);
  if (err == ESP_OK) {
    vTaskDelay(pdMS_TO_TICKS(10));
    err = ws7_update_bit(BOARD_WS7_IO_LCD_RST, false);  // LOW = assert reset
  }
  if (err == ESP_OK) {
    vTaskDelay(pdMS_TO_TICKS(20));
    err = ws7_update_bit(BOARD_WS7_IO_LCD_RST, true);  // HIGH = release
    if (err == ESP_OK) {
      vTaskDelay(pdMS_TO_TICKS(200));  // panel initialization time
    }
  }
  return err;
}

esp_err_t board_ws7_sd_select(bool select) {
  // SD_CS is active-LOW: true -> drive LOW
  return ws7_update_bit(BOARD_WS7_IO_SD_CS, !select);
}

esp_err_t board_ws7_set_usb_mode(bool usb) {
  // USB_SEL: HIGH = CAN, LOW = USB
  // usb=true  -> IO5 LOW  -> USB mode
  // usb=false -> IO5 HIGH -> CAN mode
  const esp_err_t err = ws7_update_bit(BOARD_WS7_IO_USB_SEL, !usb);

  uint8_t io = 0;
  esp_err_t rd = ESP_ERR_TIMEOUT;
  if (board_ws7_i2c_lock(50) == ESP_OK) {
    rd = ws7_read_io(&io);
    board_ws7_i2c_unlock();
  }
  const bool want_can = !usb;
  const bool read_can = (io & (1u << BOARD_WS7_IO_USB_SEL)) != 0;
  if (err != ESP_OK || rd != ESP_OK || read_can != want_can) {
    ESP_LOGW(TAG, "USB_SEL %s: write %s, RD-IO 0x%02X (%s), bit5=%d shadow=%d",
             want_can ? "CAN" : "USB", esp_err_to_name(err), io,
             esp_err_to_name(rd), read_can ? 1 : 0,
             board_ws7_can_available() ? 1 : 0);
  }
  return err;
}

bool board_ws7_can_available(void) {
  // IO5 high = CAN available
  return (s_output_shadow & (1 << BOARD_WS7_IO_USB_SEL)) != 0;
}

esp_err_t board_ws7_read_can_available(bool* can) {
  if (!can) return ESP_ERR_INVALID_ARG;

  if (board_ws7_i2c_lock(50) != ESP_OK) return ESP_ERR_TIMEOUT;
  uint8_t io = 0;
  const esp_err_t err = ws7_read_io(&io);
  board_ws7_i2c_unlock();
  if (err != ESP_OK) return err;

  *can = (io & (1 << BOARD_WS7_IO_USB_SEL)) != 0;
  return ESP_OK;
}

// --- RGB panel + LVGL display (S4) ---

static esp_lcd_panel_handle_t s_rgb_panel = NULL;
static lv_display_t* s_lv_display = NULL;

/* Scratch buffer for a compile-time rotation other than landscape. The
 * product build leaves LVGL at rotation 0 and does not allocate this.
 * Runtime 180° is a second, separate mirror applied while copying into the
 * back framebuffer. */
static uint8_t* s_rot_buf = NULL;
static volatile uint32_t s_flush_count = 0;
static volatile uint32_t s_last_flush_ms = 0;
static volatile uint32_t s_frame_flushes = 0;
static volatile uint32_t s_frame_flush_ms = 0;

/* Two PSRAM framebuffers. The DMA scans a 20-line internal bounce filled
 * from s_fb[s_front]. LVGL bands are copied into s_fb[s_back]. On the last
 * band the refill takes the back buffer at the next frame boundary. */
static uint8_t* s_fb[2] = {nullptr, nullptr};
static int s_front = 0;
static int s_back = 1;
static bool s_rot180 = false;
static volatile uint32_t s_frame_gen = 0;
static bool s_dirty = false;
static bool s_full_copy = true;
static int s_dirty_x1 = 0;
static int s_dirty_y1 = 0;
static int s_dirty_x2 = 0;
static int s_dirty_y2 = 0;

static const int kFbW = BOARD_WS7_SCREEN_WIDTH;
static const int kFbH = BOARD_WS7_SCREEN_HEIGHT;
static const int kBpp = 2;
/* Espressif's floor for this panel's drift. Two of these live in internal
 * RAM; the DMA scans them instead of PSRAM. */
static const int kBounceLines = 20;

/* Cache_WriteBack_Addr freezes the data cache, and masks interrupts, for the
 * whole call. One writeback of a framebuffer holds that freeze across the
 * bounce refill. The refill then misses, the driver restarts the scan, and
 * the panel flashes. 256 B is a few microseconds, inside the 20-line window. */
static const size_t kMsyncChunk = 256;

static void ws7_msync(uint8_t* p, size_t bytes) {
  if (p == nullptr || bytes == 0) return;
  while (bytes > 0) {
    const size_t n = bytes > kMsyncChunk ? kMsyncChunk : bytes;
    esp_cache_msync(p, n,
                    ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    p += n;
    bytes -= n;
  }
}

static bool IRAM_ATTR ws7_frame_cb(esp_lcd_panel_handle_t panel,
                                   const esp_lcd_rgb_panel_event_data_t* edata,
                                   void* user_ctx) {
  (void)panel;
  (void)edata;
  (void)user_ctx;
  s_frame_gen = s_frame_gen + 1;
  return false;
}

static void ws7_note_dirty(int x1, int y1, int x2, int y2) {
  if (x1 < 0) x1 = 0;
  if (y1 < 0) y1 = 0;
  if (x2 > kFbW - 1) x2 = kFbW - 1;
  if (y2 > kFbH - 1) y2 = kFbH - 1;
  if (x1 > x2 || y1 > y2) return;
  if (!s_dirty) {
    s_dirty_x1 = x1;
    s_dirty_y1 = y1;
    s_dirty_x2 = x2;
    s_dirty_y2 = y2;
    s_dirty = true;
    return;
  }
  if (x1 < s_dirty_x1) s_dirty_x1 = x1;
  if (y1 < s_dirty_y1) s_dirty_y1 = y1;
  if (x2 > s_dirty_x2) s_dirty_x2 = x2;
  if (y2 > s_dirty_y2) s_dirty_y2 = y2;
}

static void ws7_blit_straight(const lv_area_t* area, const uint8_t* px) {
  const int w = (int)lv_area_get_width(area);
  const int h = (int)lv_area_get_height(area);
  if (w <= 0 || h <= 0 || s_fb[s_back] == nullptr) return;
  const int stride = kFbW * kBpp;
  for (int row = 0; row < h; ++row) {
    uint8_t* dst =
        s_fb[s_back] + (area->y1 + row) * stride + area->x1 * kBpp;
    const uint8_t* src = px + (size_t)row * (size_t)w * kBpp;
    memcpy(dst, src, (size_t)w * kBpp);
    /* The bounce refill reads the other buffer through the same cache. A
     * row left dirty here is written back inside that interrupt. */
    ws7_msync(dst, (size_t)w * kBpp);
  }
  ws7_note_dirty(area->x1, area->y1, area->x2, area->y2);
}

static void ws7_blit_180(const lv_area_t* area, const uint8_t* px) {
  const int w = (int)lv_area_get_width(area);
  const int h = (int)lv_area_get_height(area);
  if (w <= 0 || h <= 0 || s_fb[s_back] == nullptr) return;
  const uint16_t* src = reinterpret_cast<const uint16_t*>(px);
  uint16_t* fb = reinterpret_cast<uint16_t*>(s_fb[s_back]);
  for (int row = 0; row < h; ++row) {
    const int dy = (kFbH - 1) - (area->y1 + row);
    uint16_t* dst = fb + dy * kFbW + ((kFbW - 1) - (area->x1 + w - 1));
    const uint16_t* srow = src + row * w;
    for (int col = 0; col < w; ++col) dst[w - 1 - col] = srow[col];
    ws7_msync(reinterpret_cast<uint8_t*>(dst), (size_t)w * kBpp);
  }
  ws7_note_dirty((kFbW - 1) - area->x2, (kFbH - 1) - area->y2,
                 (kFbW - 1) - area->x1, (kFbH - 1) - area->y1);
}

static void ws7_blit_area(lv_display_t* disp, const lv_area_t* area,
                          uint8_t* px_map) {
  const lv_display_rotation_t rot = lv_display_get_rotation(disp);
  if (rot == LV_DISPLAY_ROTATION_0 || s_rot_buf == nullptr) {
    if (s_rot180) ws7_blit_180(area, px_map);
    else ws7_blit_straight(area, px_map);
    return;
  }

  /* Compile-time portrait: rotate into the scratch buffer, then copy that
   * native rectangle into the back framebuffer. Runtime 180° flips the
   * native rectangle again so a panel mounted upside down still matches. */
  lv_area_t rot_area = *area;
  lv_display_rotate_area(disp, &rot_area);
  const int32_t src_w = lv_area_get_width(area);
  const int32_t src_h = lv_area_get_height(area);
  const int32_t dst_w = lv_area_get_width(&rot_area);
  lv_draw_sw_rotate(px_map, s_rot_buf, src_w, src_h, src_w * kBpp, dst_w * kBpp,
                    rot, LV_COLOR_FORMAT_RGB565);
  if (s_rot180) ws7_blit_180(&rot_area, s_rot_buf);
  else ws7_blit_straight(&rot_area, s_rot_buf);
}

/* Hand the finished back buffer to the scanout, wait until the DMA has
 * released the previous one, then make the two buffers match again. */
static void ws7_present_back_buffer(void) {
  if (!s_dirty && !s_full_copy) return;
  if (s_fb[s_back] == nullptr || s_fb[s_front] == nullptr) return;

  const int stride = kFbW * kBpp;
  const size_t fb_bytes = (size_t)kFbW * (size_t)kFbH * kBpp;

  /* A 1×1 draw whose colour pointer is the framebuffer does not copy. The
   * driver selects that buffer, and the bounce refill takes it at the next
   * frame wrap. Rows were written back in the blit. Two frame-complete
   * events cover the refill already queued from the previous buffer, so
   * that buffer is only safe to write after the wait. */
  const esp_err_t err = esp_lcd_panel_draw_bitmap(s_rgb_panel, 0, 0, 1, 1,
                                                  s_fb[s_back]);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "frame switch failed: %s", esp_err_to_name(err));
    return;
  }

  const uint32_t gen = s_frame_gen;
  const uint32_t t0 = millis();
  while ((uint32_t)(s_frame_gen - gen) < 2u) {
    if ((uint32_t)(millis() - t0) >= 80u) {
      ESP_LOGW(TAG, "frame wait timed out after %u ms (gen +%u)",
               (unsigned)(millis() - t0),
               (unsigned)(s_frame_gen - gen));
      break;
    }
    vTaskDelay(1);
  }

  uint8_t* src = s_fb[s_back];
  uint8_t* dst = s_fb[s_front];
  if (s_full_copy) {
    memcpy(dst, src, fb_bytes);
    ws7_msync(dst, fb_bytes);
  } else {
    const int row_bytes = (s_dirty_x2 - s_dirty_x1 + 1) * kBpp;
    for (int y = s_dirty_y1; y <= s_dirty_y2; ++y) {
      uint8_t* row = dst + y * stride + s_dirty_x1 * kBpp;
      memcpy(row, src + y * stride + s_dirty_x1 * kBpp, (size_t)row_bytes);
      ws7_msync(row, (size_t)row_bytes);
    }
  }

  s_front = s_back;
  s_back = 1 - s_front;
  s_dirty = false;
  s_full_copy = false;
}

static void ws7_flush_account(uint32_t t0) {
  s_last_flush_ms = (uint32_t)(millis() - t0);
  s_frame_flush_ms += s_last_flush_ms;
  s_frame_flushes = s_frame_flushes + 1;
  s_flush_count = s_flush_count + 1;
}

static void ws7_rgb_flush_cb(lv_display_t* disp, const lv_area_t* area,
                             uint8_t* px_map) {
  const uint32_t t0 = millis();
  if (!s_rgb_panel || s_fb[0] == nullptr || s_fb[1] == nullptr) {
    ws7_flush_account(t0);
    lv_display_flush_ready(disp);
    return;
  }

  ws7_blit_area(disp, area, px_map);
  if (lv_display_flush_is_last(disp)) ws7_present_back_buffer();
  ws7_flush_account(t0);
  lv_display_flush_ready(disp);
}

uint32_t board_ws7_flush_count(void) { return s_flush_count; }
uint32_t board_ws7_last_flush_ms(void) { return s_last_flush_ms; }
void board_ws7_frame_reset(void) {
  s_frame_flushes = 0;
  s_frame_flush_ms = 0;
}
uint32_t board_ws7_frame_flush_count(void) { return s_frame_flushes; }
uint32_t board_ws7_frame_flush_ms(void) { return s_frame_flush_ms; }

/* Create (or re-create) the RGB panel from the compile-time BOARD_WS7_* timing
 * defaults. Kept separate from the LVGL display so Settings can reset the panel
 * without destroying the UI. */
static esp_err_t ws7_rgb_panel_create(void) {
  // Configure RGB panel (S4.01, S4.02)
  esp_lcd_rgb_panel_config_t panel_config = {};
  panel_config.clk_src = LCD_CLK_SRC_PLL160M;
  panel_config.timings.pclk_hz = BOARD_WS7_PCLK_HZ;
  panel_config.timings.h_res = BOARD_WS7_SCREEN_WIDTH;
  panel_config.timings.v_res = BOARD_WS7_SCREEN_HEIGHT;
  panel_config.timings.hsync_pulse_width = BOARD_WS7_HSYNC_PULSE_WIDTH;
  panel_config.timings.hsync_back_porch = BOARD_WS7_HSYNC_BACK_PORCH;
  panel_config.timings.hsync_front_porch = BOARD_WS7_HSYNC_FRONT_PORCH;
  panel_config.timings.vsync_pulse_width = BOARD_WS7_VSYNC_PULSE_WIDTH;
  panel_config.timings.vsync_back_porch = BOARD_WS7_VSYNC_BACK_PORCH;
  panel_config.timings.vsync_front_porch = BOARD_WS7_VSYNC_FRONT_PORCH;
  panel_config.timings.flags.hsync_idle_low = 0;  // active high
  panel_config.timings.flags.vsync_idle_low = 0;  // active high
  panel_config.timings.flags.de_idle_high = 0;
  panel_config.timings.flags.pclk_active_neg = BOARD_WS7_PCLK_ACTIVE_NEG;
  panel_config.timings.flags.pclk_idle_high = BOARD_WS7_PCLK_IDLE_HIGH;
  panel_config.data_width = 16;
  panel_config.in_color_format = LCD_COLOR_FMT_RGB565;
  panel_config.out_color_format = LCD_COLOR_FMT_RGB565;
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
  panel_config.sram_trans_align = 4;
  panel_config.psram_trans_align = 64;
#endif

  // Control pins (S4.01)
  panel_config.hsync_gpio_num = (gpio_num_t)BOARD_WS7_PIN_HSYNC;
  panel_config.vsync_gpio_num = (gpio_num_t)BOARD_WS7_PIN_VSYNC;
  panel_config.de_gpio_num = (gpio_num_t)BOARD_WS7_PIN_DE;
  panel_config.pclk_gpio_num = (gpio_num_t)BOARD_WS7_PIN_PCLK;

  // Map RGB data pins (S4.01)
  const gpio_num_t data_pins[16] = {
      (gpio_num_t)BOARD_WS7_PIN_DATA0,  (gpio_num_t)BOARD_WS7_PIN_DATA1,
      (gpio_num_t)BOARD_WS7_PIN_DATA2,  (gpio_num_t)BOARD_WS7_PIN_DATA3,
      (gpio_num_t)BOARD_WS7_PIN_DATA4,  (gpio_num_t)BOARD_WS7_PIN_DATA5,
      (gpio_num_t)BOARD_WS7_PIN_DATA6,  (gpio_num_t)BOARD_WS7_PIN_DATA7,
      (gpio_num_t)BOARD_WS7_PIN_DATA8,  (gpio_num_t)BOARD_WS7_PIN_DATA9,
      (gpio_num_t)BOARD_WS7_PIN_DATA10, (gpio_num_t)BOARD_WS7_PIN_DATA11,
      (gpio_num_t)BOARD_WS7_PIN_DATA12, (gpio_num_t)BOARD_WS7_PIN_DATA13,
      (gpio_num_t)BOARD_WS7_PIN_DATA14, (gpio_num_t)BOARD_WS7_PIN_DATA15,
  };
  for (int i = 0; i < 16; i++) {
    panel_config.data_gpio_nums[i] = data_pins[i];
  }

  panel_config.disp_gpio_num = GPIO_NUM_NC;  // no display-enable GPIO
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
  panel_config.on_frame_trans_done = NULL;
  panel_config.user_ctx = NULL;
#endif
  panel_config.flags.fb_in_psram = 1;
  /* Two PSRAM framebuffers, scanned through a 20-line internal bounce.
   * Direct PSRAM GDMA shifts the picture permanently when a navigation
   * stalls the bus: the FIFO underruns and stream mode never realigns.
   * The bounce DMA reads internal RAM, so that stall cannot move the
   * picture. The refill stays on time only while ws7_msync keeps each
   * cache writeback short; a full-frame writeback misses the refill, the
   * driver restarts the scan, and the panel flashes. 64 B is the driver's
   * own burst default. */
  panel_config.num_fbs = 2;
  panel_config.bounce_buffer_size_px = kBounceLines * kFbW;
  panel_config.dma_burst_size = 64;

  esp_err_t err = esp_lcd_new_rgb_panel(&panel_config, &s_rgb_panel);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RGB panel create failed: %s", esp_err_to_name(err));
    s_rgb_panel = NULL;
    return err;
  }

  err = esp_lcd_panel_init(s_rgb_panel);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RGB panel init failed: %s", esp_err_to_name(err));
    esp_lcd_panel_del(s_rgb_panel);
    s_rgb_panel = NULL;
    return err;
  }

  esp_lcd_rgb_panel_event_callbacks_t cbs = {};
  cbs.on_frame_buf_complete = ws7_frame_cb;
  err = esp_lcd_rgb_panel_register_event_callbacks(s_rgb_panel, &cbs, nullptr);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RGB frame callback failed: %s", esp_err_to_name(err));
    esp_lcd_panel_del(s_rgb_panel);
    s_rgb_panel = NULL;
    return err;
  }

  void* fb0 = nullptr;
  void* fb1 = nullptr;
  err = esp_lcd_rgb_panel_get_frame_buffer(s_rgb_panel, 2, &fb0, &fb1);
  if (err != ESP_OK || fb0 == nullptr || fb1 == nullptr) {
    ESP_LOGE(TAG, "RGB frame buffers unavailable: %s", esp_err_to_name(err));
    esp_lcd_panel_del(s_rgb_panel);
    s_rgb_panel = NULL;
    s_fb[0] = nullptr;
    s_fb[1] = nullptr;
    return err != ESP_OK ? err : ESP_FAIL;
  }
  s_fb[0] = static_cast<uint8_t*>(fb0);
  s_fb[1] = static_cast<uint8_t*>(fb1);
  /* A new panel starts DMA on buffer 0. The first refresh draws into buffer
   * 1, then the present path copies it back so later partial updates have a
   * matching pair. */
  s_front = 0;
  s_back = 1;
  s_dirty = false;
  s_full_copy = true;

  ESP_LOGI(TAG, "RGB panel initialized successfully");
  SS_LOGI("ws7", "RGB panel ready: %u Hz, pclk_active_neg=%d, 2 fb, %d-line bounce",
          (unsigned)BOARD_WS7_PCLK_HZ, BOARD_WS7_PCLK_ACTIVE_NEG, kBounceLines);
  return ESP_OK;

}

lv_display_t* board_ws7_display_init(uint8_t rotation, uint32_t* buf,
                                   size_t buf_size) {
  if (!buf || buf_size == 0) {
    ESP_LOGW(TAG, "No draw buffer provided, returning NULL");
    return NULL;
  }

  /* Translate the project rotation index (whitepaper §6.6) into the LVGL
   * enum. Index 0 is portrait and must NOT be passed through as rotation 0,
   * which would leave the panel in landscape. */
  lv_display_rotation_t lv_rotation;
  switch (rotation) {
    case 0:
      lv_rotation = LV_DISPLAY_ROTATION_90;
      break;  // portrait
    case 1:
      lv_rotation = LV_DISPLAY_ROTATION_0;
      break;  // landscape
    case 2:
      lv_rotation = LV_DISPLAY_ROTATION_270;
      break;  // portrait, 180°
    case 3:
      lv_rotation = LV_DISPLAY_ROTATION_180;
      break;  // landscape, mirrored
    default:
      lv_rotation = LV_DISPLAY_ROTATION_90;
      break;
  }

  ESP_LOGI(TAG, "Initializing RGB panel (ST7262, %dx%d, %u Hz)",
           BOARD_WS7_SCREEN_WIDTH, BOARD_WS7_SCREEN_HEIGHT,
           (unsigned)BOARD_WS7_PCLK_HZ);

  if (ws7_rgb_panel_create() != ESP_OK) return NULL;

#if BOARD_WS7_FULL_FRAME
  const size_t full_bytes =
      (size_t)BOARD_WS7_SCREEN_WIDTH * BOARD_WS7_SCREEN_HEIGHT * 2;
  const size_t rot_bytes = full_bytes;
#else
  const size_t rot_bytes = buf_size;
#endif

  // Scratch buffer for software rotation. The CPU rotates into it and
  // draw_bitmap copies the result into the PSRAM framebuffer, so the scratch
  // buffer itself is not a DMA source. DIRAM has only a few KB free after the
  // static image, which is why this lives in PSRAM. In full-frame mode the
  // scratch must cover the whole screen, not one partial band.
  if (lv_rotation != LV_DISPLAY_ROTATION_0 && s_rot_buf == NULL) {
    s_rot_buf = (uint8_t*)heap_caps_malloc(rot_bytes,
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_rot_buf == NULL) {
      ESP_LOGW(TAG, "Rotation buffer alloc failed; rotation will be skipped");
    }
  }

  // Create LVGL display (S4.04, S4.05)
  s_lv_display = lv_display_create(BOARD_WS7_SCREEN_WIDTH, BOARD_WS7_SCREEN_HEIGHT);
  if (s_lv_display) {
#if BOARD_WS7_FULL_FRAME
    /* One PSRAM frame buffer: LVGL renders the whole screen and the flush
     * callback issues a single draw_bitmap. The partial path needs one
     * draw_bitmap per band, and each call waits for the RGB DMA; on IDF 5.5
     * that made a full redraw take ~0.5 s. */
    void* full_buf =
        heap_caps_malloc(full_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!full_buf) {
      ESP_LOGE(TAG, "Full-frame PSRAM buffer alloc failed (%u B)",
               (unsigned)full_bytes);
      return NULL;
    }
    lv_display_set_buffers(s_lv_display, full_buf, NULL, full_bytes,
                           LV_DISPLAY_RENDER_MODE_FULL);
#else
    lv_display_set_buffers(s_lv_display, buf, NULL, buf_size,
                           LV_DISPLAY_RENDER_MODE_PARTIAL);
#endif
    lv_display_set_flush_cb(s_lv_display, ws7_rgb_flush_cb);
    lv_display_set_rotation(s_lv_display, lv_rotation);
    lv_display_set_default(s_lv_display);  // S4.05

    ESP_LOGI(TAG,
             "LVGL display created (%dx%d native, rotation idx %d -> lvgl %d)",
             BOARD_WS7_SCREEN_WIDTH, BOARD_WS7_SCREEN_HEIGHT, rotation,
             (int)lv_rotation);
  }

  return s_lv_display;
}

void board_ws7_set_rotation_180(bool on) {
  if (s_rot180 == on) return;
  s_rot180 = on;
  /* The back buffer still holds the previous orientation. The next refresh
   * must redraw the whole screen; the present path then copies that frame
   * onto the other buffer. */
  s_full_copy = true;
  if (s_lv_display != nullptr && lv_screen_active() != nullptr) {
    lv_obj_invalidate(lv_screen_active());
  }
}

bool board_ws7_rotation_180(void) { return s_rot180; }

// --- Runtime RGB panel reset (S4.06) ---

esp_err_t board_ws7_reset_rgb_timing(void) {
  if (!s_rgb_panel) {
    ESP_LOGE(TAG, "RGB panel not initialized");
    return ESP_ERR_INVALID_STATE;
  }

  /* IDF 5.5 has no esp_lcd_rgb_panel_set_timings()/get_config(). Recreating the
   * panel is the only public way to put every timing register back to the
   * compile-time defaults, and it also restarts the DMA. The LVGL display and
   * its draw buffers stay alive; the flush callback picks up the new handle. */
  esp_err_t err = esp_lcd_panel_del(s_rgb_panel);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RGB panel delete failed: %s", esp_err_to_name(err));
    return err;
  }
  s_rgb_panel = NULL;
  s_fb[0] = nullptr;
  s_fb[1] = nullptr;

  /* Reset the ST7262 through CH422G IO3 as well. The timing registers live in
   * the ESP32 RGB peripheral, so the recreate below is what restores them; the
   * panel reset clears the controller's own state. */
  err = board_ws7_panel_reset();
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "ST7262 reset via CH422G failed: %s", esp_err_to_name(err));
  }

  err = ws7_rgb_panel_create();
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "RGB panel recreate failed: %s", esp_err_to_name(err));
    return err;
  }

  if (s_lv_display) {
    lv_obj_invalidate(lv_screen_active());
  }
  ESP_LOGI(TAG, "RGB panel reset to compile-time timing");
  return ESP_OK;
}

// --- GT911 Touch (S5) ---

/* GT911 I2C addresses (7-bit). The address is latched from the INT pin level at
 * reset release; the Waveshare reference uses 0x5D, 0x14 is the other option.
 */
#define GT911_I2C_ADDR_PRIMARY 0x5D
#define GT911_I2C_ADDR_ALT 0x14

/* GT911 registers */
#define GT911_REG_STATUS 0x814E
#define GT911_REG_X1_L 0x814F
#define GT911_REG_X1_H 0x8150
#define GT911_REG_Y1_L 0x8151
#define GT911_REG_Y1_H 0x8152

/* Calibration constants (adjust per hardware) */
#define GT911_CAL_X_MIN 0
#define GT911_CAL_X_MAX 799
#define GT911_CAL_Y_MIN 0
#define GT911_CAL_Y_MAX 479

/* Detected GT911 address (0 = not present). */
static volatile uint8_t s_touch_points = 0;
static uint8_t s_touch_addr = 0;

/* Last raw point for touch diagnostics/calibration. */
static volatile int16_t s_last_raw_x = 0;
static volatile int16_t s_last_raw_y = 0;
static volatile bool s_last_raw_valid = false;

/* Probe for an ACKing device. beginTransmission/endTransmission do not log on
 * NACK (unlike requestFrom), so a bus scan stays quiet. */
static bool ws7_i2c_probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

esp_err_t board_ws7_touch_init(void) {
  ESP_LOGI(TAG, "Initializing GT911 touch controller");

  /* S5.02: Sequence the CH422G reset line before addressing the controller.
   * Reset is CH422G IO1; the GT911 NACKs while held in reset. */
  board_ws7_touch_reset_assert();
  vTaskDelay(pdMS_TO_TICKS(10));
  esp_err_t err = board_ws7_touch_reset_release();
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "Touch reset release failed, continuing anyway");
  }
  vTaskDelay(pdMS_TO_TICKS(50)); /* GT911 firmware boot time */

  const uint8_t candidates[] = {GT911_I2C_ADDR_PRIMARY, GT911_I2C_ADDR_ALT};
  for (size_t i = 0; i < sizeof(candidates); i++) {
    if (ws7_i2c_probe(candidates[i])) {
      s_touch_addr = candidates[i];
      break;
    }
  }

  if (s_touch_addr == 0) {
    ESP_LOGE(TAG, "GT911 not found on I2C (tried 0x%02X, 0x%02X)",
             GT911_I2C_ADDR_PRIMARY, GT911_I2C_ADDR_ALT);
    SS_LOGI("ws7", "[board_ws7] GT911 NOT FOUND (tried 0x%02X, 0x%02X)",
            GT911_I2C_ADDR_PRIMARY, GT911_I2C_ADDR_ALT);
    return ESP_FAIL;
  }

  SS_LOGI("ws7", "[board_ws7] GT911 at 0x%02X", s_touch_addr);
  return ESP_OK;
}

/* s_i2c_mux is defined later in this file; declare it here so
 * gt911_read_point can use a non-blocking lock. */
extern SemaphoreHandle_t s_i2c_mux;

/* Read a single touch point from GT911 via I2C (S5.01) */
static bool gt911_read_point(int16_t* x, int16_t* y) {
  s_touch_points = 0;
  s_last_raw_valid = false;
  if (s_touch_addr == 0) {
    return false;
  }
  /* Non-blocking lock: if the I2C bus is held by the snapshot cycle or a
   * CH422G operation, skip this touch frame rather than blocking the UI
   * thread for up to 20 ms.  The GT911 buffers events, so losing one read
   * frame is harmless — the next frame will contain the latest position. */
  if (s_i2c_mux == nullptr || xSemaphoreTake(s_i2c_mux, 0) != pdTRUE) {
    return false; /* bus busy — skip this frame, do not block */
  }

  Wire.beginTransmission(s_touch_addr);
  Wire.write((uint8_t)(GT911_REG_STATUS >> 8));
  Wire.write((uint8_t)(GT911_REG_STATUS & 0xFF));
  /* S5.04: treat a timeout/NACK as 'no finger', not an error */
  if (Wire.endTransmission(false) != 0) {
    board_ws7_i2c_unlock();
    return false;
  }

  if (Wire.requestFrom((int)s_touch_addr, (size_t)6) < 6) {
    board_ws7_i2c_unlock();
    return false;
  }

  uint8_t status = Wire.read();
  if ((status & 0x80) != 0) s_touch_points = (uint8_t)(status & 0x0F);

  /* Register map from 0x814E:
   *   0x814E status, 0x814F track id, 0x8150 Xlow, 0x8151 Xhigh,
   *   0x8152 Ylow, 0x8153 Yhigh. */
  uint8_t track_id = Wire.read();
  uint8_t x_l = Wire.read();
  uint8_t x_h = Wire.read();
  uint8_t y_l = Wire.read();
  uint8_t y_h = Wire.read();
  (void)track_id;

  /* Bit 7 = buffer ready, low nibble = number of touch points. */
  if ((status & 0x80) == 0) {
    board_ws7_i2c_unlock();
    return false; /* no new data */
  }

  /* Acknowledge the buffer-ready flag. This must happen on EVERY ready frame,
   * even one with zero points, otherwise the GT911 stops raising new events. */
  Wire.beginTransmission(s_touch_addr);
  Wire.write((uint8_t)(GT911_REG_STATUS >> 8));
  Wire.write((uint8_t)(GT911_REG_STATUS & 0xFF));
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();

  board_ws7_i2c_unlock();

  if ((status & 0x0F) == 0) {
    return false; /* ready frame but no touch points */
  }

  *x = (int16_t)(((x_h << 8) | x_l) & 0x0FFF);
  *y = (int16_t)(((y_h << 8) | y_l) & 0x0FFF);
  s_last_raw_x = *x;
  s_last_raw_y = *y;
  s_last_raw_valid = true;
  return true;
}

bool board_ws7_touch_last_raw(int16_t* x, int16_t* y) {
  if (!s_last_raw_valid) return false;
  if (x) *x = s_last_raw_x;
  if (y) *y = s_last_raw_y;
  return true;
}

/* S5.03: LVGL indev read callback. LVGL expects the point in the panel's
 * native coordinate space and applies the display rotation itself. Runtime
 * 180° is not an LVGL rotation: the flush mirrors pixels, so the point is
 * mirrored here after the native offsets. */
int board_ws7_touch_points(void) { return (int)s_touch_points; }

void board_ws7_touch_read_cb(lv_indev_t* indev, lv_indev_data_t* data) {
  (void)indev;
  int16_t raw_x = 0, raw_y = 0;

  if (gt911_read_point(&raw_x, &raw_y)) {
    /* The GT911 is configured for the panel resolution (800x480), so its
     * raw coordinates are already native panel pixels. A small constant
     * offset corrects the panel/bezel mapping; with rotation index 0 LVGL
     * maps logical y to native x, so the y correction is an x offset. */
#ifndef BOARD_WS7_TOUCH_X_OFFSET
#define BOARD_WS7_TOUCH_X_OFFSET 0
#endif
#ifndef BOARD_WS7_TOUCH_Y_OFFSET
#define BOARD_WS7_TOUCH_Y_OFFSET 0
#endif
    int32_t nx = raw_x + BOARD_WS7_TOUCH_X_OFFSET;
    int32_t ny = raw_y + BOARD_WS7_TOUCH_Y_OFFSET;
    if (nx < 0) nx = 0;
    if (nx > BOARD_WS7_SCREEN_WIDTH - 1) nx = BOARD_WS7_SCREEN_WIDTH - 1;
    if (ny < 0) ny = 0;
    if (ny > BOARD_WS7_SCREEN_HEIGHT - 1) ny = BOARD_WS7_SCREEN_HEIGHT - 1;
    if (s_rot180) {
      nx = (BOARD_WS7_SCREEN_WIDTH - 1) - nx;
      ny = (BOARD_WS7_SCREEN_HEIGHT - 1) - ny;
    }

    data->point.x = nx;
    data->point.y = ny;
    data->state = LV_INDEV_STATE_PRESSED;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
}

// --- I2C mutex with bounded timeout (S3.14, N13) ---

SemaphoreHandle_t s_i2c_mux = NULL;

esp_err_t board_ws7_i2c_lock(uint32_t timeout_ms) {
  if (s_i2c_mux == NULL) {
    s_i2c_mux = xSemaphoreCreateMutex();
    if (s_i2c_mux == NULL) {
      ESP_LOGE(TAG, "Failed to create I2C mutex");
      return ESP_FAIL;
    }
  }
  if (xSemaphoreTake(s_i2c_mux, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
    ESP_LOGW(TAG, "I2C mutex timeout after %lu ms", (unsigned long)timeout_ms);
    return ESP_ERR_TIMEOUT;
  }
  return ESP_OK;
}

void board_ws7_i2c_unlock(void) {
  if (s_i2c_mux != NULL) {
    xSemaphoreGive(s_i2c_mux);
  }
}

// --- SD card: enable open-collector push-pull for CS (S3.15) ---

esp_err_t board_ws7_sd_cs_enable_oc_pp(void) {
  // WR-OC is OC0-OC3 only. The SD chip-select itself is IO4 via WR-IO.
  if (board_ws7_i2c_lock(100) != ESP_OK) return ESP_ERR_TIMEOUT;
  const uint16_t reg = s_output_shadow | (1u << (BOARD_WS7_IO_SD_CS + 8));
  const esp_err_t err = ws7_write_oc((uint8_t)((reg >> 8) & 0xFF));
  if (err == ESP_OK) s_output_shadow = reg;
  board_ws7_i2c_unlock();
  return err;
}

// --- SD SPI bus (S3.16) ---

static bool s_sd_bus_initialized = false;
static spi_host_device_t s_sd_bus_handle = SPI3_HOST;

spi_host_device_t board_ws7_sd_bus(void) {
  if (!s_sd_bus_initialized) {
    ESP_LOGI(TAG, "Initializing SD SPI bus (MOSI=%d, SCLK=%d, MISO=%d)",
             BOARD_WS7_SD_MOSI, BOARD_WS7_SD_SCLK, BOARD_WS7_SD_MISO);
    spi_bus_config_t bus = {
        .mosi_io_num = BOARD_WS7_SD_MOSI,
        .miso_io_num = BOARD_WS7_SD_MISO,
        .sclk_io_num = BOARD_WS7_SD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(s_sd_bus_handle, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "SD SPI bus init failed: %s", esp_err_to_name(err));
    }
    s_sd_bus_initialized = true;
  }
  return s_sd_bus_handle;
}

#endif  // ARDUINO_WAVESHARE_ESP32_S3_TOUCH_LCD_7
