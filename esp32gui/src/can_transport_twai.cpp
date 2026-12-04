#include "can_transport.h"

#ifndef SS_CAN_MOCK

#include "board_ws7.h"

#ifndef SS_CAN_TX_GPIO
#define SS_CAN_TX_GPIO WS_CAN_TXD
#endif
#ifndef SS_CAN_RX_GPIO
#define SS_CAN_RX_GPIO WS_CAN_RXD
#endif

#include <Arduino.h>
#include <driver/twai.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <cstring>

#include "app_log.h"
#include "board_ws7.h"

namespace {
ss_can_stats_t s_stats;
ss_can_rx_fn s_cb = nullptr;
void *s_ctx = nullptr;
TaskHandle_t s_rx_task = nullptr;
TaskHandle_t s_worker_task = nullptr;
TaskHandle_t s_tx_task = nullptr;
QueueHandle_t s_rx_queue = nullptr;
QueueHandle_t s_tx_queue = nullptr;
volatile bool s_running = false;
uint32_t s_last_recovery_ms = 0;

/* Static storage: repeated Start/Stop must not allocate from the already small,
 * fragmented internal heap. Everything lives in .bss. */
constexpr UBaseType_t kRxQueueLen = 64;
/* A show window is one sync plus 120 frames; two windows plus margin. */
constexpr UBaseType_t kTxQueueLen = 256;
StaticTask_t s_rx_tcb;
StackType_t s_rx_stack[4096] __attribute__((aligned(16)));
StaticTask_t s_worker_tcb;
StackType_t s_worker_stack[4096] __attribute__((aligned(16)));
StaticTask_t s_tx_tcb;
StackType_t s_tx_stack[3072] __attribute__((aligned(16)));
StaticQueue_t s_rx_queue_struct;
alignas(8) uint8_t s_rx_queue_buf[kRxQueueLen * sizeof(ss_can_frame_t)];
StaticQueue_t s_tx_queue_struct;
alignas(8) uint8_t s_tx_queue_buf[kTxQueueLen * sizeof(ss_can_frame_t)];

void refresh_status() {
  twai_status_info_t info;
  if (twai_get_status_info(&info) != ESP_OK) return;
  s_stats.state = (int)info.state;
  s_stats.tec = info.tx_error_counter;
  s_stats.rec = info.rx_error_counter;
  s_stats.bus_errors = info.bus_error_count;
  s_stats.tx_failed = info.tx_failed_count;
  s_stats.rx_dropped = info.rx_missed_count + info.rx_overrun_count;
  s_stats.bus_off = (info.state == TWAI_STATE_BUS_OFF);
}

/* Lightweight RX task: only calls twai_receive() and pushes frames to a
 * queue.  All callback processing (logging, node lookup, commission) happens
 * in can_rx_worker_task() which has a much larger stack. */
static void can_rx_task(void *) {
  while (true) {
    if (!s_running) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    twai_message_t msg;
    if (twai_receive(&msg, pdMS_TO_TICKS(50)) == ESP_OK) {
      if (!msg.extd && !msg.rtr && msg.identifier <= 0x7FFu) {
        ss_can_frame_t f;
        std::memset(&f, 0, sizeof(f));
        f.id = msg.identifier;
        f.len = (uint8_t)(msg.data_length_code > 8 ? 8 : msg.data_length_code);
        std::memcpy(f.data, msg.data, f.len);
        f.timestamp_ms = millis();
        s_stats.rx_frames++;
        /* Non-blocking push: drop frames if the worker queue is full.
         * This keeps the RX task's stack footprint tiny. */
        if (s_rx_queue != nullptr) {
          xQueueSendToBack(s_rx_queue, &f, 0);
        }
      }
      refresh_status();
    } else {
      refresh_status();
      /* Manual bus-off recovery. Controller_analysis.md asks for detection and
       * a hold, not silent retries forever. */
      if (s_running && s_stats.bus_off &&
          (uint32_t)(millis() - s_last_recovery_ms) > 1000u) {
        s_last_recovery_ms = millis();
        SS_LOGW("can", "bus-off; initiating recovery");
        if (twai_initiate_recovery() == ESP_OK) {
          /* The driver returns to RUNNING automatically after 128 x 11
           * recessive bits. Do not call twai_start() on a fixed delay: if the
           * node is still transmitting error frames the controller is still
           * RECOVERING and a premature start fails, leaving it bus-off. */
          for (int i = 0; i < 50; ++i) {
            vTaskDelay(pdMS_TO_TICKS(20));
            twai_status_info_t info;
            if (twai_get_status_info(&info) == ESP_OK &&
                info.state == TWAI_STATE_RUNNING) {
              SS_LOGI("can", "bus-off recovery complete");
              break;
            }
          }
        }
      }
    }
  }
}

/* TX worker: blocks on the bus so the show task does not.  A window burst is
 * queued and drained here at bus speed. */
static void can_tx_task(void *) {
  while (true) {
    ss_can_frame_t f;
    if (xQueueReceive(s_tx_queue, &f, pdMS_TO_TICKS(50)) != pdTRUE) continue;
    if (!s_running) continue;
    twai_message_t msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.identifier = f.id;
    msg.extd = 0;
    msg.rtr = 0;
    msg.data_length_code = f.len;
    std::memcpy(msg.data, f.data, f.len);
    /* Drop on timeout/error; the driver's own counters report it.  Dropping
     * keeps the queue moving so a later STOP always fits. */
    if (twai_transmit(&msg, pdMS_TO_TICKS(100)) == ESP_OK) s_stats.tx_frames++;
  }
}

/* Worker task: dequeues frames and calls all registered callbacks.
 * Has a large stack so logging and node lookup never overflow. */
static void can_rx_worker_task(void *) {
  ss_can_frame_t f;
  uint32_t last_diag_ms = 0;
  while (true) {
    if ((uint32_t)(millis() - last_diag_ms) >= 2000u) {
      last_diag_ms = millis();
      twai_status_info_t info;
      if (twai_get_status_info(&info) == ESP_OK) {
        SS_LOGI("can", "st=%d tec=%lu rec=%lu arb=%lu bus=%lu rx=%lu tx=%lu err=%lu txfail=%lu txq=%lu rxq=%lu",
                (int)info.state,
                (unsigned long)info.tx_error_counter,
                (unsigned long)info.rx_error_counter,
                (unsigned long)info.arb_lost_count,
                (unsigned long)info.bus_error_count,
                (unsigned long)s_stats.rx_frames,
                (unsigned long)s_stats.tx_frames,
                (unsigned long)(s_stats.tx_failed + s_stats.bus_errors),
                (unsigned long)info.tx_failed_count,
                (unsigned long)info.msgs_to_tx,
                (unsigned long)info.msgs_to_rx);
      }
      uint32_t alerts = 0;
      if (twai_read_alerts(&alerts, 0) == ESP_OK && alerts != 0) {
        SS_LOGW("can", "alerts=0x%lx", (unsigned long)alerts);
      }
    }
    if (xQueueReceive(s_rx_queue, &f, pdMS_TO_TICKS(50)) == pdPASS) {
      if (s_cb != nullptr) s_cb(&f, s_ctx);
    }
  }
}

}  // namespace

bool can_transport_start(uint32_t bitrate, ss_can_rx_fn cb, void *ctx) {
  if (s_running) return true;
  if (bitrate != 1000000u) {
    SS_LOGE("can", "only 1 Mbit/s is supported on this bus (%lu)",
            (unsigned long)bitrate);
    return false;
  }

  s_cb = cb;
  s_ctx = ctx;
  std::memset(&s_stats, 0, sizeof(s_stats));
  s_stats.mock = false;

  /* IO5 high routes GPIO 19/20 to the TJA1051. */
  if (board_ws7_set_usb_mode(false) != ESP_OK) {
    SS_LOGE("can", "USB_SEL mux switch to CAN failed");
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(5));

  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
      (gpio_num_t)SS_CAN_TX_GPIO, (gpio_num_t)SS_CAN_RX_GPIO,
      TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 32;
  g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_ERROR |
                     TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_ARB_LOST |
                     TWAI_ALERT_TX_FAILED;
  const twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  const twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g, &t, &f) != ESP_OK) {
    SS_LOGE("can", "twai_driver_install failed");
    return false;
  }
  if (twai_start() != ESP_OK) {
    SS_LOGE("can", "twai_start failed");
    twai_driver_uninstall();
    return false;
  }

  s_running = true;
  s_stats.running = true;
  s_last_recovery_ms = 0;
  if (s_rx_queue == nullptr) {
    s_rx_queue = xQueueCreateStatic(kRxQueueLen, sizeof(ss_can_frame_t),
                                    s_rx_queue_buf, &s_rx_queue_struct);
    if (s_rx_queue == nullptr) {
      SS_LOGE("can", "CAN RX queue creation failed");
      s_running = false;
      s_stats.running = false;
      twai_stop();
      twai_driver_uninstall();
      return false;
    }
  } else {
    xQueueReset(s_rx_queue);
  }
  if (s_rx_task == nullptr) {
    SS_LOGI("can", "starting RX task: internal free=%u largest=%u",
            (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
            (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    s_rx_task = xTaskCreateStaticPinnedToCore(
        can_rx_task, "can_rx", sizeof(s_rx_stack), nullptr, 5, s_rx_stack,
        &s_rx_tcb, 0);
    if (s_rx_task == nullptr) {
      SS_LOGE("can", "CAN RX task creation failed");
      s_running = false;
      s_stats.running = false;
      s_rx_task = nullptr;
      xQueueReset(s_rx_queue);
      twai_stop();
      twai_driver_uninstall();
      return false;
    }
    s_worker_task = xTaskCreateStaticPinnedToCore(
        can_rx_worker_task, "can_rxw", sizeof(s_worker_stack), nullptr, 5,
        s_worker_stack, &s_worker_tcb, 0);
    if (s_worker_task == nullptr) {
      SS_LOGE("can", "CAN RX worker task creation failed");
      s_running = false;
      s_stats.running = false;
      vTaskDelete(s_rx_task);
      s_rx_task = nullptr;
      s_worker_task = nullptr;
      xQueueReset(s_rx_queue);
      twai_stop();
      twai_driver_uninstall();
      return false;
    }
  }

  if (s_tx_queue == nullptr) {
    s_tx_queue = xQueueCreateStatic(kTxQueueLen, sizeof(ss_can_frame_t),
                                    s_tx_queue_buf, &s_tx_queue_struct);
  } else {
    xQueueReset(s_tx_queue);
  }
  if (s_tx_queue == nullptr) {
    SS_LOGE("can", "CAN TX queue creation failed");
    s_running = false;
    s_stats.running = false;
    if (s_rx_task != nullptr) {
      vTaskDelete(s_rx_task);
      s_rx_task = nullptr;
    }
    if (s_worker_task != nullptr) {
      vTaskDelete(s_worker_task);
      s_worker_task = nullptr;
    }
    if (s_rx_queue != nullptr) xQueueReset(s_rx_queue);
    twai_stop();
    twai_driver_uninstall();
    return false;
  }
  if (s_tx_task == nullptr) {
    s_tx_task = xTaskCreateStaticPinnedToCore(
        can_tx_task, "can_tx", sizeof(s_tx_stack), nullptr, 4, s_tx_stack,
        &s_tx_tcb, 0);
    if (s_tx_task == nullptr) {
      SS_LOGE("can", "CAN TX task creation failed");
      s_running = false;
      s_stats.running = false;
      if (s_rx_task != nullptr) {
        vTaskDelete(s_rx_task);
        s_rx_task = nullptr;
      }
      if (s_worker_task != nullptr) {
        vTaskDelete(s_worker_task);
        s_worker_task = nullptr;
      }
      if (s_rx_queue != nullptr) xQueueReset(s_rx_queue);
      xQueueReset(s_tx_queue);
      twai_stop();
      twai_driver_uninstall();
      return false;
    }
  }

  SS_LOGI("can", "TWAI started at 1 Mbit/s (TX=%d RX=%d)",
          SS_CAN_TX_GPIO, SS_CAN_RX_GPIO);
  return true;
}

void can_transport_stop(void) {
  if (!s_running) return;
  s_running = false;
  s_stats.running = false;
  /* Let the RX task leave twai_receive() and the worker leave xQueueReceive()
   * before tearing anything down. Both block for at most 50 ms. */
  vTaskDelay(pdMS_TO_TICKS(150));
  /* The tasks must die before the queue they block on, and before the driver
   * is uninstalled. A task left behind would touch a freed queue on the next
   * Start, which is what rebooted the panel on Start/Stop. */
  if (s_rx_task != nullptr) {
    vTaskDelete(s_rx_task);
    s_rx_task = nullptr;
  }
  if (s_worker_task != nullptr) {
    vTaskDelete(s_worker_task);
    s_worker_task = nullptr;
  }
  if (s_tx_task != nullptr) {
    vTaskDelete(s_tx_task);
    s_tx_task = nullptr;
  }
  twai_stop();
  twai_driver_uninstall();
  board_ws7_set_usb_mode(true);
  if (s_rx_queue != nullptr) {
    /* Static queue: keep the storage, just drop stale frames. */
    xQueueReset(s_rx_queue);
  }
  if (s_tx_queue != nullptr) xQueueReset(s_tx_queue);
  SS_LOGI("can", "TWAI stopped; GPIO 19/20 returned to USB");
}

bool can_transport_running(void) { return s_running; }

namespace {
bool enqueue(const ss_can_frame_t *frame, TickType_t wait) {
  if (!s_running || frame == nullptr || s_tx_queue == nullptr) return false;
  if (frame->extended || frame->id > 0x7FFu || frame->len > 8) return false;
  return xQueueSend(s_tx_queue, frame, wait) == pdTRUE;
}
}  // namespace

/* Returns true when the frame was queued, not when it reached the bus. */
bool can_transport_send(const ss_can_frame_t *frame) {
  return enqueue(frame, 0);
}

bool can_transport_send_timeout(const ss_can_frame_t *frame,
                                uint32_t timeout_ms) {
  return enqueue(frame, pdMS_TO_TICKS(timeout_ms));
}

void can_transport_flush_tx(void) {
  if (s_tx_queue != nullptr) xQueueReset(s_tx_queue);
}

void can_transport_get_stats(ss_can_stats_t *out) {
  if (out == nullptr) return;
  refresh_status();
  *out = s_stats;
  out->running = s_running;
}

bool can_transport_is_mock(void) { return false; }

#endif /* !SS_CAN_MOCK */