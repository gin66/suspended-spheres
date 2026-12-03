/* mbedTLS allocator override for the panel.
 *
 * The precompiled Arduino/ESP-IDF mbedTLS library was built with
 * CONFIG_MBEDTLS_INTERNAL_MEM_ALLOC: esp_mbedtls_mem_calloc() calls
 * heap_caps_calloc(MALLOC_CAP_INTERNAL).  On this panel the internal heap is
 * shared with WiFi/lwIP, the RGB draw buffer and the task stacks, and
 * mbedtls_ssl_setup() needs two 16 KiB TLS buffers; a GitHub connect then
 * fails with MBEDTLS_ERR_SSL_ALLOC_FAILED (-0x7F00) before the handshake.
 *
 * The library resolves mbedtls_calloc_func/mbedtls_free_func to these two
 * symbols at link time, so defining them here replaces the port without
 * rebuilding the framework.  Large TLS allocations go to PSRAM and fall back
 * to internal RAM; free() handles both regions via heap_caps_free().
 */

#include <esp_heap_caps.h>

#include <stddef.h>

extern "C" void *esp_mbedtls_mem_calloc(size_t n, size_t size) {
  void *p = heap_caps_calloc(n, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (p == nullptr)
    p = heap_caps_calloc(n, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  return p;
}

extern "C" void esp_mbedtls_mem_free(void *ptr) { heap_caps_free(ptr); }
